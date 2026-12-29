from __future__ import annotations

import argparse
from math import isfinite
from pathlib import Path

from .actuator import ActuatorManager
from .controller import VerticalVelocityPID
from .guidance import VerticalGuidance
from .krpc_interface import KrpcConfig, KrpcInterface, TelemetryError
from .recorder import FlightRecorder
from .runtime import LandingInterface, LandingRuntime
from .simulation.simulator import SimulatedInterface
from .state_machine import LandingStateMachine


# 解析并检验命令行参数后，只选择一种飞行接口。KSP 实飞和离线仿真从这里进入同一套运行循环。
def main() -> int:
    parser = argparse.ArgumentParser(description="Launch and land at a specified KSP location or simulate the flight offline.")
    parser.add_argument("--simulate", action="store_true", help="Run offline instead of connecting to KSP.")
    parser.add_argument("--landing-only", action="store_true", help="Start in unpowered descent.")
    # 这些参数设置仿真起始状态。速度向上为正，推力用牛顿，质量用千克。
    parser.add_argument("--sim-height-m", type=float, help="Initial simulated height.")
    parser.add_argument("--sim-speed-mps", type=float, help="Initial simulated vertical speed.")
    parser.add_argument("--sim-thrust-n", type=float, default=430_000.0, help="Simulator available thrust.")
    parser.add_argument("--sim-fuel-kg", type=float, default=8000.0, help="Simulator initial fuel mass.")
    parser.add_argument("--sim-dry-mass-kg", type=float, default=7000.0, help="Simulator dry mass.")
    # 目标顶点是相对起飞点的高度。落点可给东、北偏移，或者给经纬度及可选的海拔。
    parser.add_argument("--target-height-m", type=float, default=20_000.0,
                        help="Target apex above the launch point (default: 20000 m).")
    parser.add_argument("--target-east-m", type=float, help="Target offset east of the starting location.")
    parser.add_argument("--target-north-m", type=float, help="Target offset north of the starting location.")
    parser.add_argument("--target-latitude", type=float, help="KSP target latitude in degrees.")
    parser.add_argument("--target-longitude", type=float, help="KSP target longitude in degrees.")
    parser.add_argument("--target-altitude-m", type=float, help="KSP target altitude above sea level.")
    parser.add_argument("--landing-radius-m", type=float, default=15.0, help="Allowed landing error in metres.")
    parser.add_argument("--leg-offset-m", type=float, help="Distance from the centre of mass to the deployed feet.")
    parser.add_argument("--engine-tag", help="Restrict thrust to engines with this KSP part tag.")
    parser.add_argument("--stage-auto-separate", type=str.lower, choices=("on", "off"), default="on",
                        help="Allow activating the next stage at launch (default: on).")
    parser.add_argument("--max-runtime-s", type=float, default=1000.0, help="Maximum elapsed game time.")
    parser.add_argument("--address", default="127.0.0.1", help="Network address of the kRPC server.")
    parser.add_argument("--rpc-port", type=int, default=50000, help="kRPC port.")
    parser.add_argument("--record-trajectory", action=argparse.BooleanOptionalAction, default=True,
                        help="Include KSP body-fixed 3D positions in the CSV (default: on).")
    parser.add_argument("--draw-vectors", action="store_true",
                        help="Draw velocity, target attitude and predicted impact lines in KSP.")
    parser.add_argument("--log", type=Path, help="New CSV path (default: logs/take01.csv, take02.csv, ...).")
    args = parser.parse_args()

    # 先校验参数组合和数值范围，避免输入无效时已经连接游戏或打开输出日志。
    coordinates = (args.target_latitude, args.target_longitude)
    offsets = (args.target_east_m, args.target_north_m)
    numeric = (
        *coordinates, *offsets, args.target_altitude_m, args.leg_offset_m, args.target_height_m,
        args.landing_radius_m, args.max_runtime_s, args.sim_height_m, args.sim_speed_mps,
        args.sim_thrust_n, args.sim_fuel_kg, args.sim_dry_mass_kg,
    )
    if any(value is not None and not isfinite(value) for value in numeric):
        parser.error("All numeric flight parameters must be finite")
    if min(args.target_height_m, args.landing_radius_m, args.max_runtime_s) <= 0.0:
        parser.error("Target height, landing radius and runtime must be positive")
    # 经纬度必须成对提供，且与偏移量互斥。显式填 0 和省略参数的含义由 None 区分。
    if (coordinates[0] is None) != (coordinates[1] is None):
        parser.error("Provide both --target-latitude and --target-longitude")
    if coordinates[0] is not None and any(value is not None for value in offsets):
        parser.error("Choose either target coordinates or east/north offsets")
    if coordinates[0] is not None and (abs(coordinates[0]) > 90.0 or abs(coordinates[1]) > 180.0):
        parser.error("Target latitude or longitude is out of range")
    if args.simulate:
        if coordinates[0] is not None or args.target_altitude_m is not None:
            parser.error("Offline targets use east/north offsets on flat terrain")
        if min(args.sim_thrust_n, args.sim_fuel_kg, args.sim_dry_mass_kg) <= 0.0:
            parser.error("Simulation thrust, fuel and dry mass must be positive")
        if args.sim_height_m is not None and args.sim_height_m < 0.0:
            parser.error("Simulation height must be non-negative")
    else:
        if args.leg_offset_m is None or args.leg_offset_m < 0.0:
            parser.error("--leg-offset-m is required in KSP mode and must be non-negative")
        if coordinates[0] is None and all(value is None for value in offsets):
            parser.error("Provide a KSP target with coordinates or east/north offsets")

    if args.log is not None and args.log.exists():
        parser.error(f"CSV already exists: {args.log}. Omit --log for automatic numbering.")

    interface: LandingInterface
    draw_vectors = None
    try:
        if args.simulate:
            # 离线起飞默认使用有一定偏移的目标，便于验证横向修正。仅着陆默认从目标上空下降。
            default_east, default_north = (0.0, 0.0) if args.landing_only else (250.0, 100.0)
            simulator = SimulatedInterface(
                target_east_m=args.target_east_m if args.target_east_m is not None else default_east,
                target_north_m=args.target_north_m if args.target_north_m is not None else default_north,
                max_thrust_n=args.sim_thrust_n, fuel_kg=args.sim_fuel_kg, dry_mass_kg=args.sim_dry_mass_kg,
                height_m=args.sim_height_m if args.sim_height_m is not None else (500.0 if args.landing_only else 0.0),
                vertical_speed_mps=args.sim_speed_mps if args.sim_speed_mps is not None
                else (-50.0 if args.landing_only else 0.0),
            )
            interface = simulator
            model = simulator.model
            stage_on_launch = simulator.stage_on_launch
        else:
            # 实飞先连接并选定发动机，再配置落点参考系和天体模型。相对偏移省略的分量按零处理。
            krpc = KrpcInterface.connect(
                KrpcConfig(leg_offset_m=args.leg_offset_m, engine_tag=args.engine_tag,
                           launch_mode=not args.landing_only, record_trajectory=args.record_trajectory,
                           stage_on_launch=not args.landing_only and args.stage_auto_separate == "on"),
                address=args.address, rpc_port=args.rpc_port,
            )
            interface = krpc
            try:
                model = krpc.configure_target(
                    args.target_east_m or 0.0, args.target_north_m or 0.0,
                    args.target_latitude, args.target_longitude, args.target_altitude_m,
                )
            except BaseException:
                krpc.close()
                raise
            stage_on_launch = krpc.stage_on_launch
            if args.draw_vectors:
                draw_vectors = krpc.draw_vectors
            print(f"Target {krpc.target_latitude:.7f}, {krpc.target_longitude:.7f}, "
                  f"{model.target_altitude_m:.2f} m ASL")
        try:
            # 配置完成后组装运行器。None 顶点表示仅着陆，realtime 只控制是否按实际时间限速。
            runtime = LandingRuntime(
                interface, VerticalGuidance(model),
                LandingStateMachine(target_height_m=None if args.landing_only else args.target_height_m,
                                    landing_radius_m=args.landing_radius_m),
                VerticalVelocityPID(kp=1.8, ki=0.05), ActuatorManager(stage_on_launch=stage_on_launch),
                FlightRecorder(args.log), realtime=not args.simulate, max_runtime_s=args.max_runtime_s,
                draw_vectors=draw_vectors,
            )
        # 构建运行器失败时，这里负责释放已打开的接口。进入 run 后由运行器在 finally 中清理。
        except BaseException:
            interface.close()
            raise
        print(f"Flight CSV: {runtime.recorder.path.resolve()}", flush=True)
        result = runtime.run()
    except (TelemetryError, KeyboardInterrupt, ValueError, OSError) as exc:
        print(f"Landing stopped: {exc}")
        return 1

    print(f"Apex {result.apex_m:.1f} m; touchdown {result.touchdown_speed_estimate_mps:.2f} m/s vertical, "
          f"{result.touchdown_horizontal_speed_mps:.2f} m/s horizontal, "
          f"tilt {result.touchdown_tilt_estimate_deg:.2f} deg; target error {result.miss_m:.2f} m; "
          f"soft landing: {result.soft_landing}; on target: {result.on_target}; "
          f"elapsed {result.elapsed_s:.2f} s; resource mass used {result.fuel_used_kg:.1f} kg")
    # 退出码 0 表示同时软着陆和落在目标范围内，2 表示完成但未满足这两个条件。异常停止用 1。
    return 0 if result.soft_landing and result.on_target else 2


if __name__ == "__main__":
    raise SystemExit(main())
