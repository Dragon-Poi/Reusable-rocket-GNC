"""The only module allowed to import or call kRPC."""
from __future__ import annotations

from dataclasses import dataclass, replace
from math import ceil, cos, degrees, isfinite, radians, sqrt
from sys import stderr
from threading import Event, Thread
from time import monotonic
from typing import Any

from .model import VehicleModel, add, limit, scale
from .types import ActuatorCommand, FlightState, GuidancePlan, NavigationSample, Vector

VECTOR_PERIOD_S = 1.0 / 60


# 将连接、遥测与指令下发失败统一报告给运行器。调用处可查看异常链定位 kRPC 的原始错误。
class TelemetryError(RuntimeError):
    pass


@dataclass(frozen=True)
class KrpcConfig:
    leg_offset_m: float  # 质心到展开后着陆腿脚端的轴向距离（米）。
    engine_tag: str | None = None  # 用 KSP 部件标签指定本接口控制的发动机。
    stage_on_launch: bool = False  # 允许起飞时触发下一级分级。
    launch_mode: bool = False  # 从起飞阶段运行，并检查所选发动机能否关机。
    max_sample_age_s: float = 0.6  # 允许的采样耗时和执行前遥测等待时间（秒）。
    initial_dt_s: float = 0.05  # 首次采样没有上一帧，使用此值作为控制步长（秒）。
    max_dt_s: float = 1.0  # 相邻两次采样允许的最大游戏时间差（秒）。
    record_trajectory: bool = False  # 额外读取质心三维坐标，供飞行回放使用。

    def __post_init__(self) -> None:
        if self.leg_offset_m < 0 or self.max_sample_age_s <= 0 or self.max_dt_s <= 0:
            raise ValueError("Invalid kRPC interface configuration")


# 在 KSP 的参考系与程序的东、北、上约定之间转换。实例绑定启动时的飞船。
class KrpcInterface:
    def __init__(self, connection: Any, config: KrpcConfig):
        self.connection = connection
        self.config = config
        self.space_center = connection.space_center
        # 初始化时绑定当前飞船，后续控制始终以这艘飞船为目标。
        self.vessel = self.space_center.active_vessel
        if self.vessel is None:
            raise TelemetryError("No active vessel")
        # 飞船当地坐标供基础姿态和角速度读取。落点参考系固定在另一个位置，配置目标后用于定点导航。
        self.surface_frame = self.vessel.surface_reference_frame  # 当地坐标轴为上、北、东。
        self.body = self.vessel.orbit.body
        # 轨迹坐标以天体为中心、随天体自转，飞船在该坐标系中移动。
        self.body_frame = self.body.reference_frame
        self.flight = self.vessel.flight(self.body_frame)
        engines = self.vessel.parts.engines
        next_stage = int(self.vessel.control.current_stage) - 1 if config.launch_mode else -1
        # 指定标签就按标签选发动机。否则优先选已启用的，允许起飞分级时再查下一级。
        if config.engine_tag:
            self.engines = [e for e in engines if e.part.tag == config.engine_tag]
        else:
            self.engines = [e for e in engines if e.active]
            if not self.engines and config.launch_mode and config.stage_on_launch:
                self.engines = [e for e in engines if e.part.stage == next_stage]
        if not self.engines:
            raise TelemetryError("No launch engines found in the next stage; use --engine-tag or activate an engine")
        if config.launch_mode and any(not e.can_shutdown for e in self.engines):
            raise TelemetryError("Launch requires engines that can shut down for the coast and landing")
        # 只有所选发动机位于下一级且尚未启用时，才安排用分级点火。
        self.stage_on_launch = (config.launch_mode and config.stage_on_launch and
                                any(not e.active and e.part.stage == next_stage for e in self.engines))
        # 未启用的发动机依赖分级或逐台重启。两种途径都不可用时，初始化在发出指令前失败。
        if any(not e.active and not e.can_restart for e in self.engines) and not self.stage_on_launch:
            raise TelemetryError("A selected inactive engine cannot restart")
        self._propellant_recipes = self._configure_propellant_recipes()
        # 上一帧 UT 用来计算游戏步长，最近采样完成的墙钟时间用来检查执行前等待。
        self.last_ut: float | None = None
        self.last_sample_wall: float | None = None
        self.autopilot_engaged = False
        # 基本接口可先创建，落点参考系和比冲随后由 configure_target 初始化。
        self.target_frame: Any = None
        self.target_flight: Any = None
        self.target_isp_s = 0.0
        self.target_latitude = 0.0
        self.target_longitude = 0.0
        # 记录上次发出的 RCS 命令以减少重复下发，并保留脚本接管前的开关值。
        self.last_rcs_command: bool | None = None
        self.original_rcs: bool | None = None
        self._vector_lines: dict[str, Any] = {}
        self._vector_thread: Thread | None = None
        self._vector_stop = Event()
        self._vector_targets: tuple[Vector | None, Vector | None] = (None, None)
        self._drawing_failed = False

    @classmethod
    def connect(cls, config: KrpcConfig, address: str = "127.0.0.1", rpc_port: int = 50000) -> "KrpcInterface":
        conn = None
        try:
            # 建立游戏连接时才导入 kRPC，离线仿真可以独立运行。
            import krpc
            # 连接函数的第三个参数是 TCP 端口，0.7 与 0.8 的参数名不同。
            conn = krpc.connect("Terminal Landing", address, rpc_port)
            return cls(conn, config)
        except Exception as exc:
            if conn is not None:
                try:
                    conn.close()
                except Exception:
                    pass
            raise TelemetryError(f"kRPC connection/setup failed: {exc}") from exc

    # 检查玩家是否切换了活动飞船。控制循环退出后，停止指令仍尝试作用于最初绑定的飞船。
    def _assert_vessel(self) -> None:
        if self.space_center.active_vessel != self.vessel:
            raise TelemetryError("Active vessel changed; stopping control")

    def _configure_propellant_recipes(self) -> list[tuple[list[tuple[Any, float]], float]]:
        # 配比和密度只在建立接口时读取。kRPC 返回的密度已是 kg/L，资源量按游戏单位读取。
        densities: dict[str, float] = {}
        recipes = []
        for engine in self.engines:
            propellants = []
            mixture_mass_kg = 0.0
            for propellant in engine.propellants:
                name = propellant.name
                ratio = float(propellant.ratio)
                if not isfinite(ratio) or ratio < 0.0:
                    raise TelemetryError(f"Invalid engine propellant ratio for {name}")
                if ratio == 0.0:
                    continue
                if name not in densities:
                    density = float(self.space_center.Resources.density(name))
                    if not isfinite(density) or density < 0.0:
                        raise TelemetryError(f"Invalid propellant density for {name}")
                    densities[name] = density
                propellants.append((propellant, ratio))
                mixture_mass_kg += ratio * densities[name]
            if not propellants:
                raise TelemetryError("A selected engine has no propellant recipe")
            recipes.append((propellants, mixture_mass_kg))
        return recipes

    def _read_main_propellant_mass(self) -> float:
        available_kg = 0.0
        for engine, (propellants, mixture_mass_kg) in zip(self.engines, self._propellant_recipes):
            # kRPC 检查 has_fuel 时刷新供油网络。它也覆盖发动机尚未点火的情况。
            if not engine.has_fuel:
                continue
            batches = []
            for propellant, ratio in propellants:
                units = float(propellant.total_resource_available)
                if not isfinite(units) or units < 0.0:
                    raise TelemetryError("Invalid remaining engine propellant amount")
                batches.append(units / ratio)
            # 先耗尽的资源决定还能烧几份配比。共用油箱可能出现在多台发动机的读数中。
            available_kg = max(available_kg, min(batches) * mixture_mass_kg)
        return available_kg

    def read_state(self) -> FlightState:
        start = monotonic()
        try:
            # 在整次遥测读取的前后核对飞船，并记录游戏时间以检查采样跨度。
            self._assert_vessel()
            ut = float(self.space_center.ut)
            mass = float(self.vessel.mass)
            dry_mass = float(self.vessel.dry_mass)
            # 多台发动机可能共用油箱。采用单台可用量最大值作为保守估计，再以整船资源质量为上限。
            main_propellant_mass_kg = min(self._read_main_propellant_mass(), max(0.0, mass - dry_mass))
            surface_altitude = float(self.flight.surface_altitude)
            vertical_speed = float(self.flight.vertical_speed)
            direction = self.vessel.direction(self.surface_frame)
            angular_velocity = self.vessel.angular_velocity(self.surface_frame)
            # 只汇总所选发动机的可用推力、实际推力和启用状态。
            thrust = sum(float(e.available_thrust) for e in self.engines)
            actual_thrust = sum(float(e.thrust) for e in self.engines)
            engines_active = all(bool(e.active) for e in self.engines)
            body_mu = float(self.body.gravitational_parameter)
            radius = float(self.body.equatorial_radius) + float(self.flight.mean_altitude)
            situation = self.vessel.situation
            # 发射前、着陆和溅落都视为与地面或水面接触。
            grounded = situation in (self.space_center.VesselSituation.pre_launch,
                                     self.space_center.VesselSituation.landed,
                                     self.space_center.VesselSituation.splashed)
            position = self.flight.center_of_mass if self.config.record_trajectory else None
            self._assert_vessel()
            end_ut = float(self.space_center.ut)
        except TelemetryError:
            raise
        except Exception as exc:
            raise TelemetryError(f"kRPC telemetry failed: {exc}") from exc
        # 采样耗时用单调时钟计量，控制步长取相邻采样的游戏时间差。
        age = monotonic() - start
        dt = self.config.initial_dt_s if self.last_ut is None else ut - self.last_ut
        self.last_ut = ut
        self.last_sample_wall = monotonic()
        values = (ut, mass, dry_mass, surface_altitude, vertical_speed, *direction,
                  *angular_velocity, thrust, actual_thrust, body_mu, radius, dt)
        # 记录第一个无效原因，供运行器决定是否中止控制。
        reason = ""
        if not all(isfinite(v) for v in values):
            reason = "nonfinite_telemetry"
        elif age > self.config.max_sample_age_s or end_ut - ut > self.config.max_sample_age_s:
            reason = "stale_sample"
        elif dt <= 0:
            reason = "simulation_time_not_advancing"
        elif mass <= 0 or radius <= 0 or body_mu <= 0 or thrust < 0:
            reason = "invalid_vehicle_telemetry"
        # 由当前位置到天体中心的距离估算局部重力 g = μ / r²。
        gravity = body_mu / radius**2 if radius > 0 else 0.0
        up_cosine = max(-1.0, min(1.0, float(direction[0])))
        # 将沿箭体轴线的腿长偏移投影到竖直方向，再从地表高度中扣除。
        # 这个公式以地面近似水平为前提，估算着陆腿脚端离地高度。
        height = surface_altitude - self.config.leg_offset_m * max(0.0, up_cosine)
        if not reason and dt > self.config.max_dt_s:
            reason = (f"simulation_step_too_large: {dt:.3f}s > "
                      f"{self.config.max_dt_s:.3f}s")
        # 三维位置是可选回放数据，缺失或非有限时将三个分量留空。
        x, y, z = position if position is not None and all(map(isfinite, position)) else (None, None, None)
        state = FlightState(
            ut_s=ut, dt_s=dt, height_m=height, vertical_speed_mps=vertical_speed,
            up_cosine=up_cosine,
            angular_rate_rps=sqrt(sum(float(x)**2 for x in angular_velocity)),
            mass_kg=mass, dry_mass_kg=dry_mass, max_thrust_n=thrust,
            actual_thrust_n=actual_thrust, engines_active=engines_active,
            gravity_mps2=gravity, grounded=grounded, valid=not reason,
            invalid_reason=reason, sample_age_s=age,
            body_position_x_m=x, body_position_y_m=y, body_position_z_m=z,
            main_propellant_mass_kg=main_propellant_mass_kg,
        )

        # 有落点参考系时补读导航测量。基础与补充遥测共用同一个采样开始时间，以检查整帧时效。
        return self._read_target_state(state, start) if self.target_frame is not None else state

    def configure_target(self, east_m: float, north_m: float, latitude: float | None,
                            longitude: float | None, altitude_m: float | None) -> VehicleModel:
        try:
            self._assert_vessel()
            radius = float(self.body.equatorial_radius)
            if latitude is None or longitude is None:
                # 试飞可通过相对发射点的东、北偏移指定附近的目标。
                origin_lat = float(self.flight.latitude)
                origin_lon = float(self.flight.longitude)
                # 小范围近似下，东西向角度按当地纬度圈半径换算，南北向按天体半径换算。
                east_radius = radius * cos(radians(origin_lat))
                if abs(east_radius) < 1.0:
                    raise TelemetryError("Use absolute coordinates near the poles")
                latitude = origin_lat + degrees(north_m / radius)
                longitude = (origin_lon + degrees(east_m / east_radius) + 180.0) % 360.0 - 180.0
            if not -90.0 <= latitude <= 90.0:
                raise TelemetryError("Landing target latitude is out of range")
            self.target_latitude, self.target_longitude = latitude, longitude
            terrain_m = float(self.body.surface_height(latitude, longitude))
            # 用户输入的是海拔。创建落点参考系时将它转为相对地形的高度，允许在地形上方设置目标平面。
            target_altitude = terrain_m if altitude_m is None else altitude_m
            target_frame = self.body.surface_reference_frame(latitude, longitude, target_altitude - terrain_m)
            self._stop_vector_drawing()
            self.target_frame = target_frame
            self.target_flight = self.vessel.flight(self.target_frame)
            engine_isp = [float(e.kerbin_sea_level_specific_impulse) for e in self.engines]
            # 用所选发动机中较小的海平面比冲做耗油估算。
            self.target_isp_s = min(engine_isp)
            if not isfinite(self.target_isp_s) or self.target_isp_s <= 0.0:
                raise TelemetryError("Selected engines need a positive sea-level specific impulse")
            # 一次采样大气密度表交给预测器。后续每个时间步在本地插值，避免逐步向游戏查询。
            density_step = 2000.0
            depth = float(self.body.atmosphere_depth)
            densities = tuple(float(self.body.density_at(index * density_step))
                              for index in range(ceil(depth / density_step))) + (0.0,)
            self._assert_vessel()
            return VehicleModel(radius, float(self.body.gravitational_parameter),
                                      float(self.body.rotational_speed), latitude, target_altitude,
                                      self.config.leg_offset_m, densities, density_step)
        except TelemetryError:
            raise
        except Exception as exc:
            raise TelemetryError(f"Landing target or propulsion setup failed: {exc}") from exc

    def _read_target_state(self, state: FlightState, start: float) -> FlightState:
        try:
            # kRPC 在目标局部系使用（上、北、东），控制器统一使用（东、北、上）。
            position = tuple(reversed(self.vessel.position(self.target_frame)))
            velocity = tuple(reversed(self.vessel.velocity(self.target_frame)))
            direction = tuple(reversed(self.vessel.direction(self.target_frame)))
            # 空气阻力按同一轴序转换。动压是标量，用来从阻力大小估计等效阻力面积。
            drag = tuple(reversed(self.target_flight.drag))
            dynamic_pressure = float(self.target_flight.dynamic_pressure)
            self._assert_vessel()
            age = monotonic() - start
            end_ut = float(self.space_center.ut)
            if age > self.config.max_sample_age_s or end_ut - state.ut_s > self.config.max_sample_age_s:
                state = replace(state, valid=False, invalid_reason="stale_target_sample", sample_age_s=age)
            else:
                state = replace(state, sample_age_s=age)
            self.last_sample_wall = monotonic()
            navigation = NavigationSample(position, velocity, direction, drag, dynamic_pressure, self.target_isp_s)
            # 定点控制的竖直速度和方向分量统一取落点局部系。基础腿端离地高度仍是相对地形的值。
            return replace(state, vertical_speed_mps=velocity[2], up_cosine=direction[2], navigation=navigation)
        except TelemetryError:
            raise
        except Exception as exc:
            raise TelemetryError(f"Target-relative telemetry failed: {exc}") from exc

    def apply(self, command: ActuatorCommand, plan: GuidancePlan) -> None:
        try:
            self._assert_vessel()
            # 下发指令前，用游戏时间检查制导计划，用单调时钟检查遥测是否过期。
            if float(self.space_center.ut) > plan.valid_until_ut_s:
                raise TelemetryError("Guidance plan expired before actuation")
            if self.last_sample_wall is None or monotonic() - self.last_sample_wall > self.config.max_sample_age_s:
                raise TelemetryError("Telemetry expired before actuation")
            # 收起和展开都是明确的命令。None 时保持当前状态。
            if command.legs is not None:
                self.vessel.control.legs = command.legs
            if command.rcs is not None and command.rcs != self.last_rcs_command:
                if self.original_rcs is None:
                    self.original_rcs = bool(self.vessel.control.rcs)
                self.vessel.control.rcs = command.rcs
                self.last_rcs_command = command.rcs
            # 没有定点指向时用当地竖直向上。有定点指向时把分量换回 kRPC 顺序。
            if command.target_up or command.target_direction is not None:
                ap = self.vessel.auto_pilot
                if command.target_direction is None:
                    frame, direction = self.surface_frame, (1.0, 0.0, 0.0)
                else:
                    if self.target_frame is None:
                        raise TelemetryError("Landing target frame is not configured")
                    frame, direction = self.target_frame, tuple(reversed(command.target_direction))
                # 由脚本接管自动驾驶时先配置参考系和方向。后续控制周期更新目标方向。
                if not self.autopilot_engaged:
                    ap.reference_frame = frame
                    ap.target_direction = direction
                    ap.engaged = True
                    self.autopilot_engaged = True
                else:
                    ap.target_direction = direction
            if command.stage_next:
                # 分级相当于按一次空格键。先设置油门，分级后立即确认活动飞船。
                self.vessel.control.throttle = command.throttle
                self.vessel.control.activate_next_stage()
                self._assert_vessel()
            # 逐台点火时，检查尚未启用的发动机能否重启。
            if command.activate_engines and not command.stage_next:
                for engine in self.engines:
                    if not engine.active:
                        if not engine.can_restart:
                            raise TelemetryError("Selected engine cannot restart")
                        engine.active = True
            self.vessel.control.throttle = command.throttle
            # 关停支持关闭的发动机，并解除由本接口启用的自动驾驶。
            if command.shutdown_engines:
                for engine in self.engines:
                    if engine.active and engine.can_shutdown:
                        engine.active = False
                if self.autopilot_engaged:
                    self.vessel.auto_pilot.engaged = False
                    self.autopilot_engaged = False
        except TelemetryError:
            raise
        except Exception as exc:
            raise TelemetryError(f"kRPC actuation failed: {exc}") from exc

    def draw_vectors(self, navigation: NavigationSample, impact_position: Vector | None,
                     target_direction: Vector | None) -> None:
        if self.target_frame is None or self._drawing_failed:
            return
        # 整组替换同一帧的预测和指令。画线只取最新值，避免积压过期的控制帧。
        self._vector_targets = (impact_position, target_direction)
        if self._vector_thread is None:
            self._vector_stop.clear()
            worker = Thread(target=self._vector_loop, args=(navigation,), name="kRPC-vectors", daemon=True)
            try:
                worker.start()
                self._vector_thread = worker
            except RuntimeError as exc:
                self._disable_drawing(exc)

    def _vector_loop(self, first: NavigationSample) -> None:
        # 单独按墙钟调度显示。首帧使用现有遥测，之后只为画线读取位置和速度。
        origin, velocity = first.position, first.velocity
        deadline = monotonic()
        try:
            while not self._vector_stop.is_set():
                self._draw_vector_frame(origin, velocity, *self._vector_targets)
                # 扣除 RPC 用时，慢帧不补画。
                now = monotonic()
                deadline = max(deadline + VECTOR_PERIOD_S, now)
                if self._vector_stop.wait(deadline - now):
                    break
                origin = tuple(reversed(self.vessel.position(self.target_frame)))
                velocity = tuple(reversed(self.vessel.velocity(self.target_frame)))
        except Exception as exc:
            self._disable_drawing(exc)

    def _disable_drawing(self, exc: Exception) -> None:
        self._drawing_failed = True
        self._remove_vector_lines()
        print(f"kRPC 画线已关闭，飞行控制继续运行。原因是 {exc}", file=stderr)

    def _stop_vector_drawing(self) -> None:
        if self._vector_thread is not None:
            self._vector_stop.set()
            self._vector_thread.join()
            self._vector_thread = None
        self._remove_vector_lines()

    def _draw_vector_frame(self, origin: Vector, velocity: Vector, impact_position: Vector | None,
                           target_direction: Vector | None) -> None:
        velocity_tip = add(origin, limit(velocity, 250.0))
        direction_tip = add(origin, scale(target_direction, 50.0)) if target_direction is not None else None
        # 预测点的竖直分量是触地时的质心高度。画线落在目标平面上方一米，便于观察。
        impact_tip = (*impact_position[:2], 1.0) if impact_position is not None else None
        self._set_vector_line("velocity", origin, velocity_tip if velocity_tip != origin else None, (0.2, 1.0, 0.3))
        self._set_vector_line("direction", origin, direction_tip, (0.1, 0.65, 1.0))
        self._set_vector_line("impact", origin, impact_tip, (1.0, 0.55, 0.1))

    def _set_vector_line(self, name: str, start: Vector, end: Vector | None, color: Vector) -> None:
        line = self._vector_lines.get(name)
        if end is None:
            if line is not None:
                line.remove()
                del self._vector_lines[name]
            return
        # Drawing 的端点要按目标参考系的上、北、东顺序传入。
        start_rpc, end_rpc = tuple(reversed(start)), tuple(reversed(end))
        if line is None:
            line = self.connection.drawing.add_line(start_rpc, end_rpc, self.target_frame)
            self._vector_lines[name] = line
            line.color = color
            line.thickness = 0.15
        else:
            line.start = start_rpc
            line.end = end_rpc

    def _remove_vector_lines(self) -> None:
        # 只清理本控制器创建的对象，其他 kRPC 客户端的标记归各自管理。
        for line in self._vector_lines.values():
            try:
                line.remove()
            except Exception:
                pass
        self._vector_lines.clear()

    def safe_stop(self) -> None:
        # 断开 kRPC 时游戏会保留油门值。趁连接可用，尝试给绑定的飞船归零油门。
        # 即使当前活动飞船已经切换，也仍使用初始化时绑定的飞船引用。
        try:
            self.vessel.control.throttle = 0.0
        except Exception:
            pass
        if self.autopilot_engaged:
            try:
                self.vessel.auto_pilot.engaged = False
                self.autopilot_engaged = False
            except Exception:
                pass

    # 清理本次画线并恢复脚本接管前的 RCS 设置，然后释放连接。连接丢失时允许清理返回。
    def close(self) -> None:
        self._stop_vector_drawing()
        if self.original_rcs is not None:
            try:
                self.vessel.control.rcs = self.original_rcs
            except Exception:
                pass
        try:
            self.connection.close()
        except Exception:
            pass
