# 用离线飞行和模拟 kRPC 对象覆盖控制流程、遥测边界、执行结果与日志。测试不连接 KSP。
from __future__ import annotations

import csv
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from landing.actuator import ActuatorManager
from landing.controller import FullThrottleAscentController, VerticalVelocityPID
from landing.guidance import VerticalGuidance
from landing.krpc_interface import KrpcConfig, KrpcInterface, TelemetryError
from landing.recorder import FlightRecorder
from landing.runtime import LandingRuntime
from landing.simulation.simulator import SimulatedInterface
from landing.state_machine import LandingStateMachine
from landing.types import ActuatorCommand, ControlDemand, FlightState, GuidancePlan, NavigationSample, Phase


# 从 500 米高处直线下降，供额定推力和低推力着陆测试使用。
def run_simulation(path: Path, thrust_n: float = 250_000.0):
    adapter = SimulatedInterface(0.0, 0.0, max_thrust_n=thrust_n, height_m=500.0,
                                 vertical_speed_mps=-50.0, fuel_kg=3000.0)
    return fly(adapter, path, None)


# 从地面开始，允许更换顶点、落点偏移和燃料，比较阶段与触地结果。
def run_launch_simulation(path: Path, target_height_m: float = 500.0,
                          east_m: float = 0.0, north_m: float = 0.0, fuel_kg: float = 8000.0):
    adapter = SimulatedInterface(east_m, north_m, fuel_kg=fuel_kg)
    return fly(adapter, path, target_height_m)


# 用与命令行一致的 PID 参数运行，再重读 CSV，联合检查飞行结果和记录中的每帧决策。
def fly(adapter: SimulatedInterface, path: Path, target_height_m: float | None):
    result = LandingRuntime(
        adapter, VerticalGuidance(adapter.model), LandingStateMachine(target_height_m=target_height_m),
        VerticalVelocityPID(kp=1.8, ki=0.05), ActuatorManager(), FlightRecorder(path), realtime=False,
    ).run()
    with path.open(newline="", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))
    return result, rows


def plan_for_state(state: FlightState, target_speed_mps: float = 0.0) -> GuidancePlan:
    # 适配器测试只需要时间有效的命令，完整的制导逻辑由飞行仿真覆盖。
    return GuidancePlan(0.0, target_speed_mps, 0.0, state.ut_s, state.ut_s + 0.6,
                        True, "test", 0.0, 0.0, 0.0)


# 用离线仿真检查制导、控制、执行和日志的配合。
class LandingSimulationTests(unittest.TestCase):
    def test_launch_to_selected_apex_then_land(self):
        # 从地面起飞，检查 500 米目标顶点的误差、阶段切换、油门和软着陆结果。
        with tempfile.TemporaryDirectory() as directory:
            result, rows = run_launch_simulation(Path(directory) / "launch.csv")
        self.assertTrue(result.soft_landing)
        self.assertLess(abs(max(float(r["height_m"]) for r in rows) - 500.0), 3.0)
        self.assertEqual(rows[0]["phase"], Phase.PRELAUNCH.value)
        transitions = [(r["phase"], r["phase_reason"]) for r in rows if r["phase_changed"] == "True"]
        self.assertIn((Phase.TERMINAL_COAST.value, "predicted_apex_target"), transitions)
        self.assertEqual(transitions[-1], (Phase.TOUCHDOWN_SHUTDOWN.value, "ground_contact"))
        self.assertEqual(next(r for r in rows if r["phase"] == Phase.LAUNCH_ASCENT.value)["actuator_throttle"], "1.0")
        self.assertEqual(next(r for r in rows if r["phase"] == Phase.TERMINAL_COAST.value)["actuator_throttle"], "0.0")
        self.assertFalse(any(r["phase"] == Phase.LAUNCH_ASCENT.value and r["touchdown_speed_mps"]
                             for r in rows))

    def test_launch_refuses_insufficient_liftoff_thrust(self):
        # 最大推力小于火箭重量时，运行器应抛出异常并把油门归零。
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "cannot_liftoff.csv"
            adapter = SimulatedInterface(max_thrust_n=90_000.0)
            runtime = LandingRuntime(
                adapter, VerticalGuidance(adapter.model),
                LandingStateMachine(target_height_m=500.0),
                VerticalVelocityPID(), ActuatorManager(), FlightRecorder(path),
                realtime=False,
            )
            with self.assertRaisesRegex(ValueError, "cannot lift"):
                runtime.run()
            self.assertEqual(adapter.actual_thrust_n, 0.0)

    def test_nominal_landing_and_decision_record(self):
        # 检查按制动余量点火、触地时油门归零，以及日志是否记录推力限幅。
        with tempfile.TemporaryDirectory() as directory:
            result, rows = run_simulation(Path(directory) / "flight.csv")
        self.assertTrue(result.soft_landing)
        self.assertLessEqual(result.touchdown_speed_estimate_mps, 2.5)
        self.assertGreater(result.fuel_used_kg, 0)
        transitions = [(r["phase"], r["phase_reason"]) for r in rows if r["phase_changed"] == "True"]
        self.assertEqual(transitions[0], (Phase.LANDING_BURN.value, "predicted_braking_margin"))
        self.assertEqual(transitions[-1], (Phase.TOUCHDOWN_SHUTDOWN.value, "ground_contact"))
        self.assertEqual(rows[-1]["actuator_throttle"], "0.0")
        self.assertTrue(any(r["actuator_saturated"] == "True" for r in rows))

    def test_insufficient_thrust_reports_hard_contact(self):
        # 降低最大推力，验证较高的触地速度会被判为硬着陆，且日志标出不可行的计划。
        with tempfile.TemporaryDirectory() as directory:
            result, rows = run_simulation(Path(directory) / "weak.csv", thrust_n=90000.0)
        self.assertTrue(result.landed)
        self.assertFalse(result.soft_landing)
        self.assertGreater(result.touchdown_speed_estimate_mps, 2.5)
        self.assertTrue(any(r["plan_feasible"] == "False" for r in rows))

    def test_invalid_sample_stops_and_records_error(self):
        # 让首帧有效、后续帧无效，验证运行器会停止、归零油门并写入错误行。
        class BrokenSimulation(SimulatedInterface):
            def read_state(self):
                state = super().read_state()
                if state.ut_s > 0:
                    return replace(state, valid=False, invalid_reason="test_invalid")
                return state

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "error.csv"
            adapter = BrokenSimulation(height_m=500.0, vertical_speed_mps=-50.0)
            runtime = LandingRuntime(adapter, VerticalGuidance(adapter.model), LandingStateMachine(target_height_m=None),
                                     VerticalVelocityPID(), ActuatorManager(),
                                     FlightRecorder(path), realtime=False)
            with self.assertRaises(TelemetryError):
                runtime.run()
            with path.open(newline="", encoding="utf-8") as file:
                rows = list(csv.DictReader(file))
        self.assertEqual(rows[-1]["event"], "error")
        self.assertIn("test_invalid", rows[-1]["error"])
        self.assertEqual(adapter.actual_thrust_n, 0.0)

    def test_attitude_limit_is_exposed_to_guidance_and_pid(self):
        # 大倾角会增加回正时间。执行器限制油门后，速度 PID 暂停积分。
        simulator = SimulatedInterface(height_m=500.0, vertical_speed_mps=-30.0)
        state = simulator.read_state()
        upright = state.navigation
        assert upright is not None
        tilted = replace(upright, direction=(0.8660254, 0.0, 0.5))
        state = replace(state, up_cosine=0.5, navigation=tilted)
        guidance = VerticalGuidance(simulator.model)
        level_prediction = guidance.predict(state, upright, Phase.BALLISTIC_DESCENT)
        tilted_prediction = guidance.predict(state, tilted, Phase.BALLISTIC_DESCENT)
        self.assertGreater(tilted_prediction.stop_distance_m, level_prediction.stop_distance_m)
        demand = ControlDemand(vertical_thrust_n=200000.0,
                               raw_vertical_thrust_n=200000.0,
                               velocity_error_mps=10.0)
        command, feedback = ActuatorManager().map(state, Phase.LANDING_BURN, demand)
        self.assertEqual(command.throttle, 0.0)
        self.assertTrue(feedback.saturated)
        self.assertTrue(feedback.attitude_limited)
        plan = plan_for_state(state, target_speed_mps=-20.0)
        pid = VerticalVelocityPID()
        pid.calculate(state, plan, feedback)
        self.assertEqual(pid.integral, 0.0)

    def test_launch_waits_for_upright_attitude_before_staging(self):
        # 先让箭体倾斜，再把它扶正，比较两种姿态下的起飞分级命令。
        state = replace(SimulatedInterface().read_state(), up_cosine=0.8, engines_active=False)
        demand = ControlDemand(200000.0, 200000.0, 80.0)
        manager = ActuatorManager(stage_on_launch=True)
        command, feedback = manager.map(state, Phase.LAUNCH_ASCENT, demand)
        self.assertEqual(command.throttle, 0.0)
        self.assertFalse(command.stage_next)
        self.assertFalse(command.activate_engines)
        self.assertTrue(feedback.attitude_limited)
        upright = replace(state, up_cosine=1.0)
        command, _ = manager.map(upright, Phase.LAUNCH_ASCENT, demand)
        self.assertTrue(command.stage_next)

    def test_ascent_uses_full_throttle_even_above_previous_speed_target(self):
        # 构造实际上升速度超过参考值的工况，检查起飞控制器仍请求全油门。
        state = SimulatedInterface(height_m=100.0, vertical_speed_mps=200.0).read_state()
        plan = plan_for_state(state, target_speed_mps=100.0)
        demand = FullThrottleAscentController().calculate(state, plan)
        self.assertLess(demand.velocity_error_mps, 0.0)
        command, _ = ActuatorManager().map(state, Phase.LAUNCH_ASCENT, demand)
        self.assertEqual(command.throttle, 1.0)


    # 20 km 定点工况覆盖完整阶段顺序，同时检查无推力阶段、RCS 对准、收放腿及落点误差。
    def test_20km_flight_counts_down_aligns_corrects_and_lands_on_target(self):
        with tempfile.TemporaryDirectory() as directory:
            result, rows = run_launch_simulation(Path(directory) / "flight_20km.csv", 20_000.0, 250.0, 100.0)
        self.assertTrue(result.soft_landing)
        self.assertTrue(result.on_target)
        self.assertLess(result.miss_m, 15.0)
        self.assertAlmostEqual(result.apex_m, 20_000.0, delta=150.0)
        self.assertEqual(rows[0]["phase"], "prelaunch")
        transitions = [row for row in rows if row["phase_changed"] == "True"]
        self.assertEqual([row["phase"] for row in transitions], [
            "countdown", "launch_ascent", "terminal_coast", "correction_align",
            "correction_burn", "ballistic_descent", "landing_burn", "touchdown_shutdown",
        ])
        self.assertGreaterEqual(float(transitions[1]["ut_s"]) - float(transitions[0]["ut_s"]), 3.0)
        for row in rows:
            if row["phase"] in ("countdown", "correction_align", "ballistic_descent"):
                self.assertEqual(float(row["actuator_throttle"]), 0.0)
        first_correction = transitions[4]
        self.assertEqual(first_correction["rcs_command"], "True")
        self.assertLessEqual(float(first_correction["attitude_error_deg"]), 8.0)
        self.assertGreater(float(first_correction["actuator_throttle"]), 0.0)
        self.assertTrue(any(row["legs_command"] == "False" for row in rows))
        self.assertTrue(any(row["legs_command"] == "True" for row in rows))

    def test_large_late_offset_aligns_before_touchdown(self):
        # 用 KSP 试飞后段的水平偏差和下降速度初始化离线仿真，验证能够先对点再触地。
        adapter = SimulatedInterface(213.56, 0.0, max_thrust_n=168_800.0, fuel_kg=3800.0,
                                     dry_mass_kg=3818.0, height_m=127.02, vertical_speed_mps=-47.77)
        adapter.velocity = (13.97, 0.0, -47.77)
        adapter.specific_impulse_s = 260.0
        adapter.drag_area_m2 = 4.0
        with tempfile.TemporaryDirectory() as directory:
            result, rows = fly(adapter, Path(directory) / "late_offset.csv", None)

        # 对点应只启动一次，并因位置和速度达标而结束。对点期间要保有离地高度。
        reasons = [row["phase_reason"] for row in rows]
        self.assertEqual(reasons.count("landing_alignment_started"), 1)
        self.assertIn("landing_alignment_complete", reasons)
        self.assertTrue(result.soft_landing)
        self.assertLess(result.miss_m, 2.0)
        alignment = [row for row in rows if row["plan_status"] == "align_above_target"]
        self.assertTrue(alignment)
        self.assertGreater(min(float(row["target_leg_height_m"]) for row in alignment), 20.0)
        # 此工况在接近悬停时完成对点。接地前仍应持续有推力。
        end = reasons.index("landing_alignment_complete")
        self.assertTrue(all(float(row["actuator_throttle"]) > 0.0 for row in rows[end:-1]))

    def test_alignment_to_descent_keeps_thrust_until_contact(self):
        # VAB 回放进入对点时的近似状态。在约 96 m 处仍以约 9 m/s 下降时完成对点。
        adapter = SimulatedInterface(-25.53, -7.44, max_thrust_n=171_118.0, fuel_kg=2159.0,
                                     dry_mass_kg=4663.0, height_m=346.55, vertical_speed_mps=-86.82)
        adapter.velocity = (-4.77, -0.76, -86.82)
        adapter.specific_impulse_s = 260.0
        adapter.drag_area_m2 = 4.0
        with tempfile.TemporaryDirectory() as directory:
            result, rows = fly(adapter, Path(directory) / "vab.csv", None)
        end = next(i for i, row in enumerate(rows) if row["phase_reason"] == "landing_alignment_complete")
        self.assertGreater(float(rows[end]["target_leg_height_m"]), 90.0)
        self.assertLess(float(rows[end - 1]["plan_target_vertical_speed_mps"]), -8.0)
        descent = rows[end:-1]
        for previous, current in zip(rows[end - 1:], descent):
            change = float(current["plan_target_vertical_speed_mps"]) - float(previous["plan_target_vertical_speed_mps"])
            self.assertGreaterEqual(change, -2.5 * float(current["dt_s"]) - 1e-9)
            self.assertLess(abs(float(current["actuator_throttle"]) - float(previous["actuator_throttle"])), 0.08)
            self.assertGreater(float(current["actuator_throttle"]), 0.0)
            self.assertGreater(float(current["actual_thrust_n"]), 0.0)
        self.assertLess(max(-float(r["vertical_speed_mps"]) for r in descent), 20.0)
        self.assertLess(result.miss_m, 1.0)
        self.assertTrue(result.soft_landing)
        self.assertEqual(rows[-1]["phase"], Phase.TOUCHDOWN_SHUTDOWN.value)
        self.assertEqual(float(rows[-1]["actuator_throttle"]), 0.0)

    def test_descent_uses_game_time_and_yields_to_braking(self):
        # 从悬停退出对点，首步跨过加速度变化段，随后改用较短的游戏步长。
        adapter = SimulatedInterface(0.0, 0.0, height_m=80.0)
        state = adapter.read_state()
        guidance = VerticalGuidance(adapter.model)
        phase = Phase.LANDING_BURN
        prediction = guidance.predict(state, state.navigation, phase)
        guidance.plan(state, phase, prediction, None, alignment_height_m=80.0)
        for dt in (0.25, 0.02, 0.08):
            state = replace(state, ut_s=state.ut_s + dt, dt_s=dt)
            plan = guidance.plan(state, phase, prediction, None)
            self.assertAlmostEqual(plan.feedforward_accel_mps2, -2.5)
            self.assertAlmostEqual(plan.target_vertical_speed_mps, -2.5 * (state.ut_s - 0.5 * 2.5 / 16.0))

        # 突然只剩很小的制动空间时，恢复下降不得削弱原制动指令。
        state = replace(state, vertical_speed_mps=-12.0)
        urgent = replace(prediction, target_leg_height_m=2.0, stop_distance_m=8.0)
        normal = VerticalGuidance(adapter.model).plan(state, phase, urgent, None)
        self.assertEqual(guidance.plan(state, phase, urgent, None), normal)
        self.assertGreater(normal.feedforward_accel_mps2, 0.0)
        self.assertEqual(guidance.plan(state, phase, prediction, None),
                         VerticalGuidance(adapter.model).plan(state, phase, prediction, None))

    # 保持相同的向东推力请求，只改动压，检查指令方向收近竖直并报告横向限幅。
    def test_landing_tilt_reduces_at_high_dynamic_pressure(self):
        state = SimulatedInterface(height_m=1000.0).read_state()
        sample = state.navigation
        assert sample is not None
        demand = ControlDemand(100_000.0, 100_000.0, 0.0, east_thrust_n=50_000.0)
        manager = ActuatorManager()
        low_pressure, _ = manager.map(state, Phase.LANDING_BURN, demand, navigation=sample)
        high_pressure, feedback = manager.map(
            state, Phase.LANDING_BURN, demand, navigation=replace(sample, dynamic_pressure_pa=24_600.0),
        )
        assert low_pressure.target_direction is not None and high_pressure.target_direction is not None
        self.assertGreater(low_pressure.target_direction[0], 0.25)
        self.assertLess(high_pressure.target_direction[0], 0.025)
        self.assertTrue(feedback.horizontal_limited)

    # 减少初始燃料触发提前停推，预计顶点低于目标，剩余资源仍应足够软着陆。
    def test_landing_reserve_ends_ascent_early_when_fuel_is_low(self):
        with tempfile.TemporaryDirectory() as directory:
            result, rows = run_launch_simulation(
                Path(directory) / "low_fuel.csv", 20_000.0, 250.0, 100.0, fuel_kg=3000.0,
            )
        self.assertLess(result.apex_m, 20_000.0)
        self.assertTrue(result.soft_landing)
        self.assertTrue(any(row["phase_reason"] == "landing_fuel_reserve" for row in rows))
        self.assertGreater(float(rows[-1]["available_resource_mass_kg"]), 0.0)
        self.assertEqual(rows[-1]["available_resource_mass_kg"], rows[-1]["main_propellant_mass_kg"])


# 保留自动驾驶写入的状态和方向，供适配器测试断言。
class FakeAutoPilot:
    def __init__(self):
        self.engaged = False
        self.reference_frame = None
        self.target_direction = None

# 提供测试需要的 kRPC 飞船属性，并记录读取飞行数据时使用的参考系。
class FakeVessel:
    def __init__(self):
        self.surface_reference_frame = object()
        self.body = SimpleNamespace(reference_frame=object(), gravitational_parameter=3.5316e12,
                                    equatorial_radius=600000.0)
        self.orbit = SimpleNamespace(body=self.body)
        self.control = SimpleNamespace(throttle=0.4, legs=False, current_stage=2)
        self.auto_pilot = FakeAutoPilot()
        self.liquid_fuel = SimpleNamespace(name="LiquidFuel", ratio=0.9, total_resource_available=270.0)
        self.oxidizer = SimpleNamespace(name="Oxidizer", ratio=1.1, total_resource_available=330.0)
        self.engine = SimpleNamespace(active=True, available_thrust=200000.0,
                                      thrust=0.0, can_restart=True, can_shutdown=True, has_fuel=True,
                                      propellants=[self.liquid_fuel, self.oxidizer],
                                      part=SimpleNamespace(tag="landing", stage=1))
        self.parts = SimpleNamespace(engines=[self.engine])
        self.mass = 10000.0
        self.dry_mass = 7000.0
        self.situation = "flying"
        self.flight_data = SimpleNamespace(surface_altitude=110.0, vertical_speed=-20.0,
                                           mean_altitude=100.0)
        self.flight_frame = None
        self.direction_vector = (0.8, 0.6, 0.0)

    def flight(self, frame):
        self.flight_frame = frame
        return self.flight_data

    def direction(self, frame):
        assert frame is self.surface_reference_frame
        return self.direction_vector

    def angular_velocity(self, frame):
        assert frame is self.surface_reference_frame
        return (0.0, 0.0, 0.1)


# 用假飞船和假连接验证 kRPC 接口的输入输出及异常处理。
# 用 Python 对象模拟游戏服务。通过对象身份区分参考系，用固定 UT 复现采样边界。
class KrpcBoundaryTests(unittest.TestCase):
    def setUp(self):
        self.vessel = FakeVessel()
        self.space_center = SimpleNamespace(active_vessel=self.vessel, ut=10.0,
                                            VesselSituation=SimpleNamespace(pre_launch="pre_launch",
                                                                            landed="landed", splashed="splashed"))
        self.space_center.Resources = SimpleNamespace(density=lambda name: {"LiquidFuel": 5.0, "Oxidizer": 5.0}[name])
        self.connection = SimpleNamespace(space_center=self.space_center, close=lambda: None)
        self.adapter = KrpcInterface(self.connection, KrpcConfig(leg_offset_m=10.0))

    def test_main_propellant_follows_reachable_mixture_and_preserves_total_resources(self):
        self.vessel.liquid_fuel.total_resource_available = 720.0
        self.vessel.oxidizer.total_resource_available = 880.0
        self.vessel.mass = 15_480.0
        state = self.adapter.read_state()
        self.assertAlmostEqual(state.fuel_mass_kg, 8000.0)
        self.assertAlmostEqual(state.resource_mass_kg, 8480.0)

        # 氧化剂只能配给 45 单位液体燃料。剩余液体燃料和 RCS 资源仍有质量。
        self.space_center.ut += 0.05
        self.vessel.liquid_fuel.total_resource_available = 90.0
        self.vessel.oxidizer.total_resource_available = 55.0
        self.vessel.mass = 8_205.0
        state = self.adapter.read_state()
        self.assertAlmostEqual(state.fuel_mass_kg, 500.0)
        self.assertAlmostEqual(state.resource_mass_kg, 1205.0)

        self.space_center.ut += 0.05
        self.vessel.oxidizer.total_resource_available = 0.0
        self.vessel.mass = 7_930.0
        state = self.adapter.read_state()
        self.assertEqual(state.fuel_mass_kg, 0.0)
        self.assertAlmostEqual(state.resource_mass_kg, 930.0)

        # 上升阶段也直接使用能够消耗的主推进剂余量。
        navigation = NavigationSample((0.0, 0.0, 200.0), (0.0, 0.0, 50.0), (0.0, 0.0, 1.0),
                                      (0.0, 0.0, 0.0), 0.0, 250.0)
        guidance = VerticalGuidance(SimulatedInterface().model)
        prediction = guidance.predict(state, navigation, Phase.LAUNCH_ASCENT)
        self.assertLess(prediction.fuel_budget_kg, state.resource_mass_kg)
        machine = LandingStateMachine()
        machine.phase = Phase.LAUNCH_ASCENT
        decision = machine.update(state, prediction, navigation)
        self.assertEqual(decision.phase, Phase.TERMINAL_COAST)
        self.assertEqual(decision.reason, "landing_fuel_reserve")

    def test_shared_tanks_are_not_counted_twice(self):
        self.vessel.parts.engines.append(SimpleNamespace(**vars(self.vessel.engine)))
        adapter = KrpcInterface(self.connection, KrpcConfig(leg_offset_m=10.0))
        self.vessel.mass += 480.0
        state = adapter.read_state()
        self.assertAlmostEqual(state.fuel_mass_kg, 3000.0)
        self.assertAlmostEqual(state.resource_mass_kg, 3480.0)

    def test_stationary_body_frame_height_projection_and_commands(self):
        # 检查天体参考系、腿端高度换算，以及油门、着陆腿和自动驾驶的动作。
        self.assertIs(self.vessel.flight_frame, self.vessel.body.reference_frame)
        state = self.adapter.read_state()
        self.assertAlmostEqual(state.height_m, 102.0)
        self.assertEqual(state.vertical_speed_mps, -20.0)
        self.assertTrue(state.valid)
        plan = plan_for_state(state)
        command = ActuatorCommand(0.6, True, True, True, False)
        self.adapter.apply(command, plan)
        self.assertEqual(self.vessel.control.throttle, 0.6)
        self.assertTrue(self.vessel.control.legs)
        self.assertTrue(self.vessel.auto_pilot.engaged)
        self.assertEqual(self.vessel.auto_pilot.target_direction, (1.0, 0.0, 0.0))
        shutdown = ActuatorCommand(0.0, False, True, False, True)
        self.adapter.apply(shutdown, plan)
        self.assertFalse(self.vessel.auto_pilot.engaged)
        self.assertEqual(self.vessel.control.throttle, 0.0)

    def test_drawing_reuses_lines_and_converts_target_coordinates(self):
        frame = object()
        self.adapter.target_frame = frame
        lines = [Mock(), Mock(), Mock()]
        self.connection.drawing = SimpleNamespace(add_line=Mock(side_effect=lines))
        navigation = NavigationSample((10.0, 20.0, 30.0), (3.0, 5.0, 8.0), (0.0, 0.0, 1.0),
                                      (0.0, 0.0, 0.0), 0.0, 250.0)
        target_direction = (0.0, 0.0, 1.0)
        draw = self.adapter._draw_vector_frame
        draw(navigation.position, navigation.velocity, (60.0, 70.0, 8.5), target_direction)
        calls = self.connection.drawing.add_line.call_args_list
        self.assertEqual(len(calls), 3)
        self.assertEqual(calls[0].args, ((30.0, 20.0, 10.0), (38.0, 25.0, 13.0), frame))
        self.assertEqual(calls[1].args, ((30.0, 20.0, 10.0), (80.0, 20.0, 10.0), frame))
        self.assertEqual(calls[2].args, ((30.0, 20.0, 10.0), (1.0, 70.0, 60.0), frame))

        moved = (20.0, 30.0, 40.0)
        draw(moved, navigation.velocity, (80.0, 90.0, 8.5), target_direction)
        self.assertEqual(lines[0].start, (40.0, 30.0, 20.0))
        self.assertEqual(lines[2].end, (1.0, 90.0, 80.0))
        self.assertEqual(self.connection.drawing.add_line.call_count, 3)
        draw(moved, navigation.velocity, None, target_direction)
        lines[2].remove.assert_called_once()

        self.adapter.close()
        for line in lines:
            line.remove.assert_called_once()

    def test_vectors_refresh_at_60_hz_between_control_updates(self):
        self.adapter.target_frame = object()
        self.vessel.position = Mock(return_value=(40.0, 30.0, 20.0))
        self.vessel.velocity = Mock(return_value=(8.0, 5.0, 3.0))
        navigation = NavigationSample((0.0, 0.0, 30.0), (0.0, 0.0, -5.0), (0.0, 0.0, 1.0),
                                      (0.0, 0.0, 0.0), 0.0, 250.0)
        direction = (0.0, 0.0, 1.0)
        # 三帧分别花费 4 ms，剩余时间才用于等待。只提交一次控制数据。
        clock = [0.0, 0.004, 1/60 + 0.004, 2/60 + 0.004]
        with patch("landing.krpc_interface.monotonic", side_effect=clock), \
                patch.object(self.adapter._vector_stop, "wait", side_effect=[False, False, True]) as wait, \
                patch.object(self.adapter, "_draw_vector_frame") as draw:
            self.adapter.draw_vectors(navigation, None, direction)
            worker = self.adapter._vector_thread
            worker.join(timeout=1)
            self.assertFalse(worker.is_alive())
            self.assertEqual(draw.call_count, 3)
            self.assertEqual(wait.call_count, 3)
            for call in wait.call_args_list:
                self.assertAlmostEqual(call.args[0], 1/60 - 0.004)
            self.assertEqual(draw.call_args.args, ((20.0, 30.0, 40.0), (3.0, 5.0, 8.0), None, direction))
            self.assertEqual(self.vessel.position.call_count, 2)
            self.assertFalse(self.adapter._drawing_failed)
        self.adapter.close()
        self.assertIsNone(self.adapter._vector_thread)

    def test_drawing_failure_only_disables_drawing(self):
        state = self.adapter.read_state()
        self.adapter.target_frame = object()
        add_line = Mock(side_effect=RuntimeError("drawing unavailable"))
        self.connection.drawing = SimpleNamespace(add_line=add_line)
        navigation = NavigationSample((0.0, 0.0, 30.0), (0.0, 0.0, -5.0), (0.0, 0.0, 1.0),
                                      (0.0, 0.0, 0.0), 0.0, 250.0)
        with patch("landing.krpc_interface.stderr"):
            self.adapter.draw_vectors(navigation, None, (0.0, 0.0, 1.0))
            self.adapter._vector_thread.join(timeout=1)
            self.assertTrue(self.adapter._drawing_failed)
            self.adapter.draw_vectors(navigation, None, (0.0, 0.0, 1.0))
        add_line.assert_called_once()
        command = ActuatorCommand(0.35, False, None, False, False)
        self.adapter.apply(command, plan_for_state(state))
        self.assertEqual(self.vessel.control.throttle, 0.35)

    def test_target_frame_converts_vectors_and_applies_rcs(self):
        # 模拟目标平面和目标局部系，验证坐标轴顺序和 RCS 命令的下发。
        frame = object()
        self.vessel.body.rotational_speed = 0.00029
        self.vessel.body.atmosphere_depth = 2000.0
        self.vessel.body.density_at = lambda altitude: 1.2
        self.vessel.body.surface_height = lambda latitude, longitude: 70.0
        self.vessel.engine.kerbin_sea_level_specific_impulse = 300.0
        self.vessel.control.rcs = False
        self.vessel.flight_data.drag = (100.0, 20.0, -50.0)
        self.vessel.flight_data.dynamic_pressure = 200.0
        self.vessel.position = lambda reference: (123.0, 10.0, 20.0)
        self.vessel.velocity = lambda reference: (-10.0, 3.0, 4.0)

        def make_reference(latitude, longitude, altitude):
            self.assertEqual((latitude, longitude, altitude), (-0.1, -74.5, 20.0))
            return frame

        def direction(reference):
            return (1.0, 0.0, 0.0) if reference is frame else self.vessel.direction_vector

        self.vessel.body.surface_reference_frame = make_reference
        self.vessel.direction = direction
        model = self.adapter.configure_target(0.0, 0.0, -0.1, -74.5, 90.0)
        state = self.adapter.read_state()
        sample = state.navigation
        assert sample is not None
        self.assertEqual(model.target_altitude_m, 90.0)
        self.assertEqual(sample.position, (20.0, 10.0, 123.0))
        self.assertEqual(sample.velocity, (4.0, 3.0, -10.0))
        self.assertEqual(sample.direction, (0.0, 0.0, 1.0))
        self.assertEqual(sample.drag_force_n, (-50.0, 20.0, 100.0))
        # 同时检查命令方向在返回游戏接口时反向换轴，以及关闭连接时恢复原 RCS 开关。
        plan = plan_for_state(state)
        command = ActuatorCommand(0.0, False, None, False, False,
                                  target_direction=(0.6, 0.0, 0.8), rcs=True)
        self.adapter.apply(command, plan)
        self.assertTrue(self.vessel.control.rcs)
        self.assertIs(self.vessel.auto_pilot.reference_frame, frame)
        self.assertEqual(self.vessel.auto_pilot.target_direction, (0.8, 0.0, 0.6))
        self.adapter.safe_stop()
        self.adapter.close()
        self.assertFalse(self.vessel.control.rcs)

    def test_leg_commands_follow_phase_and_height(self):
        # 把各阶段的收放命令送到 kRPC 接口，检查边界高度和保留原状态的行为。
        state = self.adapter.read_state()
        manager = ActuatorManager()
        self.vessel.control.legs = True
        cases = (
            (Phase.LAUNCH_ASCENT, 10.0, None, True),
            (Phase.LAUNCH_ASCENT, 10.1, False, False),
            (Phase.TERMINAL_COAST, 14.0, None, False),
            (Phase.LANDING_BURN, 15.1, None, False),
            (Phase.LANDING_BURN, 15.0, True, True),
            (Phase.LANDING_BURN, 14.9, True, True),
            (Phase.TOUCHDOWN_SHUTDOWN, 0.0, None, True),
        )
        for phase, height_m, expected_command, expected_deployed in cases:
            with self.subTest(phase=phase, height_m=height_m):
                sample = replace(state, height_m=height_m)
                command, _ = manager.map(sample, phase, demand=None)
                self.assertIs(command.legs, expected_command)
                plan = plan_for_state(sample)
                self.adapter.apply(command, plan)
                self.assertIs(self.vessel.control.legs, expected_deployed)

    # 分别在关闭和开启轨迹记录时读取遥测，验证回放坐标只在开启后填充。
    def test_optional_trajectory_uses_the_body_fixed_center_of_mass(self):
        # 默认位置字段为空，开启记录后应填入天体参考系下的质心坐标。
        self.vessel.flight_data.center_of_mass = (600100.0, 12.0, -23.0)
        self.assertIsNone(self.adapter.read_state().body_position_x_m)
        adapter = KrpcInterface(self.connection, KrpcConfig(leg_offset_m=10.0, record_trajectory=True))
        state = adapter.read_state()
        self.assertEqual((state.body_position_x_m, state.body_position_y_m, state.body_position_z_m),
                         self.vessel.flight_data.center_of_mass)
        self.assertIs(self.vessel.flight_frame, self.vessel.body.reference_frame)

    # 重复同一 UT 应标为过期。切换飞船后，停止操作仍只作用在最初绑定的飞船。
    def test_stale_time_and_vessel_change(self):
        # 游戏时间停滞时样本无效。换船后停止采样，并将初始绑定的飞船油门归零。
        self.adapter.read_state()
        stale = self.adapter.read_state()
        self.assertFalse(stale.valid)
        self.assertEqual(stale.invalid_reason, "simulation_time_not_advancing")
        self.space_center.active_vessel = FakeVessel()
        with self.assertRaises(TelemetryError):
            self.adapter.read_state()
        self.adapter.safe_stop()
        self.assertEqual(self.vessel.control.throttle, 0.0)
        self.assertEqual(self.space_center.active_vessel.control.throttle, 0.4)

    def test_launch_stage_gap_under_one_second_is_accepted(self):
        # 以 0.58 秒和 1.01 秒的游戏时间步长检查 1 秒上限。
        self.adapter.read_state()
        self.space_center.ut += 0.58
        state = self.adapter.read_state()
        self.assertTrue(state.valid)
        self.assertAlmostEqual(state.dt_s, 0.58)
        self.space_center.ut += 1.01
        slow = self.adapter.read_state()
        self.assertFalse(slow.valid)
        self.assertIn("1.010s > 1.000s", slow.invalid_reason)

    def test_explicit_launch_stage_is_called_once(self):
        # 模拟一台靠分级启用的发动机，统计分级函数的调用次数。
        self.vessel.situation = "pre_launch"
        self.vessel.direction_vector = (1.0, 0.0, 0.0)
        self.vessel.engine.active = False
        self.vessel.engine.can_restart = False
        calls = []

        # 替代 kRPC 的分级方法。每调用一次，就记录一次并启用假发动机。
        def stage():
            calls.append("stage")
            self.vessel.engine.active = True

        self.vessel.control.activate_next_stage = stage
        adapter = KrpcInterface(self.connection, KrpcConfig(
            leg_offset_m=10.0, engine_tag="landing", stage_on_launch=True,
            launch_mode=True))
        state = adapter.read_state()
        self.assertTrue(state.grounded)
        manager = ActuatorManager(stage_on_launch=True)
        demand = ControlDemand(200000.0, 200000.0, 80.0)
        command, _ = manager.map(state, Phase.LAUNCH_ASCENT, demand)
        self.assertTrue(command.stage_next)
        plan = plan_for_state(state)
        adapter.apply(command, plan)
        self.assertEqual(calls, ["stage"])
        # 再次传入分级前的状态，检查管理器是否记住已经发出的分级命令。
        next_command, _ = manager.map(state, Phase.LAUNCH_ASCENT, demand)
        self.assertFalse(next_command.stage_next)

    # 没有已启用发动机时，允许起飞分级就应选到预定下一级的发动机。
    def test_default_launch_selects_next_stage_engine(self):
        # 允许分级且没有启用的发动机时，接口应选择下一分级的发动机。
        self.vessel.engine.active = False
        self.vessel.engine.can_restart = False
        adapter = KrpcInterface(self.connection, KrpcConfig(
            leg_offset_m=10.0, stage_on_launch=True, launch_mode=True))
        self.assertEqual(adapter.engines, [self.vessel.engine])
        self.assertTrue(adapter.stage_on_launch)

    # 动力上升后要进入滑行，所选发动机若不能关闭，应在接口构建时失败。
    def test_launch_rejects_engine_that_cannot_shut_down(self):
        # 进入滑行阶段需要关机，初始化时应拒绝无法关机的起飞发动机。
        self.vessel.engine.can_shutdown = False
        with self.assertRaisesRegex(TelemetryError, "can shut down"):
            KrpcInterface(self.connection, KrpcConfig(
                leg_offset_m=10.0, stage_on_launch=True, launch_mode=True))


if __name__ == "__main__":
    unittest.main()
