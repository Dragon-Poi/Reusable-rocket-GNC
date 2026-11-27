"""起飞、定点修正和着陆共用的运行入口。"""
from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from math import hypot, isfinite
from time import monotonic, sleep
from typing import Protocol

from .actuator import ActuatorManager
from .controller import FullThrottleAscentController, VerticalVelocityPID, correction_demand
from .guidance import VerticalGuidance
from .krpc_interface import TelemetryError
from .model import UP, angle_deg
from .recorder import FlightRecorder
from .state_machine import LandingStateMachine
from .types import ActuatorCommand, ActuatorFeedback, FlightState, GuidancePlan, NavigationSample, Phase, Vector


# 运行循环依赖这四个接口方法。KSP 接口读取并下发指令，仿真接口按同一调用顺序推进模型。
class LandingInterface(Protocol):
    def read_state(self) -> FlightState: ...
    def apply(self, command: ActuatorCommand, plan: GuidancePlan) -> None: ...
    def safe_stop(self) -> None: ...
    def close(self) -> None: ...


# 运行结束时汇总触地质量。软着陆和落在目标范围是两项独立判定。
@dataclass(frozen=True)
class LandingResult:
    landed: bool
    soft_landing: bool
    on_target: bool
    reason: str
    # 纵向与横向速度用 m/s，箭体倾角用度，miss_m 是水平落点误差。
    touchdown_speed_estimate_mps: float
    touchdown_horizontal_speed_mps: float
    touchdown_tilt_estimate_deg: float
    miss_m: float
    apex_m: float
    # 资源消耗用首帧与末帧的质量差估算，elapsed_s 取游戏经过时间。
    fuel_used_kg: float
    elapsed_s: float


class LandingRuntime:
    def __init__(self, interface: LandingInterface, guidance: VerticalGuidance,
                 state_machine: LandingStateMachine, controller: VerticalVelocityPID,
                 actuator: ActuatorManager, recorder: FlightRecorder,
                 period_s: float = 0.05, realtime: bool = True, max_runtime_s: float = 300.0,
                 max_touchdown_speed_mps: float = 2.5, max_touchdown_tilt_deg: float = 10.0,
                 max_touchdown_horizontal_speed_mps: float = 2.0, *,
                 draw_vectors: Callable[[NavigationSample, Vector | None, Vector | None], None] | None = None):
        self.interface = interface
        self.guidance = guidance
        self.state_machine = state_machine
        self.controller = controller
        self.ascent_controller = FullThrottleAscentController()
        self.actuator = actuator
        self.recorder = recorder
        self.draw_vectors = draw_vectors
        # 周期用于在实时模式下限制循环的墙钟频率。最长运行时间则按游戏时间判断。
        self.period_s = period_s
        self.realtime = realtime
        self.max_runtime_s = max_runtime_s
        self.max_touchdown_speed_mps = max_touchdown_speed_mps
        self.max_touchdown_tilt_deg = max_touchdown_tilt_deg
        self.max_touchdown_horizontal_speed_mps = max_touchdown_horizontal_speed_mps

    def run(self) -> LandingResult:
        state: FlightState | None = None
        initial: FlightState | None = None
        # 保留上一帧供触地估算，并把上一轮执行反馈留给本轮控制器。
        previous: FlightState | None = None
        feedback: ActuatorFeedback | None = None
        apex_m = 0.0
        try:
            while True:
                tick_start = monotonic()
                state = self.interface.read_state()
                if not state.valid:
                    raise TelemetryError(f"Invalid flight data: {state.invalid_reason}")
                navigation = state.navigation
                if navigation is None:
                    raise TelemetryError("Target-relative telemetry is missing")
                # 同时校验飞行状态和定点导航数值。无效样本中止循环，防止参与预测和推力运算。
                values = (
                    state.ut_s, state.dt_s, state.height_m, state.angular_rate_rps,
                    state.mass_kg, state.dry_mass_kg, state.max_thrust_n, state.actual_thrust_n, state.gravity_mps2,
                    *navigation.position, *navigation.velocity, *navigation.direction,
                    *navigation.drag_force_n, navigation.dynamic_pressure_pa, navigation.specific_impulse_s,
                    state.fuel_mass_kg,
                )
                if (not all(map(isfinite, values)) or state.dt_s <= 0.0 or state.mass_kg <= 0.0
                        or navigation.specific_impulse_s <= 0.0 or state.fuel_mass_kg < 0.0):
                    raise TelemetryError("Invalid target-relative flight or propulsion telemetry")
                if initial is None:
                    initial = state
                elapsed = state.ut_s - initial.ut_s
                if elapsed > self.max_runtime_s:
                    raise TelemetryError("Landing runtime limit reached")

                # 预测在本轮只计算一次，由状态机决定阶段后再生成控制目标。
                prediction = self.guidance.predict(state, navigation, self.state_machine.phase)
                apex_m = max(apex_m, prediction.current_height_above_launch_m)
                decision = self.state_machine.update(
                    state, prediction, navigation, remaining_runtime_s=self.max_runtime_s - elapsed,
                )
                # 阶段一变就清除 PID 和上一阶段执行反馈。低空对点与继续下降同属着陆点火阶段。
                if decision.changed:
                    self.controller.reset()
                    feedback = None
                plan = self.guidance.plan(
                    state, decision.phase, prediction, self.state_machine.target_height_m,
                    alignment_height_m=self.state_machine.alignment_height_m,
                )
                # 只有动力阶段产生推力需求。其余阶段依靠执行器的默认零油门和阶段姿态。
                demand = None
                if decision.phase is Phase.LAUNCH_ASCENT:
                    demand = self.ascent_controller.calculate(state, plan)
                elif decision.phase is Phase.CORRECTION_BURN:
                    demand = correction_demand(state, prediction, self.state_machine.correction_direction)
                elif decision.phase is Phase.LANDING_BURN:
                    demand = self.controller.calculate_landing(
                        state, plan, navigation, prediction.target_leg_height_m, feedback,
                    )

                # 先把需求变成可执行命令，再下发并记下同一帧的遥测、计划、请求和执行结果。
                command, feedback = self.actuator.map(
                    state, decision.phase, demand, navigation=navigation,
                    target_height_m=prediction.target_leg_height_m,
                    correction_direction=self.state_machine.correction_direction,
                )
                self.interface.apply(command, plan)
                self.recorder.write(
                    state, decision, plan, demand, feedback, navigation=navigation,
                    prediction=prediction, command=command,
                    countdown_remaining_s=self.state_machine.countdown_remaining(state.ut_s),
                )
                # 模拟器可直接提供插值的触地速度。KSP 接地后的速度可能已经改变，因此通常取接地前一帧估计。
                if decision.phase is Phase.TOUCHDOWN_SHUTDOWN:
                    contact = previous.navigation if previous is not None else navigation
                    assert contact is not None
                    speed = (state.touchdown_speed_mps if state.touchdown_speed_mps is not None
                             else abs(contact.velocity[2]))
                    horizontal = hypot(*contact.velocity[:2])
                    tilt = angle_deg(contact.direction, UP)
                    # 落点误差用接地帧计算。软着陆同时要求竖直速度、横向速度和倾角小于等于各自上限。
                    miss = hypot(*navigation.position[:2])
                    return LandingResult(
                        landed=True, soft_landing=(speed <= self.max_touchdown_speed_mps
                                                   and horizontal <= self.max_touchdown_horizontal_speed_mps
                                                   and tilt <= self.max_touchdown_tilt_deg),
                        on_target=miss <= self.state_machine.landing_radius_m,
                        reason=decision.reason, touchdown_speed_estimate_mps=speed,
                        touchdown_horizontal_speed_mps=horizontal, touchdown_tilt_estimate_deg=tilt,
                        miss_m=miss, apex_m=apex_m, fuel_used_kg=max(0.0, initial.mass_kg - state.mass_kg),
                        elapsed_s=elapsed,
                    )
                # 画线复用本帧遥测和预测，放在指令下发与日志记录之后。
                if self.draw_vectors is not None:
                    self.draw_vectors(navigation, prediction.impact_position, command.target_direction)
                previous = state
                # 只等待本周期用剩的墙钟时间。控制与倒计时仍使用遥测的游戏时间。
                if self.realtime:
                    sleep(max(0.0, self.period_s - (monotonic() - tick_start)))
        # 遥测、执行或运行失败时先尝试停止推力，再写错误行并把原异常交给入口处理。
        except BaseException as exc:
            self.interface.safe_stop()
            try:
                self.recorder.write_error(str(exc), state)
            except OSError:
                pass
            raise
        # 即使关闭日志出错，也要调用接口关闭。KSP 关闭时会尝试恢复原 RCS 状态。
        finally:
            try:
                self.recorder.close()
            finally:
                self.interface.close()
