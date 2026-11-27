# 本模块把速度、位置误差换算成各方向的推力需求。执行器负责将这些需求限幅并转成油门和姿态。
from __future__ import annotations

from dataclasses import dataclass, replace

from .guidance import LandingPrediction
from .model import ZERO, add, dot, limit, scale, subtract
from .types import ActuatorFeedback, ControlDemand, FlightState, GuidancePlan, NavigationSample, Vector


class FullThrottleAscentController:
    """Request all available upward thrust until the ascent phase cuts off."""

    def calculate(self, s: FlightState, plan: GuidancePlan) -> ControlDemand:
        # 起飞请求可用总推力的向上分量。速度误差随需求记录，供飞行日志分析。
        thrust_up = s.max_thrust_n * max(0.0, s.up_cosine)
        return ControlDemand(
            vertical_thrust_n=thrust_up,
            raw_vertical_thrust_n=thrust_up,
            velocity_error_mps=plan.target_vertical_speed_mps - s.vertical_speed_mps,
        )


@dataclass
class VerticalVelocityPID:
    # 三个增益分别把当前误差、累计误差、误差变化率换算为加速度修正。
    kp: float = 2.0
    ki: float = 0.12
    kd: float = 0.0
    integral_limit: float = 20.0  # 限制累计误差的绝对值。
    # 竖直积分累计速度误差乘游戏步长，上一帧速度误差供微分项使用。横向积分分别累计东、北分量。
    integral: float = 0.0
    previous_error: float | None = None
    horizontal_integral: Vector = ZERO

    def reset(self) -> None:
        # 运行器在阶段切换时调用，清除上一阶段留下的误差历史。
        self.integral = 0.0
        self.previous_error = None
        self.horizontal_integral = ZERO

    def calculate(self, s: FlightState, plan: GuidancePlan, feedback: ActuatorFeedback | None) -> ControlDemand:
        # 向上为正。实际下降得比目标快时，误差为正，需要增加向上推力。
        error = plan.target_vertical_speed_mps - s.vertical_speed_mps
        # PID 用游戏内的时间步长，仿真是否实时运行不影响积分与微分的时间尺度。
        dt = s.dt_s
        if dt <= 0:
            raise ValueError("PID requires positive simulation dt")
        # 若反馈表明执行受限，且当前误差会扩大请求与限幅后推力的差距，则暂停积分。
        blocked = feedback is not None and (feedback.saturated or feedback.underperforming) and (
            (feedback.requested_vertical_thrust_n > feedback.commanded_vertical_thrust_n and error > 0)
            or (feedback.requested_vertical_thrust_n < feedback.commanded_vertical_thrust_n and error < 0)
        )
        if not blocked:
            self.integral = max(-self.integral_limit, min(self.integral_limit, self.integral + error * dt))
        # 首次计算或重置后没有上一条误差，微分项从零开始。
        derivative = 0.0 if self.previous_error is None else (error - self.previous_error) / dt
        self.previous_error = error
        # 重力补偿、制导前馈和 PID 修正叠加后，乘上质量得到推力（牛顿）。
        acceleration = (s.gravity_mps2 + plan.feedforward_accel_mps2 + self.kp * error
                        + self.ki * self.integral + self.kd * derivative)
        raw = s.mass_kg * acceleration
        # 向上推力需求以零为下限，同时保留限幅前的计算值供诊断。
        return ControlDemand(vertical_thrust_n=max(0.0, raw), raw_vertical_thrust_n=raw,
                             velocity_error_mps=error)

    def calculate_landing(self, s: FlightState, plan: GuidancePlan, navigation: NavigationSample,
                          height_m: float, feedback: ActuatorFeedback | None) -> ControlDemand:
        demand = self.calculate(s, plan, feedback)
        # P 位置外环给限速后的横向目标，PI 速度内环给出推力需求。
        # 根据腿端相对落点的高度调节横向速度上限。临地限速随高度下降，最低为 1 m/s。
        speed_cap = min(22.0, max(1.0, 0.15 * height_m))
        # 落点在局部坐标原点，位置取反后指向落点。只保留水平分量，再按向量长度限速。
        desired = limit(scale((*navigation.position[:2], 0.0), -0.25), speed_cap)
        error = subtract(desired, (*navigation.velocity[:2], 0.0))
        # 如果上一帧横向推力已经受限，暂停横向积分，避免持续积累无法执行的需求。
        if feedback is None or not feedback.horizontal_limited:
            self.horizontal_integral = limit(add(self.horizontal_integral, scale(error, s.dt_s)), 15.0)
        acceleration = add(scale(error, 0.9), scale(self.horizontal_integral, 0.045))
        east, north, _ = scale(acceleration, s.mass_kg)
        # 保留竖直 PID 的结果，将水平加速度乘当前质量得到东、北向推力。
        return replace(demand, east_thrust_n=east, north_thrust_n=north)


def correction_demand(s: FlightState, prediction: LandingPrediction, direction: Vector) -> ControlDemand:
    """沿状态机选定的方向，按预计落点偏差请求短时推力。"""
    impact = prediction.impact_position
    # 只修正沿既定方向能追回的偏差。偏差已经到该方向另一侧时，投影结果取零。
    offset = max(0.0, -dot((*impact[:2], 0.0), direction)) if impact is not None else 0.0
    # 根据剩余飞行时间估计修正强度。8 秒下限防止临近触地时短时点火需求突然增大。
    magnitude = s.mass_kg * offset / (max(8.0, prediction.impact_after_s) * 1.2)
    east, north, up = scale(direction, magnitude)
    return ControlDemand(up, up, 0.0, east_thrust_n=east, north_thrust_n=north)
