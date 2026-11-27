"""每轮根据遥测和制导预测决定飞行阶段。"""
from __future__ import annotations

from dataclasses import dataclass, field
from math import hypot, inf, isfinite

from .guidance import LandingPrediction
from .model import STANDARD_GRAVITY, UP, angle_deg, dot, unit
from .types import FlightState, NavigationSample, Phase, PhaseDecision, Vector


# 对点高度使用相对落点平面的腿端高度。对点时间从启用当帧的游戏时间开始计。
LANDING_ALIGNMENT_HEIGHT_M = 80.0
LANDING_ALIGNMENT_TIMEOUT_S = 35.0


@dataclass
class LandingStateMachine:
    # 以下是任务参数。目标顶点相对首条遥测的起点计算，None 表示从无动力下降开始。
    target_height_m: float | None = 20_000.0
    landing_radius_m: float = 15.0
    countdown_s: float = 3.0
    fuel_reserve_kg: float = 150.0
    # 以下是跨控制周期保存的状态。曾经离地的标记用来区分起飞前接地和落地接触。
    phase: Phase = field(init=False)
    phase_start_ut_s: float | None = field(init=False, default=None)
    has_lifted_off: bool = field(init=False, default=False)
    # 修正点火方向在滑行末尾选定，此后以落点坐标系中的单位向量保存。
    correction_direction: Vector = field(init=False, default=UP)
    # 对点高度为 None 时按正常着陆曲线下降。截止时间一旦写入，就标记本次飞行已启动过对点。
    alignment_height_m: float | None = field(init=False, default=None)
    alignment_deadline_ut_s: float | None = field(init=False, default=None)

    def __post_init__(self) -> None:
        if self.target_height_m is not None and (not isfinite(self.target_height_m) or self.target_height_m <= 0.0):
            raise ValueError("Target height must be positive and finite")
        if not isfinite(self.landing_radius_m) or self.landing_radius_m <= 0.0:
            raise ValueError("Landing radius must be positive and finite")
        self.phase = Phase.BALLISTIC_DESCENT if self.target_height_m is None else Phase.PRELAUNCH
        self.has_lifted_off = self.target_height_m is None

    # 只在倒计时阶段返回剩余秒数。显示值取游戏时间差，跳过负数。
    def countdown_remaining(self, ut_s: float) -> float | None:
        if self.phase is Phase.COUNTDOWN and self.phase_start_ut_s is not None:
            return max(0.0, self.countdown_s - (ut_s - self.phase_start_ut_s))
        return None

    def update(self, s: FlightState, plan: LandingPrediction, navigation: NavigationSample, *,
               remaining_runtime_s: float = inf) -> PhaseDecision:
        old = phase = self.phase
        reason = "hold"
        first_sample = self.phase_start_ut_s is None
        if first_sample:
            self.phase_start_ut_s = s.ut_s
        phase_elapsed = s.ut_s - self.phase_start_ut_s

        fuel = s.fuel_mass_kg
        # 这里的 miss 来自无推力预测，表示预计着地点到落点原点的水平距离。
        impact = plan.impact_position
        miss = hypot(*impact[:2]) if impact is not None else inf
        # 余量不足时着陆点火优先于任何落点修正。
        # 下降时检查三个触发条件。高度制动余量不足、离目标平面过近或燃料已接近末段预算，任一项成立即准备点火。
        brake_now = navigation.velocity[2] < -0.5 and (
            plan.braking_margin_m <= max(35.0, 0.10 * plan.stop_distance_m)
            or plan.target_leg_height_m <= 60.0
            or fuel <= plan.landing_fuel_kg + self.fuel_reserve_kg
        )
        can_correct = impact is not None and miss > self.landing_radius_m and fuel > plan.fuel_budget_kg
        # 竖直分量至少为 0.95 且转动足够慢才算姿态稳定，供起飞前的检查使用。
        upright = navigation.direction[2] >= 0.95 and s.angular_rate_rps <= 0.12
        if old is Phase.PRELAUNCH and not s.grounded:
            raise ValueError("Launch requires a vessel on the ground")
        if old in (Phase.PRELAUNCH, Phase.COUNTDOWN) and s.max_thrust_n <= s.mass_kg * s.gravity_mps2:
            raise ValueError("Selected engines cannot lift the vessel at current mass")
        if old is Phase.LAUNCH_ASCENT and not s.grounded:
            self.has_lifted_off = True

        # 接地关机优先于所有空中状态转移。首帧留在准备阶段，让执行器先发出回正指令。
        if self.has_lifted_off and s.grounded:
            phase, reason = Phase.TOUCHDOWN_SHUTDOWN, "ground_contact"
        elif old is Phase.PRELAUNCH and upright and not first_sample:
            phase, reason = Phase.COUNTDOWN, "launch_ready"
        # 倒计时期间持续复查地面接触和姿态。回到准备状态会重新开始下一次倒计时。
        elif old is Phase.COUNTDOWN:
            if not s.grounded or not upright:
                phase, reason = Phase.PRELAUNCH, "countdown_recheck"
            elif phase_elapsed >= self.countdown_s:
                phase, reason = Phase.LAUNCH_ASCENT, "countdown_complete"
        # 比较的是现在切断推力后的预计顶点。即使顶点不足，消耗到燃料预算也会结束动力上升。
        elif old is Phase.LAUNCH_ASCENT:
            reached_apex_target = self.target_height_m is not None and plan.apex_m >= self.target_height_m
            if self.has_lifted_off and (reached_apex_target or fuel <= plan.fuel_budget_kg):
                phase = Phase.TERMINAL_COAST
                reason = "predicted_apex_target" if reached_apex_target else "landing_fuel_reserve"
        elif old in (Phase.TERMINAL_COAST, Phase.CORRECTION_ALIGN,
                      Phase.CORRECTION_BURN, Phase.BALLISTIC_DESCENT) and brake_now:
            phase, reason = Phase.LANDING_BURN, "predicted_braking_margin"
        # 接近顶点时决定是否横向修正。朝预测偏差的反方向，并给方向向量保留一个向上分量。
        elif old is Phase.TERMINAL_COAST and navigation.velocity[2] <= 40.0:
            if can_correct and impact is not None:
                horizontal = unit((-impact[0], -impact[1], 0.0))
                self.correction_direction = unit((*horizontal[:2], 0.4))
                phase, reason = Phase.CORRECTION_ALIGN, "predicted_landing_offset"
            else:
                phase, reason = Phase.BALLISTIC_DESCENT, "skip_correction"
        # 给 RCS 最多 12 秒对准。进入修正点火前同时检查指向误差和角速度。
        elif old is Phase.CORRECTION_ALIGN:
            if not can_correct or phase_elapsed >= 12.0:
                phase, reason = Phase.BALLISTIC_DESCENT, "correction_alignment_skipped"
            elif angle_deg(navigation.direction, self.correction_direction) <= 8.0 and s.angular_rate_rps <= 0.12:
                phase, reason = Phase.CORRECTION_BURN, "correction_aligned"
        elif old is Phase.CORRECTION_BURN:
            # 沿已选点火方向投影预计偏差。接近目标或投影反号时，继续朝该方向加速已无益。
            correction_remaining = -dot((*impact[:2], 0.0), self.correction_direction) if impact is not None else 0.0
            if not can_correct or correction_remaining <= self.landing_radius_m * 0.5 or phase_elapsed >= 4.0:
                phase, reason = Phase.BALLISTIC_DESCENT, "correction_complete"
        # 低空对点是着陆点火内部的制导状态。返回的原因码会进入 CSV，阶段仍由接地条件结束。
        elif old is Phase.LANDING_BURN:
            self.alignment_height_m, reason = self._update_landing_alignment(
                s, plan, navigation, remaining_runtime_s,
            )

        # 只有阶段切换才重置阶段计时。运行器也用 changed 决定是否清空 PID 历史。
        if phase is not old:
            self.phase = phase
            self.phase_start_ut_s = s.ut_s
        return PhaseDecision(phase, reason, phase is not old)

    def _update_landing_alignment(self, s: FlightState, plan: LandingPrediction,
                                  navigation: NavigationSample, remaining_runtime_s: float) -> tuple[float | None, str]:
        # 低空对点使用当前水平位置和速度。达到位置要求但速度仍偏大时，继续减小横向速度。
        miss = hypot(*navigation.position[:2])
        horizontal_speed = hypot(*navigation.velocity[:2])
        landing_fuel = plan.landing_fuel_kg + self.fuel_reserve_kg
        # 启动过就先检查结束条件。位置和速度达标、推力或燃料不足、超时均会恢复正常下降。
        if self.alignment_deadline_ut_s is not None:
            if self.alignment_height_m is None:
                return None, "hold"
            if miss <= min(4.0, self.landing_radius_m * 0.5) and horizontal_speed <= 1.5:
                return None, "landing_alignment_complete"
            if s.fuel_mass_kg <= landing_fuel or s.max_thrust_n <= s.mass_kg * s.gravity_mps2:
                return None, "landing_alignment_reserve"
            if s.ut_s >= self.alignment_deadline_ut_s:
                return None, "landing_alignment_timeout"
            return self.alignment_height_m, "hold"

        # 在着陆点火内增加一次对点机会，并为最后下降预留燃料和运行时间。
        duration = min(LANDING_ALIGNMENT_TIMEOUT_S, remaining_runtime_s - 25.0)
        weight = s.mass_kg * s.gravity_mps2
        exhaust_mps = navigation.specific_impulse_s * STANDARD_GRAVITY
        # 用悬停推力近似额外耗油，并留出 15% 余量。最终下降另预留 25 秒。
        alignment_fuel = 1.15 * weight * duration / exhaust_mps
        # 仅在目标半径外、高度适当且至少有 8 秒可用时尝试对点。燃料须同时覆盖对点和着陆储备。
        if (miss > self.landing_radius_m
                and LANDING_ALIGNMENT_HEIGHT_M < plan.target_leg_height_m <= 350.0
                and duration >= 8.0 and s.max_thrust_n >= 1.15 * weight
                and s.fuel_mass_kg > landing_fuel + alignment_fuel):
            self.alignment_deadline_ut_s = s.ut_s + duration
            return LANDING_ALIGNMENT_HEIGHT_M, "landing_alignment_started"
        return None, "hold"
