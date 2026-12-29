"""根据当前状态预测触地，并为所选飞行阶段生成速度目标。"""
from __future__ import annotations

from dataclasses import dataclass, field
from math import exp, sqrt

from .model import STANDARD_GRAVITY, UP, VehicleModel, add, angle_deg, forecast_ballistic, forecast_braking, length
from .types import FlightState, GuidancePlan, NavigationSample, Phase, Vector


# 对点结束后逐步恢复下降。速度向上为正，以下三项均为正的幅值。
DESCENT_ACCEL_MPS2 = 2.5
TRANSITION_JERK_MPS3 = 16.0
BRAKE_BLEND_MPS = 5.0


@dataclass(frozen=True)
class LandingPrediction:
    # 顶点和当前高度都以首条遥测时的天体径向距离为基准。腿端高度则以落点平面为基准。
    apex_m: float
    current_height_above_launch_m: float
    target_leg_height_m: float
    # 预计触地时间和位置来自无推力外推。预测时窗内未触地时用无穷时间和 None。
    impact_after_s: float
    impact_position: Vector | None
    # 制动距离和燃料对应当前工况。fuel_budget_kg 是为整段末端下降预留的燃料估算。
    stop_distance_m: float
    landing_fuel_kg: float
    fuel_budget_kg: float
    drag_area_m2: float

    @property
    # 腿端到目标平面的净高度减去所需制动距离。负值表示按模型估算，当前高度已不够。
    def braking_margin_m(self) -> float:
        return self.target_leg_height_m - self.stop_distance_m


@dataclass
class VerticalGuidance:
    model: VehicleModel
    # 点火响应延迟用秒计，触地速度配置用正的速度大小。
    ignition_delay_s: float = 0.4
    fuel_reserve_kg: float = 150.0
    touchdown_speed_mps: float = 0.8
    # 等效阻力面积由遥测逐帧更新。参考初始径向距离在首帧建立后固定。
    drag_area_m2: float = 0.0
    launch_radius_m: float | None = None
    # 仅在对点和恢复下降期间保存独立的速度、加速度参考，单位为 m/s、m/s²。
    _descent_ramp: tuple[float, float] | None = field(default=None, init=False, repr=False)

    def _resume_descent(self, s: FlightState, brake_speed: float, brake_accel: float) -> tuple[float, float]:
        if self._descent_ramp is None:
            return brake_speed, brake_accel

        # 从最后一帧对点前馈平滑过渡到受控下落，按实际游戏步长积分得到匹配的目标竖速。
        speed, accel = self._descent_ramp
        down = min(DESCENT_ACCEL_MPS2, 0.3 * s.gravity_mps2)
        next_accel = max(-down, accel - TRANSITION_JERK_MPS3 * s.dt_s)
        # 这一步可能中途到达加速度下限，剩余时间按恒加速度积分。
        slew_time = max(0.0, (accel - next_accel) / TRANSITION_JERK_MPS3)
        speed += next_accel * s.dt_s + 0.5 * (accel - next_accel) * slew_time
        self._descent_ramp = speed, next_accel

        # 取两条速度曲线中较慢的下降速度。交界处用二次曲线平滑取大值，
        # 对混合后的速度求导得到前馈。混合结果不回写，避免每帧累积偏差。
        delta = brake_speed - speed
        width = min(BRAKE_BLEND_MPS, -brake_speed)
        if delta >= width:
            self._descent_ramp = None
            return brake_speed, brake_accel
        if delta <= -width:
            return speed, next_accel
        weight = (delta + width) / (2.0 * width)
        feedforward = next_accel + weight * (brake_accel - next_accel)
        if -brake_speed < BRAKE_BLEND_MPS:
            # 低速时混合区随制动速度一起收窄，宽度变化率为 -brake_accel。
            feedforward -= weight * (1.0 - weight) * brake_accel
        return speed + width * weight**2, feedforward

    def predict(self, s: FlightState, navigation: NavigationSample, phase: Phase) -> LandingPrediction:
        model = self.model
        radius = length(add(model.origin, navigation.position))
        if self.launch_radius_m is None:
            self.launch_radius_m = radius
        # 目标坐标的 up 分量是参考位置高度。减去着陆腿偏移的竖直投影，得到相对目标平面的腿端高度。
        height = navigation.position[2] - model.leg_offset_m * max(0.0, navigation.direction[2])
        # 动压太小时，阻力除以动压容易放大噪声。达到门限后才从实测阻力估计面积并做平滑。
        if navigation.dynamic_pressure_pa >= 100.0:
            measured_area = length(navigation.drag_force_n) / navigation.dynamic_pressure_pa
            self.drag_area_m2 += 0.12 * (min(1000.0, measured_area) - self.drag_area_m2)

        # 预估外推轨迹与剩余可用于制动的距离，状态机据此切换阶段。
        forecast = forecast_ballistic(model, s, navigation, self.drag_area_m2)
        # 着陆点火前额外计入回正时间，按每秒转过 20° 估计。进入点火后只计固定延迟。
        turn_delay = 0.0 if phase is Phase.LANDING_BURN else angle_deg(navigation.direction, UP) / 20.0
        braking = forecast_braking(model, s, navigation, self.ignition_delay_s + turn_delay, self.touchdown_speed_mps)
        target_radius = model.origin[2] + model.leg_offset_m
        freefall_radius = max(target_radius, forecast.apex_radius_m)
        # 用重力势能差估算从预计顶点自由落到目标高度的速度大小，作为燃料预算的输入。
        freefall_speed = sqrt(max(0.0, 2.0 * model.mu * (1.0 / target_radius - 1.0 / freefall_radius)))
        # 上升和修正点火为末段保留按无阻力下降估算的燃料。
        # 火箭方程把预留速度增量换算为消耗质量。比冲乘标准重力得到等效喷气速度。
        fuel_budget = self.fuel_reserve_kg + s.mass_kg * (
            1.0 - exp(-(1.25 * freefall_speed + 20.0) / (navigation.specific_impulse_s * STANDARD_GRAVITY))
        )
        return LandingPrediction(
            forecast.apex_radius_m - self.launch_radius_m, radius - self.launch_radius_m,
            height, forecast.impact_after_s, forecast.impact_position,
            braking.distance_m, braking.fuel_kg, fuel_budget, self.drag_area_m2,
        )

    def plan(self, s: FlightState, phase: Phase, prediction: LandingPrediction,
             target_height_m: float | None, *, alignment_height_m: float | None = None) -> GuidancePlan:
        # 起飞和短时修正点火由对应控制器处理。只有着陆点火在这里生成竖直速度曲线。
        target_speed = 0.0
        feedforward = 0.0
        vertical_target = (target_height_m or 0.0) if phase is Phase.LAUNCH_ASCENT else 0.0
        status = phase.value
        if phase is Phase.LANDING_BURN:
            vertical_target = alignment_height_m or 0.0
            height_error = prediction.target_leg_height_m - vertical_target
            remaining = max(0.0, height_error)
            terminal_speed = self.touchdown_speed_mps if alignment_height_m is None else 0.0
            # 最大推力除以质量再减重力得到可用净加速度。曲线只使用其中一部分给闭环修正留余量。
            available = min(24.0, max(0.0, 0.72 * (s.max_thrust_n / s.mass_kg - s.gravity_mps2)))
            # 临地放缓目标速度曲线，给姿态和发动机响应留出时间。
            terminal_cap = 1.0 + 0.10 * remaining
            acceleration = min(available, terminal_cap)
            # 按速度平方关系从剩余距离反推下降速度。正常下降带着目标触地速度到达，对点则要求目标竖直速度趋近于零。
            profile_speed = sqrt(terminal_speed**2 + 2.0 * acceleration * remaining)
            target_speed = -profile_speed
            slope = acceleration + (0.10 * remaining if terminal_cap < available else 0.0)
            if alignment_height_m is not None:
                status = "align_above_target"
                # 接近对点高度时按高度差减速，允许小幅回升纠正下冲。
                settling_speed = min(3.0, -0.7 * height_error)
                target_speed = max(target_speed, settling_speed)
                if target_speed > -profile_speed:
                    slope = 0.7 * max(0.0, -s.vertical_speed_mps)
            # 下降时根据实际速度与目标速度的比值缩放前馈，上限为完整的曲线前馈。
            if target_speed < 0.0:
                feedforward = slope * min(1.0, max(0.0, s.vertical_speed_mps / target_speed))
            if alignment_height_m is not None:
                self._descent_ramp = target_speed, feedforward
            elif prediction.braking_margin_m <= 0.0 and s.vertical_speed_mps <= target_speed:
                # 已超出制动曲线且高度余量用尽，立即采用完整的制动前馈。
                self._descent_ramp = None
            else:
                target_speed, feedforward = self._resume_descent(s, target_speed, feedforward)
        else:
            self._descent_ramp = None
        return GuidancePlan(
            # 起飞时记录目标顶点，对点时记录目标腿端高度，普通着陆以目标平面零高为准。
            target_height_m=vertical_target,
            target_vertical_speed_mps=target_speed,  # 向上为正，向下为负（米/秒）。
            feedforward_accel_mps2=feedforward,  # 向上为正，恢复下降时允许负前馈。
            planned_at_ut_s=s.ut_s,  # 计划生成时的游戏时间。
            valid_until_ut_s=s.ut_s + 0.6,  # 过期计划由执行接口拒绝。
            # 高度余量和剩余燃料同时满足估算条件时标记可行。阶段切换仍由状态机决定。
            feasible=prediction.braking_margin_m >= 0.0 and s.fuel_mass_kg >= prediction.landing_fuel_kg,
            status=status,  # 当前制导状态码，供回放与 CSV 使用。
            stop_distance_m=prediction.stop_distance_m,  # 含对准和点火延迟的距离。
            braking_margin_m=prediction.braking_margin_m,  # 相对目标表面的高度余量。
            predicted_impact_s=prediction.impact_after_s,  # 无推力外推至目标表面的时间。
            predicted_apex_m=prediction.apex_m,  # 预计顶点相对起飞点的高度。
        )
