"""将请求推力和当前阶段转换成 kRPC 或仿真器可执行的指令。"""
from __future__ import annotations

from dataclasses import dataclass
from math import cos, radians, sqrt, tan

from .model import UP, angle_deg, length, limit, unit
from .types import ActuatorCommand, ActuatorFeedback, ControlDemand, FlightState, NavigationSample, Phase, Vector


@dataclass
class ActuatorManager:
    # 比较当前朝向与竖直向上的夹角余弦。着陆偏过 35° 时禁用油门，起飞要求更严格。
    min_up_cosine_for_thrust: float = cos(radians(35.0))
    min_launch_up_cosine_for_thrust: float = 0.95
    # 放腿阈值是相对目标平面的腿端高度。收腿阈值则按起飞当地离地高度比较。
    leg_deploy_height_m: float = 15.0
    stage_on_launch: bool = False
    # 保存本次运行是否已经发过起飞分级请求，防止同一阶段重复分级。
    stage_issued: bool = False
    leg_retract_height_m: float = 10.0
    max_landing_tilt_deg: float = 15.0
    # 动压不超过 2 kPa 时使用按高度计算的原倾角上限。超过后按动压反比缩小。
    full_tilt_dynamic_pressure_pa: float = 2000.0

    def map(self, s: FlightState, phase: Phase, demand: ControlDemand | None, *,
            navigation: NavigationSample | None = None, target_height_m: float | None = None,
            correction_direction: Vector = UP) -> tuple[ActuatorCommand, ActuatorFeedback]:
        # 默认发出零油门和竖直朝向。缺少目标平面高度的调用使用当地腿端离地高度。
        height = s.height_m if target_height_m is None else target_height_m
        throttle = 0.0
        direction = UP
        legs = None
        horizontal_limited = False
        attitude_limited = False
        requested_up = demand.vertical_thrust_n if demand is not None else 0.0

        if phase is Phase.LAUNCH_ASCENT:
            attitude_limited = s.up_cosine < self.min_launch_up_cosine_for_thrust
            throttle = 1.0 if demand is not None and s.max_thrust_n > 0.0 and not attitude_limited else 0.0
            # 只在起飞超过收腿阈值后发 False。其余未指定时 legs 保持 None，交给接口保持现状。
            if s.height_m > self.leg_retract_height_m:
                legs = False
        elif phase in (Phase.CORRECTION_ALIGN, Phase.CORRECTION_BURN):
            direction = correction_direction
            if navigation is not None:
                attitude_limited = angle_deg(navigation.direction, direction) > 10.0
            # 预转阶段只发方向。修正点火等实际方向进入误差范围后才给油门，上限为 55%。
            if phase is Phase.CORRECTION_BURN and demand is not None and not attitude_limited:
                thrust = (demand.east_thrust_n, demand.north_thrust_n, requested_up)
                throttle = min(0.55, length(thrust) / max(1.0, s.max_thrust_n))
        elif phase is Phase.LANDING_BURN:
            # 总推力不足时优先分给竖直制动，并随接地高度逐渐限制倾角。
            attitude_limited = s.up_cosine < self.min_up_cosine_for_thrust
            if demand is not None:
                vertical_thrust = min(requested_up, s.max_thrust_n)
                tilt = min(self.max_landing_tilt_deg, 5.0 + max(0.0, height) * 0.15)
                # 高动压下压低倾角，减小横向气动力抵消推力的影响。
                if navigation is not None:
                    pressure = max(self.full_tilt_dynamic_pressure_pa, navigation.dynamic_pressure_pa)
                    tilt *= self.full_tilt_dynamic_pressure_pa / pressure
                # 横向推力同时受倾角和发动机总推力约束。勾股关系给出分配完竖直推力后的水平余量。
                horizontal_cap = min(vertical_thrust * tan(radians(tilt)),
                                     sqrt(max(0.0, s.max_thrust_n**2 - vertical_thrust**2)))
                horizontal_request = (demand.east_thrust_n, demand.north_thrust_n, 0.0)
                horizontal_limited = attitude_limited or length(horizontal_request) > horizontal_cap
                horizontal = limit(horizontal_request, horizontal_cap)
                thrust = (*horizontal[:2], vertical_thrust)
                # 合成推力的单位向量用作自动驾驶朝向。其模长与最大总推力的比值就是估算油门。
                direction = unit(thrust)
                if not attitude_limited:
                    throttle = length(thrust) / max(1.0, s.max_thrust_n)
            if height <= self.leg_deploy_height_m:
                legs = True

        # 仅在地面起飞、有油门需求且发动机尚未全启用时，点火分级才有机会发出一次。
        stage = (self.stage_on_launch and not self.stage_issued and phase is Phase.LAUNCH_ASCENT
                 and s.grounded and not s.engines_active and throttle > 0.0)
        self.stage_issued |= stage
        # 姿态修正与下降期间允许 RCS。触地关机时省略目标方向，让接口释放自动驾驶。
        rcs = phase in (Phase.CORRECTION_ALIGN, Phase.CORRECTION_BURN,
                        Phase.BALLISTIC_DESCENT, Phase.LANDING_BURN)
        touchdown = phase is Phase.TOUCHDOWN_SHUTDOWN
        command = ActuatorCommand(
            throttle=throttle, target_up=navigation is None and not touchdown, legs=legs,
            activate_engines=throttle > 0.0, shutdown_engines=touchdown,
            stage_next=stage, target_direction=direction if navigation is not None and not touchdown else None,
            rcs=rcs if navigation is not None else None,
        )
        # 反馈按当前实测姿态投影到竖直方向。实测推力来自指令下发前的遥测，供下一控制周期使用。
        up_cosine = max(0.0, s.up_cosine)
        available_up = 0.0 if attitude_limited else s.max_thrust_n * up_cosine
        commanded_up = throttle * available_up
        feedback = ActuatorFeedback(
            requested_vertical_thrust_n=requested_up, achievable_vertical_thrust_n=available_up,
            commanded_vertical_thrust_n=commanded_up, actual_vertical_thrust_n=s.actual_thrust_n * up_cosine,
            throttle=throttle, saturated=requested_up > commanded_up + 1.0,
            attitude_limited=attitude_limited, horizontal_limited=horizontal_limited,
        )
        return command, feedback
