"""与 kRPC 接口共用 LandingRuntime 的三维离线仿真器。"""
from __future__ import annotations

from math import acos, exp, radians, sin

from ..model import (
    STANDARD_GRAVITY, UP, ZERO, VehicleModel,
    add, cross, dot, length, scale, subtract, unit,
)
from ..types import ActuatorCommand, FlightState, GuidancePlan, NavigationSample, Vector


# 仿真和实飞提供相同的遥测与指令接口。仿真使用平面地表、简化大气和固定游戏步长。
class SimulatedInterface:
    # 模拟器从已有可用发动机开始，因此不经由 KSP 的飞行分级。
    stage_on_launch = False

    def __init__(self, target_east_m: float = 250.0, target_north_m: float = 100.0,
                 max_thrust_n: float = 430_000.0, fuel_kg: float = 8000.0,
                 dry_mass_kg: float = 7000.0, height_m: float = 0.0, vertical_speed_mps: float = 0.0):
        # 使用接近 Kerbin 的天体参数。密度按指数下降的近似计算并存入表中供插值。
        self.model = VehicleModel(
            body_radius_m=600_000.0, mu=3.5316e12, rotation_rate_rps=2.916e-4, latitude_deg=0.0,
            target_altitude_m=0.0, leg_offset_m=0.0,
            density_by_altitude=tuple(1.225 * exp(-height / 5000.0) for height in range(0, 70_001, 2000)),
        )
        # 目标是局部坐标原点。若落点在起飞点以东，飞船初始东向坐标就是负值。
        self.position: Vector = (-target_east_m, -target_north_m, height_m)
        self.velocity = (0.0, 0.0, vertical_speed_mps)
        self.direction = UP
        self.angular_rate_rps = 0.0
        self.drag_area_m2 = 3.0
        self.specific_impulse_s = 300.0
        self.mass_kg = dry_mass_kg + fuel_kg
        self.dry_mass_kg = dry_mass_kg
        self.max_thrust_n = max_thrust_n
        self.actual_thrust_n = 0.0
        # 每下发一帧指令推进固定的 0.05 游戏秒。read_state 读取该时刻的结果。
        self.ut_s = 0.0
        self.dt_s = 0.05
        self.grounded = height_m <= 0.0
        self.has_lifted_off = height_m > 0.0
        self.touchdown_speed_mps: float | None = None
        self.engines_active = True

    def read_state(self) -> FlightState:
        env = self.model
        position = add(env.origin, self.position)
        density = env.density(length(position) - env.body_radius_m)
        # 地固系中假设大气静止，因而局部速度就是模型使用的相对空气速度。动压取密度乘速度平方的一半。
        q = 0.5 * density * dot(self.velocity, self.velocity)
        drag = env.drag_force(position, self.velocity, self.drag_area_m2)
        # 赤道目标的局部坐标换成回放需要的天体固连坐标。
        east, north, up = self.position
        return FlightState(
            ut_s=self.ut_s, dt_s=self.dt_s, height_m=up, vertical_speed_mps=self.velocity[2],
            up_cosine=self.direction[2], angular_rate_rps=self.angular_rate_rps,
            mass_kg=self.mass_kg, dry_mass_kg=self.dry_mass_kg, max_thrust_n=self.max_thrust_n,
            actual_thrust_n=self.actual_thrust_n, engines_active=self.engines_active,
            gravity_mps2=env.gravity(length(position)), grounded=self.grounded,
            touchdown_speed_mps=self.touchdown_speed_mps,
            main_propellant_mass_kg=max(0.0, self.mass_kg - self.dry_mass_kg),
            body_position_x_m=env.origin[2] + up, body_position_y_m=north, body_position_z_m=east,
            navigation=NavigationSample(self.position, self.velocity, self.direction, drag, q, self.specific_impulse_s),
        )

    def apply(self, command: ActuatorCommand, plan: GuidancePlan) -> None:
        # 和实飞一样检查制导计划时效。随后应用发动机指令、姿态和油门。
        if self.ut_s > plan.valid_until_ut_s:
            raise ValueError("Expired simulation plan")
        if command.shutdown_engines:
            self.engines_active = False
        elif command.activate_engines:
            self.engines_active = True

        target = command.target_direction or UP
        angle = acos(max(-1.0, min(1.0, dot(self.direction, target))))
        # 启用 RCS 时允许更快地转向目标。单步转角由当前角误差、角速度上限和步长共同限制。
        step = min(angle, radians(32.0 if command.rcs else 6.0) * self.dt_s)
        self.angular_rate_rps = step / self.dt_s
        if angle <= 1e-5 or step >= angle:
            self.direction = target
        else:
            # 按球面上两方向之间的短弧插值，再归一化为新的箭体指向。
            self.direction = unit(add(scale(self.direction, sin(angle - step)), scale(target, sin(step))))

        exhaust_mps = self.specific_impulse_s * STANDARD_GRAVITY
        throttle = command.throttle if self.engines_active else 0.0
        # 油门决定请求推力，剩余燃料限制本时间步实际能输出的推力。
        self.actual_thrust_n = min(throttle * self.max_thrust_n,
                                   (self.mass_kg - self.dry_mass_kg) * exhaust_mps / self.dt_s)
        env = self.model
        position = add(env.origin, self.position)
        aero_n = env.drag_force(position, self.velocity, self.drag_area_m2)
        thrust_n = scale(self.direction, self.actual_thrust_n)
        acceleration = add(env.gravity_vector(position), scale(add(aero_n, thrust_n), 1.0 / self.mass_kg))
        # 仿真在地固系推进，用自转项和预测器的星心非旋转系相互校验。
        # 纳入旋转坐标系中的科里奥利加速度和离心加速度。推力、阻力与重力已在上面相加。
        acceleration = subtract(acceleration, scale(cross(env.spin, self.velocity), 2.0))
        acceleration = subtract(acceleration, cross(env.spin, cross(env.spin, position)))
        velocity = add(self.velocity, scale(acceleration, self.dt_s))
        # 按本步起点和终点速度的均值更新位置。
        next_position = add(self.position, scale(add(self.velocity, velocity), 0.5 * self.dt_s))
        self.grounded = next_position[2] <= 0.0
        if self.grounded:
            # 已离地的飞船跨过零高平面时，插值求触地位置和垂直速度，供运行器评估软着陆。
            if self.has_lifted_off:
                drop = self.position[2] - next_position[2]
                fraction = self.position[2] / drop if drop > 0.0 else 0.0
                self.touchdown_speed_mps = abs(self.velocity[2] + fraction * (velocity[2] - self.velocity[2]))
                next_position = add(self.position, scale(subtract(next_position, self.position), fraction))
            else:
                next_position = self.position
            next_position = (*next_position[:2], 0.0)
            velocity = ZERO
        else:
            self.has_lifted_off = True
        self.position = next_position
        self.velocity = velocity
        # 由实测推力和喷气速度推算质量流率，质量下限为干质量。
        self.mass_kg = max(self.dry_mass_kg, self.mass_kg - self.actual_thrust_n * self.dt_s / exhaust_mps)
        self.ut_s += self.dt_s

    def safe_stop(self) -> None:
        self.actual_thrust_n = 0.0

    # 仿真接口无需释放游戏连接，保留该方法供运行器统一清理。
    def close(self) -> None:
        pass
