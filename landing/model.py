"""KSP 定点飞行的点质量预测。内部向量统一按东、北、上排列。"""
from __future__ import annotations

from dataclasses import dataclass
from functools import cached_property
from math import acos, cos, degrees, inf, radians, sin, sqrt

from .types import FlightState, NavigationSample, Vector
ZERO: Vector = (0.0, 0.0, 0.0)
UP: Vector = (0.0, 0.0, 1.0)
# 标准重力用于比冲换算。飞行位置的实际重力单独由天体参数计算。
STANDARD_GRAVITY = 9.80665

# 定义计算
def add(a: Vector, b: Vector) -> Vector:
    return a[0] + b[0], a[1] + b[1], a[2] + b[2]


def subtract(a: Vector, b: Vector) -> Vector:
    return a[0] - b[0], a[1] - b[1], a[2] - b[2]


def scale(a: Vector, factor: float) -> Vector:
    return a[0] * factor, a[1] * factor, a[2] * factor


def dot(a: Vector, b: Vector) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a: Vector, b: Vector) -> Vector:
    return a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]


def length(a: Vector) -> float:
    return sqrt(dot(a, a))


# 把向量转成单位朝向。零向量无法归一化时返回竖直向上，供执行器使用。
def unit(a: Vector) -> Vector:
    size = length(a)
    return scale(a, 1.0 / size) if size > 0.0 else UP


# 按长度限制整个向量，保留方向，常用于横向速度和推力。
def limit(a: Vector, maximum: float) -> Vector:
    size = length(a)
    return scale(a, maximum / size) if size > maximum else a


# 用两个单位向量的点积计算夹角。先夹到余弦取值范围内，吸收浮点误差。
def angle_deg(actual: Vector, target: Vector) -> float:
    return degrees(acos(max(-1.0, min(1.0, dot(actual, target)))))


# 存放天体参数、落点海拔和着陆腿偏移。密度表以固定的海拔步长采样，密度单位为 kg/m³。
@dataclass(frozen=True)
class VehicleModel:
    body_radius_m: float
    mu: float
    rotation_rate_rps: float
    latitude_deg: float
    target_altitude_m: float
    leg_offset_m: float
    density_by_altitude: tuple[float, ...] = ()
    density_step_m: float = 2000.0

    # 此向量以星心为原点，指到落点平面。加上相对落点的坐标，即可得到以星心为原点的位置。
    @cached_property
    def origin(self) -> Vector:
        return 0.0, 0.0, self.body_radius_m + self.target_altitude_m

    # 天体自转轴在局部北、上平面内。落点纬度决定两个分量，东向分量为零。
    @cached_property
    def spin_axis(self) -> Vector:
        latitude = radians(self.latitude_deg)
        return 0.0, cos(latitude), sin(latitude)

    @cached_property
    def spin(self) -> Vector:
        return scale(self.spin_axis, self.rotation_rate_rps)

    def gravity(self, radius_m: float) -> float:
        return self.mu / radius_m**2

    # 把海拔映射到相邻采样点并线性插值。低于海平面使用首段，表外高空按零密度。
    def density(self, altitude_m: float) -> float:
        if not self.density_by_altitude:
            return 0.0
        index = max(0.0, altitude_m) / self.density_step_m
        lower = int(index)
        if lower + 1 >= len(self.density_by_altitude):
            return 0.0
        first, second = self.density_by_altitude[lower:lower + 2]
        return first + (index - lower) * (second - first)

    # 用以星心为原点的位置计算重力向量。方向朝星心，大小随半径平方反比变化。
    def gravity_vector(self, position: Vector) -> Vector:
        radius = length(position)
        return scale(position, -self.mu / radius**3)

    # 将阻力等效为动压乘面积。力方向与相对空气的速度相反。
    def drag_force(self, position: Vector, air_velocity: Vector, drag_area_m2: float) -> Vector:
        density = self.density(length(position) - self.body_radius_m)
        return scale(air_velocity, -0.5 * density * drag_area_m2 * length(air_velocity))

    def from_inertial(self, position: Vector, velocity: Vector, elapsed_s: float) -> tuple[Vector, Vector]:
        # 预测器的轴在当前采样瞬间与落点坐标系重合，随后保持不转。
        angle = -self.rotation_rate_rps * elapsed_s
        sine, cosine = sin(angle), cos(angle)
        axis = self.spin_axis

        # 用绕自转轴的旋转公式把位置与速度向量转回所预测时刻的地固坐标。
        def rotate(vector: Vector) -> Vector:
            return add(add(scale(vector, cosine), scale(cross(axis, vector), sine)),
                       scale(axis, dot(axis, vector) * (1.0 - cosine)))

        body_position = rotate(position)
        # 去掉落点参考系随天体共转的速度项，输出相对地面的速度。位置再减落点原点。
        relative_velocity = subtract(rotate(velocity), cross(self.spin, body_position))
        return subtract(body_position, self.origin), relative_velocity


# 星心半径用于顶点估算。预计触地点使用相对落点的局部坐标。
@dataclass(frozen=True)
class BallisticForecast:
    apex_radius_m: float
    impact_after_s: float
    impact_position: Vector | None


def forecast_ballistic(environment: VehicleModel, state: FlightState, navigation: NavigationSample,
                       drag_area_m2: float, max_seconds: float = 300.0, step_s: float = 1.0) -> BallisticForecast:
    # 把相对地面的速度加上共转速度，在星心非旋转系中逐步积分。
    position = add(environment.origin, navigation.position)
    velocity = add(navigation.velocity, cross(environment.spin, position))
    elapsed = 0.0
    apex_radius = length(position)
    height = navigation.position[2] - environment.leg_offset_m

    # 假设空气随天体共转。先扣除当地共转速度，再把估计阻力除以当前质量，与重力相加。
    def acceleration(point: Vector, speed: Vector) -> Vector:
        air_velocity = subtract(speed, cross(environment.spin, point))
        drag = environment.drag_force(point, air_velocity, drag_area_m2)
        return add(environment.gravity_vector(point), scale(drag, 1.0 / state.mass_kg))

    local_position = navigation.position
    # 用中点法按秒步进。中点的速度与加速度分别用于更新位置与速度。
    while elapsed < max_seconds:
        first_accel = acceleration(position, velocity)
        middle_position = add(position, scale(velocity, step_s * 0.5))
        middle_velocity = add(velocity, scale(first_accel, step_s * 0.5))
        position = add(position, scale(middle_velocity, step_s))
        velocity = add(velocity, scale(acceleration(middle_position, middle_velocity), step_s))
        apex_radius = max(apex_radius, length(position))
        previous_position = local_position
        local_position, local_velocity = environment.from_inertial(position, velocity, elapsed + step_s)
        next_height = local_position[2] - environment.leg_offset_m
        # 下行越过着陆腿接触平面后，用相邻两步内插触地时刻和位置。
        if next_height <= 0.0 and local_velocity[2] <= 0.0:
            fraction = max(0.0, height) / max(1e-9, height - next_height)
            impact = add(previous_position, scale(subtract(local_position, previous_position), fraction))
            return BallisticForecast(apex_radius, elapsed + step_s * fraction, impact)
        height = next_height
        elapsed += step_s

    # 预测时窗内未找到接触点时，仍返回已观测到的顶点半径。
    return BallisticForecast(apex_radius, inf, None)


@dataclass(frozen=True)
class BrakingForecast:
    distance_m: float
    fuel_kg: float


def forecast_braking(environment: VehicleModel, state: FlightState, navigation: NavigationSample,
                     delay_s: float, target_speed_mps: float, thrust_fraction: float = 0.85) -> BrakingForecast:
    # 保守估算按零气动力、竖直减速，用预计高度和质量逐步更新重力和推力加速度。
    height = max(0.0, navigation.position[2] - environment.leg_offset_m)
    speed = max(0.0, -navigation.velocity[2])
    radius = environment.origin[2] + height
    gravity = environment.gravity(radius)
    # 将转姿态或点火尚未生效的时间近似为自由落体，先计入这一段下降距离和增加的速度。
    distance = speed * delay_s + 0.5 * gravity * delay_s**2
    speed += gravity * delay_s
    fuel = 0.0
    # 按最大推力的一部分估算竖直制动。比冲乘标准重力得到喷气速度，用于估算耗油。
    thrust = state.max_thrust_n * thrust_fraction
    exhaust_mps = navigation.specific_impulse_s * STANDARD_GRAVITY
    if thrust <= 0.0 or exhaust_mps <= 0.0:
        return BrakingForecast(inf, inf)
    # 最低质量包含主发动机烧不到的资源，例如 RCS 推进剂或过量氧化剂。
    minimum_mass = max(state.dry_mass_kg, state.mass_kg - state.fuel_mass_kg)
    for _ in range(2000):
        if speed <= target_speed_mps:
            return BrakingForecast(distance, fuel)
        gravity = environment.gravity(max(environment.origin[2], radius - distance))
        mass = max(minimum_mass, state.mass_kg - fuel)
        braking_accel = thrust / mass - gravity
        if braking_accel <= 0.0:
            break
        # 最后一步缩短到刚好减到目标速度的时长，避免把额外制动距离计入结果。
        dt = min(0.25, (speed - target_speed_mps) / braking_accel)
        distance += speed * dt - 0.5 * braking_accel * dt**2
        speed -= braking_accel * dt
        fuel += thrust * dt / exhaust_mps
    # 达到迭代上限，或推力不足以减速时，用无穷表示该制动估算不可行。
    return BrakingForecast(inf, inf)
