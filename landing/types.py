# 各模块通过这里的不可变数据类传递遥测、制导目标和可执行指令。字段后缀标明单位。
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


# 字符串值作为 CSV 中的阶段码，枚举成员用于控制逻辑的阶段判断。
class Phase(str, Enum):
    PRELAUNCH = "prelaunch"  # 起飞准备，检查推力和姿态。
    COUNTDOWN = "countdown"  # 通过遥测时间推进的零油门倒计时。
    LAUNCH_ASCENT = "launch_ascent"  # 起飞后的动力上升阶段。
    TERMINAL_COAST = "terminal_coast"  # 着陆制动前的无推力滑行阶段。
    CORRECTION_ALIGN = "correction_align"  # 使用 RCS 对准修正推力方向。
    CORRECTION_BURN = "correction_burn"  # 动力修正预测落点。
    BALLISTIC_DESCENT = "ballistic_descent"  # 无动力下降并提前回正。
    LANDING_BURN = "landing_burn"  # 使用发动机减速的着陆阶段。
    TOUCHDOWN_SHUTDOWN = "touchdown_shutdown"  # 触地后关闭发动机的阶段。


# 三分量向量的顺序由使用处的坐标系约定。定点导航采用东、北、上。
Vector = tuple[float, float, float]


@dataclass(frozen=True)
class NavigationSample:
    # 位置和速度相对落点。所有向量按东、北、上排列。
    # 位置是相对落点的参考位置（米），速度是相对同一参考系的速度（米/秒）。
    position: Vector
    velocity: Vector
    # direction 是实际箭体指向的单位向量，drag_force_n 是空气阻力的三个分量（牛顿）。
    direction: Vector
    drag_force_n: Vector
    # 动压为帕斯卡。比冲为秒，用于把推力换算成质量流率。
    dynamic_pressure_pa: float
    specific_impulse_s: float


@dataclass(frozen=True)
class FlightState:
    ut_s: float  # 采样时的游戏通用时间（UT，秒）。
    dt_s: float  # 两次采样之间的仿真时间间隔（秒）。
    height_m: float  # 着陆腿脚端相对地形的垂直高度，向上为正（米）。
    vertical_speed_mps: float  # 垂直速度，上升为正、下降为负（米/秒）。
    up_cosine: float  # 箭体朝向与参考系向上的夹角余弦。配置落点后取落点局部系的向上分量。
    angular_rate_rps: float  # 飞行器相对当地地表参考系的角速度大小（弧度/秒）。
    mass_kg: float  # 飞行器当前总质量，包含燃料等资源（千克）。
    dry_mass_kg: float  # 飞行器不含资源的干质量（千克）。
    max_thrust_n: float  # 所选发动机当前可提供的最大总推力（牛顿）。
    actual_thrust_n: float  # 所选发动机当前实际输出的总推力（牛顿）。
    engines_active: bool  # 所选发动机是否全部处于启用状态。
    gravity_mps2: float  # 飞行器当前位置的重力加速度大小（米/秒²）。
    grounded: bool  # 飞行器是否在地面上或已溅落水面，起飞前也视为在地面上。
    valid: bool = True  # 当前遥测样本是否有效。
    invalid_reason: str = ""  # 样本无效的原因，样本有效时为空字符串。
    sample_age_s: float = 0.0  # 从开始读取到完成采样的实际耗时（秒）。
    touchdown_speed_mps: float | None = None  # 触地瞬间的垂直速度大小（米/秒），无记录时为 None。
    body_position_x_m: float | None = None  # 质心在随天体旋转的参考系中的 X 坐标（米）。
    body_position_y_m: float | None = None  # 同一参考系中的 Y 坐标（米）。
    body_position_z_m: float | None = None  # 同一参考系中的 Z 坐标（米）。

    # 尚未配置定点参考系时，接口可只给基础遥测。定点运行器每周期都要求有 navigation。
    navigation: NavigationSample | None = None
    main_propellant_mass_kg: float | None = None  # 所选主发动机按配比可用的推进剂质量（千克）。

    @property
    def fuel_mass_kg(self) -> float:
        # 实飞使用发动机的可用余量。仿真或旧状态只有质量差，且仿真将资源均视为推进剂。
        if self.main_propellant_mass_kg is not None:
            return self.main_propellant_mass_kg
        return self.resource_mass_kg

    @property
    def resource_mass_kg(self) -> float:
        # 整船所有资源的质量，包括可能只供 RCS 或其他部件使用的资源。
        return max(0.0, self.mass_kg - self.dry_mass_kg)


# 一帧的速度目标和预测量。计划有游戏时间有效期，超期会被飞行接口拒绝。
@dataclass(frozen=True)
class GuidancePlan:
    target_height_m: float  # 起飞时的目标弹道顶点，或低空对点时相对落点的腿端高度（米）。
    target_vertical_speed_mps: float  # 目标垂直速度，上升为正、下降为负（米/秒）。
    feedforward_accel_mps2: float  # 速度控制器使用的前馈加速度，向上为正（米/秒²）。
    planned_at_ut_s: float  # 生成制导计划时的游戏通用时间（UT，秒）。
    valid_until_ut_s: float  # 制导计划有效期截止的游戏通用时间（UT，秒）。
    feasible: bool  # 当前制动距离和制动燃料估算是否均满足条件。起飞推重比由状态机单独检查。
    status: str  # 制导状态码，记录当前计划状态或受限原因。
    stop_distance_m: float  # 从点火延迟开始到减速至目标触地速度所需的垂直距离（米）。
    braking_margin_m: float  # 腿端相对目标平面的高度减去预计制动距离（米）。
    predicted_impact_s: float  # 无推力外推的剩余触地时间（秒），模型会使用估计的空气阻力。
    predicted_apex_m: float = 0.0  # 无推力外推的预计顶点，比初始径向距离高多少米。


@dataclass(frozen=True)
class ControlDemand:
    vertical_thrust_n: float  # 控制器给出的非负向上推力需求（牛顿）。
    raw_vertical_thrust_n: float  # 控制器限幅前计算的垂直推力，可为负值（牛顿）。
    velocity_error_mps: float  # 目标垂直速度减去当前垂直速度（米/秒）。
    # 东、北向推力需求可以为负。正值向东或向北，负值向西或向南。
    east_thrust_n: float = 0.0
    north_thrust_n: float = 0.0


# 已经按推力和姿态约束换算的指令。下发由 kRPC 接口或仿真器完成。
@dataclass(frozen=True)
class ActuatorCommand:
    throttle: float  # 发给发动机的油门指令，0 为零油门，1 为全油门。
    target_up: bool  # 是否将自动驾驶的目标朝向设为当地竖直向上。
    legs: bool | None  # True 展开，False 收起，None 保持当前状态。
    activate_engines: bool  # 是否启用所选发动机。
    shutdown_engines: bool  # 是否关闭所选发动机。
    stage_next: bool = False  # 是否触发下一级分级。
    target_direction: Vector | None = None  # 定点模式的推力方向（东、北、上）。
    rcs: bool | None = None  # True 启用 RCS，False 关闭，None 保持。


# 将需求、预计能下发的推力和实际采到的推力放在同一条反馈中，方便控制器限幅和日志诊断。
@dataclass(frozen=True)
class ActuatorFeedback:
    requested_vertical_thrust_n: float  # 执行器限幅前收到的向上推力需求（牛顿）。
    achievable_vertical_thrust_n: float  # 当前姿态和推力限制下可提供的最大向上推力（牛顿）。
    commanded_vertical_thrust_n: float  # 推力需求经执行器限幅后对应的向上推力指令（牛顿）。
    actual_vertical_thrust_n: float  # 实测总推力按朝向投影得到的向上分量，最小为 0（牛顿）。
    throttle: float  # 执行器计算出的油门指令，范围为 0 到 1。
    saturated: bool  # 推力需求是否因执行器限幅而未能全部下达。
    attitude_limited: bool  # 当前朝向偏离该阶段要求的方向过多，以致限制油门。
    underperforming: bool = False  # 供 PID 区分推力未达指令，当前执行器未设置此标志，使用默认 False。
    horizontal_limited: bool = False  # 横向推力是否受姿态或可用总推力限制。


@dataclass(frozen=True)
class PhaseDecision:
    phase: Phase  # 状态机本次判定后的飞行阶段。
    reason: str  # 阶段判定的原因码，维持原阶段时通常为 hold。
    changed: bool  # 本次判定是否切换了飞行阶段。
