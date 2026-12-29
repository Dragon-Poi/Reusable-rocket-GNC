# 将每个控制周期的输入与输出铺平成 CSV，供回放和试飞诊断使用。
from __future__ import annotations

import csv
import re
from dataclasses import fields
from pathlib import Path

from .guidance import LandingPrediction
from .model import UP, angle_deg
from .types import ActuatorCommand, ActuatorFeedback, ControlDemand, FlightState, GuidancePlan, NavigationSample, PhaseDecision

# 基础遥测用数据类字段名。嵌套导航对象拆成数值列，方便绘图或按分量比较。
STATE_COLUMNS = tuple(f.name for f in fields(FlightState) if f.name != "navigation")
# target_east_m 和 target_north_m 是火箭相对目标的当前坐标。target_direction 是指令，actual_direction 才是实测朝向。
NAVIGATION_COLUMNS = (
    "target_east_m", "target_north_m", "target_leg_height_m",
    "target_east_speed_mps", "target_north_speed_mps", "target_up_speed_mps",
    "target_direction_east", "target_direction_north", "target_direction_up",
    "attitude_error_deg", "rcs_command", "legs_command", "countdown_remaining_s",
    "predicted_impact_east_m", "predicted_impact_north_m",
    "predicted_landing_fuel_kg", "available_resource_mass_kg", "specific_impulse_s",
    "drag_east_n", "drag_north_n", "drag_up_n", "dynamic_pressure_pa", "effective_drag_area_m2",
    "landing_fuel_budget_kg", "actual_direction_east", "actual_direction_north", "actual_direction_up",
)


def next_take(directory: Path = Path("logs")) -> Path:
    """预览下一个编号。实际写入时仍须独占创建，以应对并发启动。"""
    last = 0
    if directory.is_dir():
        for entry in directory.iterdir():
            match = re.fullmatch(r"take([0-9]+)\.csv", entry.name, re.IGNORECASE)
            if match:
                last = max(last, int(match[1]))
    return directory / f"take{last + 1:02d}.csv"


class FlightRecorder:
    def __init__(self, path: Path | None = None):
        while True:
            self.path = path if path is not None else next_take()
            self.path.parent.mkdir(parents=True, exist_ok=True)
            try:
                self.file = self.path.open("x", newline="", encoding="utf-8")
                break
            except FileExistsError:
                if path is not None:
                    raise FileExistsError(f"CSV already exists: {path}. Omit --log for automatic numbering.") from None
                # 另一进程刚抢先创建了该编号，重新扫描后再试。
        # 为制导、推力请求和执行反馈加不同前缀，避免同名字段冲突并区分数据来源。
        names = (["event", "error", *STATE_COLUMNS, "phase", "phase_reason", "phase_changed"]
                 + [f"plan_{f.name}" for f in fields(GuidancePlan)]
                 + [f"control_{f.name}" for f in fields(ControlDemand)]
                 + [f"actuator_{f.name}" for f in fields(ActuatorFeedback)]
                 + list(NAVIGATION_COLUMNS))
        self.writer = csv.DictWriter(self.file, fieldnames=names)
        self.writer.writeheader()

    def write(self, s: FlightState, decision: PhaseDecision, plan: GuidancePlan,
              demand: ControlDemand | None, feedback: ActuatorFeedback, *,
              navigation: NavigationSample, prediction: LandingPrediction, command: ActuatorCommand,
              countdown_remaining_s: float | None) -> None:
        # 同一行保存遥测、阶段、制导、控制请求和执行命令。
        row = {name: getattr(s, name) for name in STATE_COLUMNS}
        row.update(event="control", error="", phase=decision.phase.value,
                   phase_reason=decision.reason, phase_changed=decision.changed)
        row.update({f"plan_{f.name}": getattr(plan, f.name) for f in fields(GuidancePlan)})
        # 零推力是有效数值。当前阶段没有控制需求对象时，对应字段留空。
        row.update({f"control_{f.name}": getattr(demand, f.name) if demand is not None else ""
                    for f in fields(ControlDemand)})
        row.update({f"actuator_{f.name}": getattr(feedback, f.name) for f in fields(ActuatorFeedback)})
        direction = command.target_direction or UP
        # 预计触地点来自无推力外推。预测未交到目标平面时，两个落点分量留空。
        impact = prediction.impact_position
        # 这一组值与列名顺序一一对应。实际推力和姿态采于本帧命令发送前。
        row.update(zip(NAVIGATION_COLUMNS, (
            *navigation.position[:2], prediction.target_leg_height_m, *navigation.velocity, *direction,
            angle_deg(navigation.direction, direction), command.rcs, command.legs, countdown_remaining_s,
            impact[0] if impact is not None else None, impact[1] if impact is not None else None,
            prediction.landing_fuel_kg, s.resource_mass_kg, navigation.specific_impulse_s, *navigation.drag_force_n,
            navigation.dynamic_pressure_pa, prediction.drag_area_m2, prediction.fuel_budget_kg,
            *navigation.direction,
        )))
        # 每帧刷新缓冲，让中途停止后也能及时读取已经记录的采样。
        self.writer.writerow(row)
        self.file.flush()

    # 写入单独的错误事件。已有的基础遥测一并保存，回放可以跳过该行而显示错误信息。
    def write_error(self, reason: str, state: FlightState | None = None) -> None:
        row = {"event": "error", "error": reason}
        if state is not None:
            row.update({name: getattr(state, name) for name in STATE_COLUMNS})
        self.writer.writerow(row)
        self.file.flush()

    def close(self) -> None:
        self.file.close()
