"""Generate a standalone, interactive HTML report from a flight CSV."""
from __future__ import annotations

import argparse
import csv
import json
from html import escape
from math import atan2, cos, exp, hypot, isfinite, sin
from pathlib import Path
from string import Template


# 轨迹使用天体固连系的质心位置。只有高度的旧日志仍可回放，但缺少水平位移。
POSITION_COLUMNS = ("body_position_x_m", "body_position_y_m", "body_position_z_m")
# 每条曲线依次配置 CSV 列名、图例名称、颜色、线型和单位换算除数。
PANELS = (
    ("垂直速度 (m/s)", (
        ("vertical_speed_mps", "实际垂直速度", "#007d8a", "solid", 1),
        ("plan_target_vertical_speed_mps", "目标垂直速度", "#a04716", "dash", 1),
    )),
    ("竖直推力 (kN)", (
        ("actuator_requested_vertical_thrust_n", "请求推力", "#6353ab", "dot", 1000),
        ("actuator_commanded_vertical_thrust_n", "指令推力", "#a04716", "dash", 1000),
        ("actuator_actual_vertical_thrust_n", "实测竖直推力", "#007d8a", "solid", 1000),
    )),
    ("制动余量 (m)", (
        ("plan_braking_margin_m", "制动余量", "#24784d", "solid", 1),
    )),
)
# 把 CSV 中的阶段码转成中文标签。历史或新增的未识别阶段仍可按时间回放。
PHASE_NAMES = {
    "prelaunch": "准备起飞",
    "countdown": "起飞倒计时",
    "launch_ascent": "动力上升",
    "terminal_coast": "滑行",
    "correction_align": "RCS 预转",
    "correction_burn": "落点修正点火",
    "ballistic_descent": "无动力下降",
    "landing_burn": "着陆点火",
    "alignment": "低空对点",
    "final_descent": "最后下降",
    "touchdown_shutdown": "触地关机",
}

# 演示视图按列存储遥测。缺测值保留 null，不能把数据缺失显示成零误差。
DISPLAY_COLUMNS = {
    "apex": "plan_predicted_apex_m", "height": "height_m", "goal": "plan_target_height_m",
    "up": "target_up_speed_mps", "targetSpeed": "plan_target_vertical_speed_mps",
    "leg": "target_leg_height_m", "east": "target_east_m", "north": "target_north_m",
    "predEast": "predicted_impact_east_m", "predNorth": "predicted_impact_north_m",
    "ve": "target_east_speed_mps", "vn": "target_north_speed_mps",
    "de": "actual_direction_east", "dn": "actual_direction_north", "du": "actual_direction_up",
    "angle": "attitude_error_deg", "rate": "angular_rate_rps",
    "throttle": "actuator_throttle", "thrust": "actual_thrust_n", "maxThrust": "max_thrust_n",
    "fuel": "main_propellant_mass_kg", "stop": "plan_stop_distance_m",
    "margin": "plan_braking_margin_m", "impact": "plan_predicted_impact_s",
    "count": "countdown_remaining_s", "contactSpeed": "touchdown_speed_mps",
    "mass": "mass_kg", "gravity": "gravity_mps2", "fuelBudget": "landing_fuel_budget_kg",
    "verticalError": "control_velocity_error_mps",
}


# CSV 的空白或非数值字段返回 None。保留正负无穷，供状态说明单独显示。
def number(value: str | None) -> float | None:
    try:
        return float(value) if value else None
    except ValueError:
        return None


# 绘图坐标需要有限数值。无穷和非数值转成空点，保留列表的采样对齐。
def finite(value: str | None) -> float | None:
    parsed = number(value)
    return parsed if parsed is not None and isfinite(parsed) else None


def read_log(path: Path) -> tuple[list[dict[str, str]], list[float], list[str]]:
    # 有效控制采样用于画图，错误事件单独收集并在报告中显示。
    samples = []
    times = []
    errors = []
    # 允许有或没有 UTF-8 BOM 的 CSV。事件、时间、高度是支持旧日志的最小字段集合。
    with path.open(encoding="utf-8-sig", newline="") as source:
        reader = csv.DictReader(source)
        if not {"event", "ut_s", "height_m"} <= set(reader.fieldnames or ()):
            raise ValueError("飞行 CSV 缺少 event、ut_s 或 height_m 列")
        for row in reader:
            if row["event"] == "error" and row.get("error"):
                errors.append(row["error"])
            time = finite(row["ut_s"])
            if row["event"] == "control" and row.get("valid") != "False" and time is not None:
                times.append(time)
                samples.append(row)
    if not samples:
        raise ValueError("日志中没有有效的控制采样")
    # 用首条有效控制采样的 UT 作为时间零点。
    origin = times[0]
    return samples, [time - origin for time in times], errors


def local_trajectory(samples: list[dict[str, str]]) -> tuple[list[tuple[float | None, ...]], bool]:
    # 读取随天体旋转的参考系中的质心坐标，把缺失、非有限或全零的坐标视为空值。
    positions = []
    for row in samples:
        x, y, z = (finite(row.get(key)) for key in POSITION_COLUMNS)
        position = None
        if x is not None and y is not None and z is not None and (x or y or z):
            position = (x, y, z)
        positions.append(position)

    origin = next((point for point in positions if point is not None), None)
    if origin is None:
        # 整份日志都没有有效三维位置时，只沿竖轴画出记录的离地高度。
        return [(0.0, 0.0, finite(row.get("height_m"))) for row in samples], False

    # kRPC 的 +Y 指向北极，+Z 指向赤道上的东经 90°。
    x, y, z = origin
    longitude = atan2(z, x)
    latitude = atan2(y, hypot(x, z))
    # 用起点的经纬度建立固定的东、北、上三个单位向量。
    east = (-sin(longitude), 0.0, cos(longitude))
    north = (-sin(latitude) * cos(longitude), cos(latitude), -sin(latitude) * sin(longitude))
    up = (cos(latitude) * cos(longitude), sin(latitude), cos(latitude) * sin(longitude))
    points = []
    for point in positions:
        if point is None:
            # 缺少坐标时保留空点，让轨迹与遥测仍按同一索引对齐。
            points.append((None, None, None))
            continue
        # 先减去原点，再用点积求出沿东、北、上三个方向的位移（米）。
        offset = tuple(value - start for value, start in zip(point, origin))
        points.append(tuple(sum(value * direction for value, direction in zip(offset, axis))
                            for axis in (east, north, up)))
    return points, True


def plan_view_radii(times: list[float], distances: list[float | None]) -> list[float]:
    """预排俯视镜头的可见半径，单位米。只平滑镜头，保留真实位置的超调。"""
    # 逆向保留后续轨迹所需的空间，避免越过靶心后镜头又往外拉。
    radius = 1.25
    radii = [radius] * len(times)
    for i in reversed(range(len(times))):
        radius = max(radius, 1.12 * (distances[i] or 0.0))
        radii[i] = radius
    # 两级低通按日志秒数缓入、缓出。拖动、逐帧和使用不同倍速都得到同一画幅。
    for _ in range(2):
        for i in range(1, len(times)):
            keep = exp(-(times[i] - times[i-1]) / 0.75)
            radii[i] += (radii[i-1] - radii[i]) * keep
    return [round(r, 6) for r in radii]


def presentation_data(samples: list[dict[str, str]], times: list[float]) -> dict:
    """提取逐帧演示数据。用接地事件与计划状态识别子阶段，不按示例飞行时间猜测。"""
    data = {key: [finite(row.get(column)) for row in samples]
            for key, column in DISPLAY_COLUMNS.items()}
    # UT 相减产生的浮点尾差不能让手动跳到 108.54 秒时还停留在上一帧。
    data["time"] = [round(t, 6) for t in times]
    data["phase"] = []
    data["reason"] = []
    data["legs"] = []
    data["alt"] = []
    data["horizontalTarget"] = []
    data["correctionForce"] = []
    distances = []
    deployed = None
    origin = None
    for i, row in enumerate(samples):
        phase = row.get("phase") or "unknown"
        # 飞控在同一次着陆点火内对点并恢复下降。只拆分回放阶段，保留原始指令和状态。
        if phase == "landing_burn":
            if row.get("plan_status") == "align_above_target":
                phase = "alignment"
            elif (i and data["phase"][-1] in ("alignment", "final_descent")) or row.get("phase_reason") in (
                "landing_alignment_complete", "landing_alignment_reserve", "landing_alignment_timeout"
            ):
                phase = "final_descent"
        data["phase"].append(phase)
        data["reason"].append(row.get("phase_reason") or "")
        if row.get("legs_command") in ("True", "False"):
            deployed = row["legs_command"] == "True"
        data["legs"].append(deployed)
        if data["up"][i] is None:
            data["up"][i] = finite(row.get("vertical_speed_mps"))
        position = [finite(row.get(k)) for k in POSITION_COLUMNS]
        radius = hypot(*position) if None not in position else None
        if i == 0:
            origin = radius
        data["alt"].append(round(radius - origin, 4) if radius and origin else None)
        east, north, h = data["east"][i], data["north"][i], data["leg"][i]
        distance = hypot(east, north) if east is not None and north is not None else None
        distances.append(distance)
        # 旧 CSV 没有目标横速。按 calculate_landing 的位置外环和限速恢复模长。
        # 高空修正按预测偏差请求推力，不能把制导的占位零值当作速度目标。
        target = None
        if row.get("phase") == "landing_burn" and distance is not None and h is not None:
            target = min(0.25 * distance, min(22.0, max(1.0, 0.15 * h)))
        data["horizontalTarget"].append(target)
        # 修正推力取自控制器三轴需求。不能用限幅后的油门或实测推力代替。
        force = None
        if phase == "correction_burn":
            components = [finite(row.get(f"control_{axis}_thrust_n")) for axis in ("east", "north", "vertical")]
            if None not in components:
                force = hypot(*components)
        data["correctionForce"].append(force)
    data["viewRadius"] = plan_view_radii(times, distances)
    return data


def build_report(source: Path, output: Path, *, target_name: str = "目标点",
                 landing_radius_m: float = 15.0, analysis: bool = False) -> None:
    # 只在实际生成报告时导入 Plotly，读取或投影日志的函数可以独立使用。
    from plotly import graph_objects as go
    from plotly.subplots import make_subplots

    # 保护输入日志和 HTML 模板。路径解析覆盖相对路径与符号链接，同文件检查也覆盖硬链接。
    if source.resolve() == output.resolve() or (output.exists() and source.samefile(output)):
        raise ValueError("请为 HTML 报告指定与输入 CSV 不同的路径")
    template_path = Path(__file__).with_name("replay.html")
    picker = template_path.with_name("replay_csv.js")
    exporter = template_path.with_name("replay_export.js")
    media = template_path.parent / "vendor" / "mediabunny.min.js"
    for asset in (template_path, template_path.with_suffix(".css"), template_path.with_suffix(".js"),
                  picker, exporter, media, media.with_name("mediabunny.LICENSE")):
        if output.resolve() == asset.resolve() or (output.exists() and asset.samefile(output)):
            raise ValueError("输出路径指向回放模板，请使用其他文件名，例如 flight_replay.html")
    if output.suffix.lower() == ".csv":
        raise ValueError("请勿用 HTML 报告覆盖 CSV 文件")
    if not isfinite(landing_radius_m) or landing_radius_m <= 0:
        raise ValueError("目标圈半径必须是有限正数")
    template = Template(template_path.read_text(encoding="utf-8"))
    samples, times, errors = read_log(source)
    if any(b < a for a, b in zip(times, times[1:])):
        raise ValueError("飞行日志的采样时间倒退，请检查是否合并了多次试飞")
    data = presentation_data(samples, times)
    data.update(target=target_name, radius=landing_radius_m, analysis=analysis,
                labels=PHASE_NAMES, interrupted=bool(errors))
    points, has_position = local_trajectory(samples)
    x, y, z = map(list, zip(*points))
    # 滑块初始指向第一个能画出来的轨迹点。
    first = next((index for index, altitude in enumerate(z) if altitude is not None), 0)
    # 字段顺序对应 replay.html 中滑块读取的 customdata。
    sample_info = [
        [time, PHASE_NAMES.get(phase, "未知阶段"),
         escape(row.get("phase_reason") or ""), escape(row.get("plan_status") or ""),
         margin_label(row)]
        for time, row, phase in zip(times, samples, data["phase"])
    ]
    trajectory = go.Figure([
        go.Scatter3d(
            x=x, y=y, z=z, mode="lines+markers" if len(samples) == 1 else "lines",
            line=dict(color="#007d8a", width=5), marker=dict(size=3, color="#007d8a"),
            customdata=sample_info,
            hovertemplate="%{customdata[0]:.2f} s · %{customdata[1]}<br>"
                          "东 %{x:.2f} m · 北 %{y:.2f} m · 上 %{z:.2f} m<extra></extra>",
        ),
        # 单独画一个标记点，供滑块更新当前轨迹位置。
        go.Scatter3d(x=[x[first]], y=[y[first]], z=[z[first]], mode="markers",
                     marker=dict(color="#b94c21", size=6), hoverinfo="skip"),
    ])
    trajectory.update_layout(
        showlegend=False, margin=dict(l=0, r=0, t=0, b=0), paper_bgcolor="#ffffff",
        scene=dict(xaxis_title="东 (m)", yaxis_title="北 (m)",
                   zaxis_title="相对起点向上 (m)" if has_position else "离地高度 (m)",
                   aspectmode="cube", camera=dict(eye=dict(x=1.45, y=1.65, z=0.95))),
    )

    # 各条遥测曲线沿用轨迹的采样索引。面板共用经过时间，推力在绘制时从 N 换算为 kN。
    report = make_subplots(rows=3, cols=1, shared_xaxes=True, vertical_spacing=0.14)
    for panel, (unit, series) in enumerate(PANELS, start=1):
        for key, name, color, dash, scale in series:
            values = [finite(row.get(key)) for row in samples]
            report.add_trace(go.Scatter(
                x=times, y=[value / scale if value is not None else None for value in values],
                name=name, mode="lines+markers" if len(samples) == 1 else "lines",
                line=dict(color=color, dash=dash, width=2), legendgroup=str(panel),
                hovertemplate="%{y:.2f}<extra>%{fullData.name}</extra>",
            ), row=panel, col=1)
        report.update_yaxes(title_text=unit, row=panel, col=1)
    report.update_yaxes(zeroline=True, zerolinecolor="#82918e", row=3, col=1)
    report.update_xaxes(title_text="飞行经过时间 (s)", row=3, col=1)
    # 三幅遥测图共享时间轴。第一条竖线跟随滑块，之后的虚线标记阶段切换。
    report.add_shape(type="line", xref="x3", yref="paper", x0=times[first], x1=times[first],
                     y0=0, y1=1, line=dict(color="#b94c21", width=2))
    for i, (time, row) in enumerate(zip(times, samples)):
        if row.get("phase_changed") == "True" or (i and data["phase"][i] != data["phase"][i-1]):
            report.add_shape(type="line", xref="x3", yref="paper", x0=time, x1=time,
                             y0=0, y1=1, layer="below",
                             line=dict(color="#82918e", width=1, dash="dot"))
    # 这一列没有可绘制的有限值时，直接在制动余量面板提示。
    if all(finite(row.get("plan_braking_margin_m")) is None for row in samples):
        report.add_annotation(x=0.5, y=0.5, xref="x3 domain", yref="y3 domain",
                              text="没有有限的制动余量", showarrow=False)
    report.update_layout(
        hovermode="x unified", paper_bgcolor="#ffffff", plot_bgcolor="#f5f8f8",
        margin=dict(l=77, r=18, t=36, b=50), font=dict(color="#253833", size=12),
        legend=dict(orientation="h", y=1.02, x=0, tracegroupgap=2,
                    groupclick="toggleitem"),
    )

    config = dict(displaylogo=False, responsive=True, scrollZoom=False)
    note = ("KSP 质心轨迹，以首个有效位置采样为原点。各轴独立缩放。" if has_position else
            "这份日志只有离地高度，轨迹沿竖轴绘制，东西和南北坐标置零。")
    output.parent.mkdir(parents=True, exist_ok=True)
    # 第一幅图嵌入 Plotly.js，第二幅图复用它，让同一份 HTML 能离线打开。
    output.write_text(template.substitute(
        name=escape(source.name), note=note, first=first, last=len(samples) - 1,
        style=template_path.with_suffix(".css").read_text(encoding="utf-8"),
        player=template_path.with_suffix(".js").read_text(encoding="utf-8"),
        media=media.read_text(encoding="utf-8"),
        exporter=exporter.read_text(encoding="utf-8"),
        picker=picker.read_text(encoding="utf-8"),
        schema=json.dumps(dict(columns=DISPLAY_COLUMNS, position=POSITION_COLUMNS,
                               series=[(key, scale) for _, panel in PANELS for key, _, _, _, scale in panel])),
        # 阻止来自日志或命令行的文本提前闭合 script 标签。
        data=json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c"),
        errors="".join(f'<p class="error">{escape(error)}</p>' for error in errors),
        trajectory=trajectory.to_html(full_html=False, div_id="trajectory", config=config),
        telemetry=report.to_html(full_html=False, div_id="telemetry", config=config,
                                 include_plotlyjs=False),
    ), encoding="utf-8")


def margin_label(row: dict[str, str]) -> str:
    # 图表跳过无穷值，选中采样时仍可在说明中看到正负无穷。
    margin = number(row.get("plan_braking_margin_m"))
    if margin == float("-inf"):
        return "−∞ m"
    if margin == float("inf"):
        return "+∞ m"
    return f"{margin:.2f} m" if margin is not None and isfinite(margin) else "无数据"


def main() -> int:
    parser = argparse.ArgumentParser(description="从飞行 CSV 生成可离线打开的 HTML 回放")
    parser.add_argument("csv", type=Path, help="飞行日志 CSV 文件")
    parser.add_argument("-o", "--output", type=Path, help="输出路径，默认与日志同名，扩展名为 .html")
    parser.add_argument("--target-name", default="目标点", help="演示中显示的落点名称")
    parser.add_argument("--landing-radius-m", type=float, default=15.0, help="与飞行时一致的目标圈半径")
    parser.add_argument("--analysis", action="store_true", help="打开报告时先显示工程分析")
    args = parser.parse_args()
    # 省略输出参数时，报告放在输入 CSV 旁边，只替换扩展名。
    output = args.output or args.csv.with_suffix(".html")
    try:
        build_report(args.csv, output, target_name=args.target_name,
                     landing_radius_m=args.landing_radius_m, analysis=args.analysis)
    # 缺少 Plotly 时给出安装提示。其他模块导入问题保留原异常栈。
    except ModuleNotFoundError as exc:
        if exc.name != "plotly":
            raise
        parser.exit(2, "请先安装回放依赖：uv pip install 'plotly>=6,<7'\n")
    except (OSError, ValueError, csv.Error) as exc:
        parser.exit(2, f"无法生成回放：{exc}\n")
    print(f"飞行回放已生成：{output.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
