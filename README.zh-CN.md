# KSP 可回收火箭 GNC｜kRPC 定点着陆 · v0.2.1

[English](README.md) · 简体中文 · [Français](README.fr.md)

这是一个用 Python 和 kRPC 为《Kerbal Space Program》可回收火箭实现的制导、导航与控制（GNC）系统。从发射台起飞后，程序预测弹道顶点和落点，按需进行落点修正，在下降时控制推力和姿态，直到接地关机。也可以从空中直接接管着陆。

项目带有三维离线仿真器。仿真与 KSP 共用飞行状态机、制导和控制器。两种模式都能输出飞行 CSV，并生成可在浏览器离线打开的 3D 回放。KSP 飞行时还可开启实时矢量画线。

![KSP 中可回收火箭在组装大楼屋顶上方点火减速](docs/images/landing.jpg)

*从发射台起飞并升至约 20 km 后，火箭进入组装大楼（VAB）屋顶的最后进近。*

## v0.2.1 主要变化

火箭先根据预测落点做高空修正，再用水平位置和速度反馈对准屋顶。v0.2.1 改进了低空对点结束后的下降过程，沿用上一帧的目标竖速和前馈加速度，避免切换高度目标时突然收油。

三次 KSP 楼顶试飞的水平落点误差分别为 **0.479 m、0.524 m、0.537 m**。三次从退出对点到接地关机前均未出现零油门。这些是特定箭体和存档的实测记录，离线仿真使用另一组初始条件。

## 项目目录

- `landing/` — 飞控、离线仿真器、回放生成器及网页模板
- `tests/` — 单元测试和可选的浏览器导出测试
- `docs/images/` — README 插图
- `logs/` — 本机生成的飞行 CSV 和同名 HTML 回放，Git 忽略此目录

## 快速开始

项目需要 **Python 3.10 或更高版本**。以下以 Python 3.12 和 PowerShell 为例。克隆或下载项目后，在项目根目录执行命令。

### 使用 uv

安装 uv 后，从 `uv.lock` 同步依赖并运行离线仿真。[uv 安装说明](https://docs.astral.sh/uv/getting-started/installation/)

```powershell
uv sync --locked --python 3.12
uv run --locked -m landing --simulate
```

默认仿真从地面起飞，目标顶点为起点上方 **20,000 米**，落点在起点以东 **250 米**、以北 **100 米**。飞行结束后，终端会打印实际顶点、触地速度、倾角和落点误差。一次默认离线运行的结果为顶点约 **20,003 米**、水平落点误差 **1.27 米**、触地垂直速度 **1.33 m/s**。

首次运行会自动创建 `logs/take01.csv`。重复运行时编号递增，请把下方命令中的文件名换成终端显示的实际文件名。用浏览器打开生成的同名 HTML 即可回放。

```powershell
uv run --locked -m landing.replay logs/take01.csv
```

### 使用 Python 和 pip

确认终端可以运行 `python` 后，创建虚拟环境，从 [`requirements.txt`](requirements.txt) 安装依赖，再启动同样的仿真和回放。

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m landing --simulate
.\.venv\Scripts\python.exe -m landing.replay logs/take01.csv
```

macOS 或 Linux 下用 `python3 -m venv .venv` 创建环境，后续命令用 `.venv/bin/python` 启动。

## 在 KSP 中运行

如果通过 pip 安装，把以下示例开头的 `uv run --locked` 换成 Windows 下的 `.\.venv\Scripts\python.exe`，或 macOS 和 Linux 下的 `.venv/bin/python`。游戏端 kRPC 配置和飞行参数通用。

### 准备游戏和火箭

1. 在 KSP 1.12.5 中安装与 Python 客户端匹配的 **kRPC 0.8.x** 游戏插件。项目锁定的 Python 客户端版本见 [`requirements.txt`](requirements.txt)。[kRPC 发布页](https://github.com/krpc/krpc/releases) · [游戏端安装说明](https://krpc.github.io/krpc/0.8.0/getting-started.html)
2. 进入存档并打开 kRPC 窗口，确认 **Protobuf over TCP/IP** 服务在运行。本机连接默认使用 `127.0.0.1:50000`。[kRPC 服务配置](https://krpc.github.io/krpc/0.8.0/getting-started.html#configuration)
3. 选中准备起飞的火箭，并让它在发射台站稳。首次试验可以使用单级可回收火箭，配备可关停、可重新点火的主发动机、着陆腿和 RCS。
4. 配置 `--leg-offset-m`。它表示质心到展开后腿端沿箭体轴线的距离，单位是米。下面命令中的 **8.5** 是示例，使用自己的火箭测量值。

程序优先控制已启用的发动机。若有多台发动机或需要指定着陆发动机，可给对应部件添加相同标签，然后传入 `--engine-tag landing`。默认允许在起飞时触发一次预定分级来启用发动机。分级动作等同于执行一次 KSP 的下一级，运行前检查分级表。希望程序直接启用可重启的发动机时，使用 `--stage-auto-separate off`。

### 飞回发射点

东、北偏移以程序配置目标时飞船的位置为起点。飞船在发射台时，`0, 0` 对应发射点。

```powershell
uv run --locked -m landing --leg-offset-m 8.5 --target-height-m 10000 `
  --target-east-m 0 --target-north-m 0 --draw-vectors --log logs/return_to_pad.csv
```

`--target-height-m` 是相对起飞点的目标弹道顶点。实际顶点会受推力、阻力和着陆燃料储备影响。

### 按经纬度指定落点

经纬度用十进制度，北纬和东经为正，南纬和西经为负。经纬度须成对提供，与东、北偏移两种方式选其一。省略 `--target-altitude-m` 时，程序采用 kRPC 在该经纬度读到的表面海拔。

以下用一次测得的 KSC 火箭组装大楼（VAB）楼顶位置示范。建筑等级或地形模组会改变碰撞面，在自己的存档中复核停机坪位置和海拔。

```powershell
uv run --locked -m landing --leg-offset-m 8.5 --target-height-m 20000 `
  --target-latitude -0.096706 --target-longitude -74.618806 --target-altitude-m 175.5 `
  --draw-vectors --log logs/vab.csv
```

`--target-altitude-m` 填目标表面相对海平面的高度。`--leg-offset-m` 单独处理从质心到腿端的距离。测量楼顶时，可从候选点正上方向下调用 `space_center.raycast_distance()`，再把命中点传给 `body.altitude_at_position()` 换算海拔。[kRPC 射线测距](https://krpc.github.io/krpc/0.8.0/python/api/space-center/space-center.html)

![可回收火箭展开着陆腿并停在组装大楼屋顶的平台上](docs/images/landed.jpg)

*KSP 中的组装大楼屋顶定点着陆结果。*

### 只接管着陆

对已经在空中下降的飞船，加入 `--landing-only`，程序从无动力下降阶段开始。实飞时仍需给出落点和着陆腿偏移。离线时可通过参数指定初始高度和垂直速度。

```powershell
uv run --locked -m landing --simulate --landing-only --sim-height-m 500 `
  --sim-speed-mps -50 --log logs/landing_only.csv
```

## 命令行参数

完整帮助可通过 `uv run --locked -m landing --help` 查看。Windows 下使用 pip 安装时，运行 `.\.venv\Scripts\python.exe -m landing --help`。飞行中的时间参数按游戏时间计算。

### 任务与落点

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `--simulate` | 关闭 | 使用三维离线仿真器。 |
| `--landing-only` | 关闭 | 从无动力下降开始，适用于仅测试着陆。 |
| `--target-height-m` | `20000` | 相对起飞点的目标顶点高度，单位为米。 |
| `--target-east-m`、`--target-north-m` | 离线完整飞行为 `250, 100`，仅着陆为 `0, 0` | 相对起点的东、北偏移，单位为米。KSP 实飞使用偏移时，至少提供一个分量，另一项省略时按零处理。 |
| `--target-latitude`、`--target-longitude` | 按偏移计算 | KSP 目标纬度和经度，单位为度。 |
| `--target-altitude-m` | kRPC 返回的表面海拔 | KSP 目标表面的海拔，单位为米。 |
| `--landing-radius-m` | `15` | 判定落在目标范围内时允许的水平误差，单位为米。 |
| `--max-runtime-s` | `1000` | 运行的最长游戏时间，单位为秒。 |

### KSP 连接、执行与输出

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `--address`、`--rpc-port` | `127.0.0.1`、`50000` | kRPC TCP/IP 地址与端口。 |
| `--leg-offset-m` | 实飞必填 | 质心到展开腿端的轴向距离，单位为米。 |
| `--engine-tag` | 自动选择发动机 | 按 KSP 部件标签选择发动机。 |
| `--stage-auto-separate` | `on` | 允许为起飞点火触发下一级。设为 `off` 后使用已启用或可直接重启的发动机。 |
| `--draw-vectors` | 关闭 | 在 KSP 飞行画面上显示速度、目标朝向和预测落点。 |
| `--record-trajectory`、`--no-record-trajectory` | 开启 | 控制 KSP CSV 是否记录天体固连系中的质心三维坐标。 |
| `--log` | `logs/take01.csv` 起 | 省略时，实飞和仿真都在当前目录的 `logs` 中按现有最大编号加一，依次生成 `take01.csv`、`take02.csv` 等。手动指定的路径若已存在，程序会拒绝启动，保护原文件。 |

### 离线仿真

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `--sim-height-m` | 完整飞行 `0`，仅着陆 `500` | 初始离地高度，单位为米。 |
| `--sim-speed-mps` | 完整飞行 `0`，仅着陆 `-50` | 初始垂直速度，单位为 m/s，上升为正。 |
| `--sim-thrust-n` | `430000` | 发动机最大推力，单位为牛顿。 |
| `--sim-fuel-kg` | `8000` | 初始燃料质量，单位为千克。 |
| `--sim-dry-mass-kg` | `7000` | 飞船干质量，单位为千克。 |

## 飞行逻辑

状态机按遥测和制导预测推进飞行。表格按典型飞行顺序列出了阶段码和控制动作。[状态机实现](landing/state_machine.py)

| 阶段码 | 控制动作 |
| --- | --- |
| `prelaunch` | 检查接地、姿态和最大推力。 |
| `countdown` | 姿态稳定后进行 3 秒游戏时间倒计时，并持续检查起飞条件。 |
| `launch_ascent` | 姿态允许时全油门上升。预计顶点达到目标，或燃料接近着陆预算时，结束动力上升。腿端离地超过 10 米后收腿。 |
| `terminal_coast` | 零油门滑行，预测落点和剩余燃料。 |
| `correction_align` | 预测落点超出目标半径且燃料允许时，使用 RCS 转向修正方向。 |
| `correction_burn` | 对准后短时点火修正，油门上限为 55%，阶段最长 4 秒。 |
| `ballistic_descent` | 零油门下降并回正，更新着陆制动余量。 |
| `landing_burn` | 按预计制动距离和剩余高度开始减速。竖直速度 PID 控制下降，横向位置和速度控制追回落点偏差。腿端相对目标平面降到 15 米及以下时放腿。 |
| `touchdown_shutdown` | 接地后归零油门、关闭支持关停的发动机并释放自动驾驶。 |

制导把无推力的弹道预测放在星心非旋转坐标系中积分，计入天体自转，并根据高度更新重力和大气密度。控制在落点局部参考系中进行，向量按 **东、北、上** 排列。空气阻力按等效面积估算，末段还会结合推力能力、响应延迟和推进剂余量判断何时点火。

着陆时，执行器优先满足竖直制动。剩余推力、离目标平面的高度和动压共同限制横向推力。在低空偏差较大且推力、燃料和时间允许时，程序在 `landing_burn` 内切到约 **80 米**的对点目标高度，最多修正 **35 秒**，随后继续下降。

水平位置外环根据与目标的距离 `d`（米）计算指向目标的速度，大小为 `min(0.25 × d, v_max)`。若腿端距目标平面的高度为 `h`（米），则 `v_max = min(22, max(1, 0.15 × h))`，单位为 m/s。水平速度内环用 PI 调节推力。默认目标圈下，水平距离不超过 **4 m** 且横速不超过 **1.5 m/s** 时完成对点。超时或燃料余量不足也会提前结束对点。

退出对点时，制导沿用上一帧的目标竖速和前馈加速度，按游戏时间逐步恢复下降。目标向下加速度上限取 **2.5 m/s²** 和当地重力加速度的 **30%** 中较小者。接近原制动曲线时，目标速度和前馈一起平滑过渡。若高度余量耗尽且下降速度已达到或超过制动曲线的要求，立即采用原制动指令。此过程保留 PID 历史，不设置最低油门，接地后关机。

燃料预算按主发动机可达的推进剂计算。kRPC 读取各项余量，按发动机配比取最先耗尽的一项。多台发动机时，预算取单台可用量的最大值以避免重复计算共用油箱。发动机各自使用独立油箱时，该值是保守估计。

这套控制以近场弹道试验为主。更高的顶点和更远的目标会消耗更多制动及横向修正余量。达到储备条件时，程序会优先保留末段制动能力，CSV 会记录提前停推或跳过修正的原因。

## 技术路线

已完成的两个版本使用同一套 PID 控制框架。后续控制器仍在规划中。

| 版本 | 升级目标 | 如何验证 |
| --- | --- | --- |
| **v0.2.0 · 定点着陆** | 在竖直 PID 基础上加入预测落点修正与水平控制。 | 在 KSP 中完成 VAB 楼顶着陆，记录低空对点和最后下降。 |
| **v0.2.1 · 平滑进近（当前）** | 连续规划竖速，限制向下加速度并平滑调整前馈。 | 对照试飞记录，检查对点后零油门时长、触地速度和水平误差。 |
| **计划 · 大型一级与横向 LQR** | 设计能够搭载未来二级的更大一级，先在新箭体上重新整定并记录 PID 基线，再用线性二次型调节器（LQR）做末段横向位置和速度反馈，沿用垂直 PID 和现有执行器限幅。 | 使用相同箭体和着陆工况，对比收敛时间、超调和横向推力需求。 |
| **计划 · 带约束的 MPC** | 用模型预测控制（MPC）在滚动时域内协调横向修正和竖直制动，显式考虑可用推力和指令倾角上限。求解器未能及时给出可用指令时，切回基线控制器。 | 对比接近推力和倾角上限的工况，记录跟踪误差、约束超限、求解时间和回退次数。 |
| **计划 · G-FOLD 思路的着陆制导** | 以推进剂消耗为优化目标，规划动力下降的参考轨迹，再由反馈控制器跟踪。 | 固定箭体、初始状态和跟踪控制器，对比推进剂消耗和接地表现，观察制导改变带来的影响。 |

**统一试飞条件。** 从更换一级箭体开始，使用同一款一级做控制器对比。在可比的初始条件下重复发射台返场和 VAB 楼顶着陆，记录落点误差、接地垂直与水平速度、对准时间、油门变化和推进剂消耗。离线仿真与 KSP 的结果分别对比。

**两级任务里程碑。** 二级入轨可以独立开发和试飞。等二级能稳定达到目标轨道、一级也能重复回收后，再把级间分离、控制权交接和一级返场回收放进同一次 KSP 任务。

## 飞行数据与回放

### 游戏内画线

通过 `--draw-vectors` 开启实时画线。画线线程以 60 Hz 为目标刷新火箭位置和速度，目标朝向与预测落点沿用飞控最新结果。飞控周期保持 0.05 秒，实际画面刷新率受 KSP 帧率和 kRPC 延迟影响。

| 颜色 | 可视化内容 |
| --- | --- |
| 绿线 | 实际速度方向，长度按一秒位移换算，上限为 250 米。 |
| 蓝线 | 下发给自动驾驶的目标朝向，长度为 50 米。 |
| 橙线 | 从火箭连向无推力预测落点的直线，终点显示在目标平面上方约一米。 |

飞行结束时，接口会清理本次运行创建的线条。

![KSP 组装大楼上方显示速度、指令朝向和预测落点的 kRPC 画线](docs/images/vector.jpg)

*接近组装大楼时显示的 kRPC 实时矢量。*

### CSV 中的常用字段

| 字段 | 读法 |
| --- | --- |
| `ut_s`、`dt_s` | KSP 通用时间和相邻采样间隔，单位为秒。 |
| `phase`、`phase_reason`、`plan_status` | 当前阶段、状态机判定原因和制导状态。低空对点期间的计划状态为 `align_above_target`。 |
| `target_east_m`、`target_north_m` | 火箭相对目标的实际水平坐标。两项取平方和开根号得到瞬时水平偏差。 |
| `target_leg_height_m`、`target_up_speed_mps` | 腿端相对目标平面的高度，以及质心的竖直速度。高度向上为正，下降速度为负。 |
| `predicted_impact_east_m`、`predicted_impact_north_m` | 无推力预测落点相对目标的东、北坐标。 |
| `plan_braking_margin_m`、`plan_feasible` | 当前腿端高度减去预估制动距离的余量，以及制动高度和燃料估算是否均满足条件。 |
| `main_propellant_mass_kg`、`available_resource_mass_kg` | 主发动机按配比可用的推进剂质量与整船资源质量。 |
| `actuator_throttle`、`actuator_horizontal_limited` | 油门指令（0 到 1）与横向推力是否受到限制。 |
| `actuator_commanded_vertical_thrust_n`、`actuator_actual_vertical_thrust_n` | 限幅后的向上推力指令与实测向上推力。实测值采于本行命令下发前。 |
| `body_position_x_m`、`body_position_y_m`、`body_position_z_m` | 天体固连参考系下的质心坐标，供三维回放使用。 |

判断一次飞行是否完成目标，可同时看终端的两个结果。默认 **软着陆**要求垂直速度不超过 `2.5 m/s`、水平速度不超过 `2.0 m/s`、倾角不超过 `10°`。**落在目标范围内**按水平误差和 `--landing-radius-m` 比较。两项都满足时程序返回退出码 `0`，完成飞行但有指标未达标时为 `2`，运行异常停止时为 `1`。

### 生成离线 HTML

```powershell
uv run --locked -m landing.replay logs/return_to_pad.csv -o logs/return_to_pad.html
```

省略 `-o` 时，报告写在 CSV 旁边，并使用同名的 `.html` 扩展名。报告内嵌 Plotly、样式、脚本和遥测，可单独离线打开。

打开回放后，点击「选择 CSV」，在 `logs` 中按住 Ctrl 多选飞行记录。用旁边的下拉框切换记录或返回内嵌数据。切换会重置时间轴并解除已匹配的录像与同步点。目标名称和目标圈半径沿用页面配置。文件只在本机读取，刷新后需重新选择。

#### 视频演示与工程分析

```powershell
uv run --locked -m landing.replay logs/vab.csv --target-name "VAB 组装大楼" --landing-radius-m 15
```

默认先打开视频演示。用右上角切换到工程分析，或生成时加 `--analysis`。两种视图共用回放时间。工程视图保留三维轨迹和遥测图，点击采样点可以定位。只有高度的旧日志仍可回放，缺测的读数显示为横线。

1. 选择「横屏 16:9」录制整屏解说，或选「竖屏 640:1080」单独录制右侧解说。全屏时按比例居中，在 OBS 中裁掉黑边。画幅指比例，输出像素数取决于显示器和录制设置。
2. 从阶段菜单跳到起飞、关机、转向、修正、着陆等日志事件。空格播放或暂停，左右方向键移动一个遥测采样，倍速范围为 0.25× 至 8×。按 F 进入录屏全屏，Esc 退出。按 H 或双击解说区可以单独隐藏或恢复控件。
3. 要匹配录像，展开「匹配本地游戏录像」并选择同次飞行的视频。暂停后选择日志事件，拖动左侧录像的时间条到同一事件，点击「对齐此帧」。可再添加靠近末段的同步点。同步点之间线性插值，两端保持最近的时间偏移。点位必须按先后顺序对应，重新载入页面后需重新选片和对齐。默认居中裁切，勾选「保留完整画面」可留黑边显示全幅。视频文件不会嵌入报告。
4. 点击「模块图 M」或按 **M**，在当前飞行图与程序模块图之间切换。纯画面和全屏下也可切换，播放进度保持不变。橙色框对应右侧公式所在的文件，青色表示本阶段参与运行的模块，灰色表示本阶段未调用。模块图依据 v0.2.1 控制循环及日志阶段还原数据流，日志没有逐函数调用记录。
5. 在「匹配本地游戏录像」下点击 **导出解说视频**，选择保存位置，等待合成完成。建议在桌面 Chrome 或 Edge 打开新版 HTML。旧 HTML 需要用新版 `python -m landing.replay` 重新生成。导出使用浏览器本地编码，无需 OBS、服务器或单独安装 FFmpeg。

### 导出左侧录像和右侧解说

- **先对齐。** 推荐在起飞点火和接地关机各设一个同步点。中段若有漂移，可在高空短推再补一个。没有同步点时从两边的零秒开始。导出按原录像时间反查日志，保留原始播放速度，预览倍速不影响成片。
- **选范围。** 默认「同步飞行段」从日志开始和录像开始中较晚的一刻算起，在片源允许时多留一秒接地画面。「整段录像」保留片头片尾，超出日志范围时右栏保持首帧或末帧。
- **选画面。** 输出为 1920×1080 的 H.264 MP4，可选 60 或 30 帧。左侧 1280×1080，默认居中裁切，勾选「保留完整画面」后等比缩放补黑边。右侧 640×1080，跟随自动切图、指定图示或模块图。文件不含浏览器控件。
- **选声音。** 默认导出主音轨为 AAC，原片没有音轨时静音。音轨不兼容时会提示，可改用带 AAC 音轨的录像或取消「保留原声」。编码支持由浏览器和系统决定。
- **保存。** 建议保持页面打开，导出期间可取消。支持文件选择器时分块写入，成功后提交。其他环境在内存中生成并下载，预计超过 600 MiB 的视频请用支持直接保存的桌面浏览器。录屏与 CSV 全程留在本机。

导出使用随页面内嵌的 [Mediabunny 1.66.8 源码发行包](https://registry.npmjs.org/mediabunny/-/mediabunny-1.66.8.tgz)中的原版浏览器库，见 [MPL-2.0 许可证](landing/vendor/mediabunny.LICENSE)。

### 解说栏读数

右侧按阶段显示一条核心公式和当前结果。高空修正时，`d∥` 表示预测偏差沿修正方向可追回的距离，推力读数取控制器三轴推力需求的合力。着陆制动时，`a` 是制导规划的减速度，剩余高度最低取零。低空对点看限速后的目标横速，最后下降看目标竖速减去实测竖速。接地误差由东向、北向偏差合成。距离和标尺统一用 m，接地误差显示三位小数。

任务剖面按事件时间示意进度，横纵轴不等比例。灰白实线表示已飞阶段，橙色虚线表示后续阶段。箭体沿曲线切线放置，返程时箭尾朝着落点。这里的图标朝向是示意，实际姿态请看「实测倾角」。实际水平距离与无动力预测偏差分别从东、北分量计算。

飞控在同一个 `landing_burn` 阶段内完成制动、低空对点和最后下降。回放在 `plan_status` 为 `align_above_target` 时标出「低空对点」，退出对点后单独标出「最后下降」。未经过对点的日志不会凭高度虚构这两个节点。

高空修正、着陆制动和低空对点同时显示水平、竖直速度。条长表示速度大小，竖直速度向上为正。白色竖线标记对应的目标或阈值。高空修正直接根据预测偏差请求推力，只有位置判据，速度条显示实测值。着陆时按 v0.2.1 位置外环与高度限速从日志重建目标横速，目标竖速取自制导记录。低空对点的 1.5 m/s 是恢复下降的横速上限，与实时跟踪的目标横速含义不同。

自动切图在低空对点或最后进近时切到等比例俯视，白点为当前位置，橙色十字为视野内的预测点，箭头指示水平速度方向。镜头按日志时间连续推进，标尺随画面缩放并在相邻刻度间淡入淡出，实际轨迹保留越过目标后再回调的过程。接地误差使用接地帧，估速采用仿真插值或接地前一帧。底栏高度优先用相对起点的径向高度。缺少坐标时使用当地离地高度。

目标名与判定半径没有单独写入旧日志，生成时请用 `--target-name` 和 `--landing-radius-m` 指定，默认显示「目标点」和 15 米。演示中的对点与制动阈值按当前 v0.2.1 状态机解释。录屏时建议同时核对制导状态与游戏画面。

![离线回放展示三维飞行轨迹、垂直速度、推力和制动余量](docs/images/replay.jpg)

*组装大楼试飞回放。时间滑块联动三维轨迹和遥测曲线。*

## 代码结构

```mermaid
flowchart TD
    Entry["__main__.py · 命令行"] --> Runtime["runtime.py · 控制循环"]
    Backend["krpc_interface.py / simulator.py"] -->|遥测| Runtime
    Runtime --> Guidance["guidance.py · 弹道与制导"]
    Guidance --> Model["model.py · 物理模型"]
    Guidance --> State["state_machine.py · 阶段判断"]
    State -->|阶段决策| Runtime
    Runtime --> Controller["controller.py · 推力需求"]
    Controller --> Actuator["actuator.py · 限幅与命令"]
    Actuator -->|油门、姿态、着陆腿、RCS| Backend
    Runtime --> Recorder["recorder.py · 飞行日志"]
    Recorder --> CSV["CSV"]
    CSV --> Replay["replay.py + replay.html"]
```

| 文件 | 职责 |
| --- | --- |
| [`landing/__main__.py`](landing/__main__.py) | 校验启动参数，选择 KSP 或仿真接口。 |
| [`landing/runtime.py`](landing/runtime.py) | 调度采样、预测、阶段决策、执行和记录，汇总触地结果。 |
| [`landing/types.py`](landing/types.py) | 统一遥测、制导计划、推力需求、执行反馈和阶段枚举。 |
| [`landing/model.py`](landing/model.py) | 向量运算、坐标变换、重力和阻力模型、无推力外推和制动距离估算。 |
| [`landing/guidance.py`](landing/guidance.py) | 将预测结果转换为速度目标、制动前馈和燃料预算。 |
| [`landing/state_machine.py`](landing/state_machine.py) | 判定飞行阶段、修正点火、低空对点与关机。 |
| [`landing/controller.py`](landing/controller.py) | 计算上升、落点修正和着陆的推力需求。 |
| [`landing/actuator.py`](landing/actuator.py) | 把推力换算成姿态和油门指令，并管理分级、着陆腿与 RCS。 |
| [`landing/krpc_interface.py`](landing/krpc_interface.py) | 读取 KSP 游戏遥测与主推进剂余量、下发指令、管理实时画线。 |
| [`landing/simulation/simulator.py`](landing/simulation/simulator.py) | 使用平面地表、简化大气和固定步长推进离线仿真。 |
| [`landing/recorder.py`](landing/recorder.py)、[`landing/replay.py`](landing/replay.py) | 记录 CSV 并生成可交互的回放报告。 |
| [`tests/`](tests/) | 覆盖离线飞行、kRPC 接口边界和回放坐标转换。 |

## 排查问题

| 现象 | 检查方法 |
| --- | --- |
| kRPC 连接被拒绝或握手失败 | 确认存档已载入、TCP/IP 服务正在监听，核对 `--address` 和 `--rpc-port`。按 [`requirements.txt`](requirements.txt) 核对 Python 客户端版本，并确认游戏插件支持同一协议。 |
| 提示无发动机或推力不足 | 核对当前活动飞船、部件标签、下一分级和发动机推重比。 |
| 日志显示 `landing_fuel_reserve` 或 `skip_correction` | 对照 `main_propellant_mass_kg`、`landing_fuel_budget_kg` 与预测落点。前者常见于上升途中触发燃料储备，后者可能是预测偏差在目标半径内、燃料不足或当前无有效落点预测。 |
| 着陆时未一直保持全油门 | 对照 `target_up_speed_mps`、`plan_target_vertical_speed_mps` 和 `actuator_throttle`。着陆控制按目标下降速度连续调节油门。 |
| 遥测无效或游戏时间未推进 | 检查 KSP 是否暂停、是否处于时间加速、活动飞船是否切换，并查看 CSV 的 `error` 或 `invalid_reason`。 |
| 回放中只有一条竖直线 | 检查 CSV 是否记录了三维坐标。新的 KSP 试飞可启用 `--record-trajectory`。 |

## 开发与依赖更新

```powershell
uv run --locked -m unittest discover -s tests -v
```

可选的 MP4 导出测试需要本机安装 Chrome。测试使用临时生成的飞行数据和视频。

```powershell
uv run --locked --with playwright --with imageio-ffmpeg tests/replay_export_smoke.py
```

更新 Python kRPC 客户端时，同步依赖并查看锁定版本。

```powershell
uv sync --upgrade-package krpc
uv tree --locked
uv export --locked --no-emit-project --no-header -o requirements.txt
```

游戏端插件通过 kRPC 发布包单独安装。[uv 依赖更新说明](https://docs.astral.sh/uv/concepts/projects/sync/#upgrading-locked-package-versions) · [kRPC 发布页](https://github.com/krpc/krpc/releases)

从项目根目录运行时，默认飞行记录和回放都保存在 `logs/`。请保留 `landing/` 内的回放模板、脚本、样式和 `vendor/` 依赖及许可证。
