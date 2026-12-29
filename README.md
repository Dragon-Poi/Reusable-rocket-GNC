# KSP Reusable Rocket GNC — Precision Landing with kRPC · v0.2.1

English · [简体中文](README.zh-CN.md) · [Français](README.fr.md)

A Python guidance, navigation, and control (GNC) system for reusable rockets in Kerbal Space Program (KSP), powered by kRPC. It launches from the pad, predicts the trajectory's apex and touchdown point, makes a correction burn when needed, and manages thrust and attitude through descent and touchdown. It can also take over an airborne vessel for landing only.

The project includes a 3D offline simulator that shares its flight state machine, guidance, and controllers with the KSP interface. Both modes record telemetry to CSV and generate an interactive 3D replay that runs offline in a browser. KSP flights can also display live debug vectors.

![A reusable rocket firing its engine just above the VAB roof in KSP](docs/images/landing.jpg)

*Final approach to the Vehicle Assembly Building (VAB) roof in KSP after a flight that reached about 20 km above the launch pad.*

## What changed in v0.2.1

The rocket corrects its predicted impact point at altitude, then uses horizontal position and velocity feedback to line up with the roof. v0.2.1 carries the vertical speed target and feedforward acceleration across the end of alignment to prevent an abrupt throttle cut.

Three KSP rooftop flights recorded horizontal errors of **0.479 m, 0.524 m and 0.537 m**. Throttle stayed above zero on all three flights from the end of alignment until touchdown shutdown. These results apply to the tested vehicle and save. The offline example uses different initial conditions.

## Project layout

- `landing/` — Flight controller, simulator, replay generator and web assets
- `tests/` — Unit tests and optional browser export test
- `docs/images/` — README illustrations
- `logs/` — Local CSV flight logs and matching HTML replays, ignored by Git

## Quick start

The project requires **Python 3.10 or later**. The examples use Python 3.12 and PowerShell. Run them from the repository root after cloning or downloading the project.

### With uv

Install uv, then sync the dependencies from `uv.lock` and run the offline simulation. [Install uv](https://docs.astral.sh/uv/getting-started/installation/)

```powershell
uv sync --locked --python 3.12
uv run --locked -m landing --simulate
```

The default simulation launches from the ground, aims for an apex **20,000 m** above the starting point, and targets a spot **250 m east** and **100 m north** of that point. The terminal reports the actual apex, touchdown speeds, tilt, and landing error. A sample run reached approximately **20,003 m**, landed **1.27 m** from the target, and touched down at a vertical speed of **1.33 m/s**.

The first run creates `logs/take01.csv`. Later runs increment the number. Use the actual path printed in the terminal for the replay command, then open the resulting HTML file in a browser.

```powershell
uv run --locked -m landing.replay logs/take01.csv
```

### With Python and pip

With `python` available on your PATH, create a virtual environment, install the dependencies from [`requirements.txt`](requirements.txt), and run the same simulation and replay.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m landing --simulate
.\.venv\Scripts\python.exe -m landing.replay logs/take01.csv
```

On macOS or Linux, create the environment with `python3 -m venv .venv` and use `.venv/bin/python` for the remaining commands.

## Run in KSP

If you installed with pip, replace the `uv run --locked` prefix in the examples below with `.\.venv\Scripts\python.exe` on Windows or `.venv/bin/python` on macOS and Linux. Use the same kRPC game setup and flight arguments.

### Prepare the game and vessel

1. In KSP 1.12.5, install a **kRPC 0.8.x** game plugin compatible with the Python client. Check the pinned Python client version in [`requirements.txt`](requirements.txt). [kRPC releases](https://github.com/krpc/krpc/releases) · [Server installation](https://krpc.github.io/krpc/0.8.0/getting-started.html)
2. Load a save and open the kRPC window. Confirm the **Protobuf over TCP/IP** server is running. The default local address is `127.0.0.1:50000`. [kRPC server configuration](https://krpc.github.io/krpc/0.8.0/getting-started.html#configuration)
3. Select the vessel and let it settle on the launch pad. For an initial test, use a single-stage reusable rocket with a restartable main engine that can shut down, landing legs, and RCS.
4. Set `--leg-offset-m` to the axial distance from the center of mass to the feet of the deployed landing legs, in meters. The examples use **8.5**. Use the measurement for your own vessel.

The controller selects active engines by default. To choose specific engines, assign their parts the same KSP tag and pass `--engine-tag landing`. The controller can fire the next KSP stage once at launch to ignite the selected engines. Check the staging sequence before running. Use `--stage-auto-separate off` to use active engines or restart selected engines directly.

### Return to the launch pad

East and north offsets are measured from the vessel's position when the program configures the target. With the vessel on the launch pad, `0, 0` targets the launch point.

```powershell
uv run --locked -m landing --leg-offset-m 8.5 --target-height-m 10000 `
  --target-east-m 0 --target-north-m 0 --draw-vectors --log logs/return_to_pad.csv
```

`--target-height-m` sets the desired ballistic apex above the launch point. The actual apex depends on thrust, drag, and the landing propellant reserve.

### Target a latitude and longitude

Coordinates use decimal degrees. North and east are positive, while south and west are negative. Supply latitude and longitude as a pair, or use east and north offsets. When `--target-altitude-m` is omitted, the program uses the surface elevation reported by kRPC at the specified coordinates.

This example uses a surveyed rooftop point on the Vehicle Assembly Building (VAB) at the Kerbal Space Center. Check the pad position and elevation in your own save, since facility upgrades and terrain mods can change the collision surface.

```powershell
uv run --locked -m landing --leg-offset-m 8.5 --target-height-m 20000 `
  --target-latitude -0.096706 --target-longitude -74.618806 --target-altitude-m 175.5 `
  --draw-vectors --log logs/vab.csv
```

Set `--target-altitude-m` to the elevation of the target surface above sea level. `--leg-offset-m` accounts for the distance from the center of mass to the landing feet. To measure a roof, cast down from above a candidate point with `space_center.raycast_distance()`, then pass the hit point to `body.altitude_at_position()` to obtain its elevation. [kRPC raycasting API](https://krpc.github.io/krpc/0.8.0/python/api/space-center/space-center.html)

![The reusable rocket standing on its landing legs on the VAB rooftop helipad](docs/images/landed.jpg)

*Touchdown at the VAB rooftop target in KSP.*

### Landing-only mode

Add `--landing-only` to take over a vessel that is already descending. The state machine starts in ballistic descent. For a KSP flight, provide the target and leg offset. In the offline simulator, you can set the initial altitude and vertical speed as shown below.

```powershell
uv run --locked -m landing --simulate --landing-only --sim-height-m 500 `
  --sim-speed-mps -50 --log logs/landing_only.csv
```

## Command-line options

Run `uv run --locked -m landing --help` for the full command-line help. With pip on Windows, run `.\.venv\Scripts\python.exe -m landing --help`. Flight timing uses in-game time.

### Mission and target

| Option | Default | Description |
| --- | --- | --- |
| `--simulate` | Off | Use the 3D offline simulator. |
| `--landing-only` | Off | Start in ballistic descent to test the landing sequence. |
| `--target-height-m` | `20000` | Target apex above the launch point, in meters. |
| `--target-east-m`, `--target-north-m` | `250, 100` for a full simulation, `0, 0` for landing-only simulation | East and north offsets from the starting point, in meters. In KSP offset mode, provide at least one component. An omitted component is zero. |
| `--target-latitude`, `--target-longitude` | Calculated from offsets | KSP target latitude and longitude, in degrees. |
| `--target-altitude-m` | Surface elevation reported by kRPC | Target elevation above sea level, in meters. Applies to KSP mode. |
| `--landing-radius-m` | `15` | Maximum horizontal error for an on-target landing, in meters. |
| `--max-runtime-s` | `1000` | Maximum run time in in-game seconds. |

### KSP connection, actuation, and output

| Option | Default | Description |
| --- | --- | --- |
| `--address`, `--rpc-port` | `127.0.0.1`, `50000` | Address and port of the kRPC TCP/IP server. |
| `--leg-offset-m` | Required in KSP mode | Axial distance from the center of mass to the deployed landing feet, in meters. |
| `--engine-tag` | Automatic engine selection | Select engines by KSP part tag. |
| `--stage-auto-separate` | `on` | Allow activation of the next stage to ignite the launch engines. Set to `off` to use active or directly restartable engines. |
| `--draw-vectors` | Off | Display velocity, commanded direction, and predicted impact in KSP. |
| `--record-trajectory`, `--no-record-trajectory` | On | Enable or disable recording the center-of-mass position in the body-fixed reference frame for KSP CSV logs. |
| `--log` | `logs/take01.csv` onwards | Both live flights and simulations default to one above the highest take number in `logs`. Explicit paths must be new. Use “选择 CSV” in the offline replay to open one or more local logs and switch between them. |

### Offline simulation

| Option | Default | Description |
| --- | --- | --- |
| `--sim-height-m` | `0` for full flight, `500` for landing only | Initial height above ground, in meters. |
| `--sim-speed-mps` | `0` for full flight, `-50` for landing only | Initial vertical speed in m/s. Upward is positive. |
| `--sim-thrust-n` | `430000` | Maximum engine thrust, in newtons. |
| `--sim-fuel-kg` | `8000` | Initial propellant mass, in kilograms. |
| `--sim-dry-mass-kg` | `7000` | Vessel dry mass, in kilograms. |

## Flight logic

The state machine advances according to telemetry and guidance predictions. The table shows the phases in typical flight order. [State machine implementation](landing/state_machine.py)

| Phase | Behavior |
| --- | --- |
| `prelaunch` | Check ground contact, attitude, and available thrust. |
| `countdown` | Start a three-second in-game countdown once attitude is stable, and keep checking launch conditions. |
| `launch_ascent` | Climb at full throttle when attitude permits. End powered ascent at the predicted apex target or when the propellant reserve is reached. Retract the legs once the feet are more than 10 m above ground. |
| `terminal_coast` | Coast at zero throttle while predicting the impact point and monitoring propellant. |
| `correction_align` | Use RCS to align for a correction burn when the predicted impact exceeds the target radius and the propellant budget permits. |
| `correction_burn` | Make a short correction burn after aligning. Throttle is capped at 55 percent and the phase lasts up to four seconds. |
| `ballistic_descent` | Descend at zero throttle, return to an upright attitude, and update the braking margin. |
| `landing_burn` | Start braking based on estimated braking distance and remaining height. A vertical velocity PID controls descent while horizontal position and velocity control reduce the miss distance. Deploy the legs when the feet are within 15 m of the target plane. |
| `touchdown_shutdown` | Set throttle to zero on touchdown, shut down engines that support it, and disengage the autopilot. |

Guidance integrates the unpowered trajectory in a body-centered, non-rotating frame. It accounts for the body's rotation and updates gravity and atmospheric density with altitude. Control uses a target-relative frame with components ordered **east, north, up**. The model estimates drag with an effective drag area. Braking guidance also accounts for available thrust, response delays, and remaining propellant.

During landing, the actuator prioritizes vertical braking. Remaining thrust, height above the target plane, and dynamic pressure limit lateral thrust. When the vessel is low, outside the target radius, and has enough thrust, propellant, and time, `landing_burn` targets an alignment height of about **80 m**. It allows up to **35 seconds** to close the lateral gap before continuing descent.

The outer position loop commands motion toward the target at `min(0.25 × d, v_max)` m/s. For horizontal distance `d` and foot clearance `h` in meters, `v_max = min(22, max(1, 0.15 × h))`. The inner PI loop tracks horizontal velocity. With the default landing radius, alignment succeeds within **4 m** at up to **1.5 m/s** horizontally. A timeout or low fuel margin can also end alignment.

On leaving alignment, guidance carries forward the last vertical speed target and feedforward acceleration. It ramps up the descent rate in game time, limiting the requested downward acceleration to the smaller of **2.5 m/s²** and **30%** of local gravity. The speed and feedforward blend into the braking profile together. If the braking margin runs out and the vessel is descending at or above the profile speed, the full braking profile takes priority immediately. The PID retains its history, throttle has no forced minimum, and ground contact commands shutdown.

The propellant budget uses the resources reachable by the main engines. kRPC reads the available quantities, and the propellant that runs out first at the engine's mixture ratio limits the usable total. With multiple engines, the budget uses the largest available amount reported by any one engine to avoid double-counting shared tanks. This is a conservative estimate for engines fed by independent tanks.

The controller is designed for short-range ballistic flights. Higher apices and more distant targets consume more of the braking and lateral correction budget. When the reserve is reached, the state machine prioritizes braking. The CSV records why the controller cut thrust early or skipped a correction.

## Technical roadmap

v0.2.0 and v0.2.1 use PID control. The later controllers are planned experiments.

| Version | Scope | How it will be evaluated |
| --- | --- | --- |
| **v0.2.0 · Precision landing** | Combine vertical PID with predicted impact correction and horizontal control. | Land on the VAB roof in KSP and log alignment and final descent. |
| **v0.2.1 · Smooth approach (current)** | Carry the vertical speed reference across alignment, limit downward acceleration and blend feedforward. | Compare time at zero throttle, touchdown speeds and horizontal error across flights. |
| **Planned · Larger booster and lateral LQR** | Build a larger first stage sized to carry a future upper stage. Retune and record the PID baseline on that booster, then use a linear quadratic regulator (LQR) for terminal lateral position and velocity feedback. Keep the vertical PID and existing actuator limits for this comparison. | Use the same vehicle and landing scenarios to compare settling time, overshoot, and lateral thrust demand. |
| **Planned · Constrained MPC** | Use model predictive control (MPC) to coordinate lateral correction and vertical braking over a rolling horizon, with explicit limits on available thrust and commanded tilt. Use the baseline controller if the solver cannot return a usable command in time. | Compare landings near the thrust and tilt limits, and record tracking error, constraint violations, solver time, and fallback use. |
| **Planned · G-FOLD-inspired guidance** | Plan a powered-descent reference trajectory with propellant consumption as an objective. Pass it to a feedback controller for tracking. | Compare propellant use and touchdown results with the same vehicle, initial state, and tracking controller to isolate the change in guidance. |

**Shared flight tests.** Starting with the larger booster, use the same booster for the controller comparisons. Repeat return-to-pad and VAB rooftop missions from comparable starting conditions. Record landing error, vertical and horizontal touchdown speeds, alignment time, throttle changes, and propellant used. Keep offline simulation and KSP results separate when comparing runs.

**Two-stage milestone.** Develop and test upper-stage orbital insertion independently. Once the upper stage can reach its target orbit consistently and the first stage can recover repeatably, integrate stage separation, the control handoff, and first-stage recovery in one KSP mission.

## Telemetry and replay

### In-game vectors

Enable `--draw-vectors` to draw lines in the KSP flight view. A separate drawing loop targets 60 Hz for position and velocity and uses the latest direction and impact prediction from the 20 Hz control loop. KSP frame rate and kRPC latency can limit the visible refresh rate.

| Color | Meaning |
| --- | --- |
| Green | Actual velocity direction. The length represents one second of travel at the current speed, capped at 250 m. |
| Blue | Commanded autopilot direction. The line is 50 m long. |
| Orange | Straight line from the rocket to the unpowered impact prediction. The endpoint is drawn about 1 m above the target plane. |

The interface removes the lines it created when the run ends.

![kRPC velocity, commanded direction, and predicted touchdown vectors over the VAB in KSP](docs/images/vector.jpg)

*Live kRPC vectors during the approach to the VAB.*

### Common CSV fields

| Field | Meaning |
| --- | --- |
| `ut_s`, `dt_s` | KSP universal time and the interval between consecutive samples, in seconds. |
| `phase`, `phase_reason`, `plan_status` | Active phase, reason for the state machine's decision, and guidance status. The status during low-altitude alignment is `align_above_target`. |
| `target_east_m`, `target_north_m` | Actual horizontal position relative to the target. The Euclidean distance from the origin is the current horizontal error. |
| `target_leg_height_m`, `target_up_speed_mps` | Height of the landing feet above the target plane and vertical speed of the center of mass. Upward is positive. |
| `predicted_impact_east_m`, `predicted_impact_north_m` | East and north coordinates of the unpowered impact prediction relative to the target. |
| `plan_braking_margin_m`, `plan_feasible` | Height of the feet above the target plane minus estimated braking distance, and whether both the height and propellant estimates meet the braking requirements. |
| `main_propellant_mass_kg`, `available_resource_mass_kg` | Usable main-engine propellant at the configured mixture ratio and total resources aboard the vessel, respectively. |
| `actuator_throttle`, `actuator_horizontal_limited` | Throttle command from zero to one and whether lateral thrust is limited. |
| `actuator_commanded_vertical_thrust_n`, `actuator_actual_vertical_thrust_n` | Commanded upward thrust after limiting and measured upward thrust. The measured value is sampled before the command on that row is sent. |
| `body_position_x_m`, `body_position_y_m`, `body_position_z_m` | Center-of-mass position in the body-fixed reference frame for 3D replay. |

The terminal reports two separate landing results. A **soft landing** requires a vertical speed of at most `2.5 m/s`, horizontal speed of at most `2.0 m/s`, and tilt of at most `10°` by default. An **on-target landing** is within the horizontal distance set by `--landing-radius-m`. The program exits with `0` when both conditions are met, `2` when the flight ends with either condition unmet, and `1` when an error stops the run.

### Generate an offline HTML replay

```powershell
uv run --locked -m landing.replay logs/return_to_pad.csv -o logs/return_to_pad.html
```

Omit `-o` to write a report next to the CSV with the same base name and an `.html` extension. The file embeds Plotly and opens offline in a browser. Drag the time slider or select a sample on the trajectory or charts to inspect the position, phase, and braking margin together. Older logs that only record altitude display a vertical trajectory. The repository's [`landing/replay.html`](landing/replay.html) is the source template for generated reports.

The replay opens in presentation mode. Add `--analysis` to open the 3D trajectory and charts first. Use **选择 CSV** to load multiple local logs. You can also sync local footage with the log and export the combined view as MP4 in a compatible browser.

![Offline flight replay showing the 3D flight path, vertical speed, thrust, and braking margin](docs/images/replay.jpg)

*Replay of the VAB test flight. The time slider links the 3D trajectory to the telemetry plots.*

## Code structure

```mermaid
flowchart TD
    Entry["__main__.py · CLI"] --> Runtime["runtime.py · Control loop"]
    Backend["krpc_interface.py / simulator.py"] -->|Telemetry| Runtime
    Runtime --> Guidance["guidance.py · Prediction and guidance"]
    Guidance --> Model["model.py · Physics model"]
    Guidance --> State["state_machine.py · Phase selection"]
    State -->|Phase decision| Runtime
    Runtime --> Controller["controller.py · Thrust demand"]
    Controller --> Actuator["actuator.py · Limits and commands"]
    Actuator -->|Throttle, attitude, legs, RCS| Backend
    Runtime --> Recorder["recorder.py · Flight log"]
    Recorder --> CSV["CSV"]
    CSV --> Replay["replay.py + replay.html"]
```

| File | Responsibility |
| --- | --- |
| [`landing/__main__.py`](landing/__main__.py) | Validate command-line arguments and select the KSP or simulator interface. |
| [`landing/runtime.py`](landing/runtime.py) | Coordinate sampling, prediction, phase decisions, actuation, and logging. Summarize the touchdown result. |
| [`landing/types.py`](landing/types.py) | Define shared telemetry, guidance, control, feedback, and phase types. |
| [`landing/model.py`](landing/model.py) | Vector math, reference-frame conversions, gravity and drag, unpowered trajectory prediction, and braking distance estimation. |
| [`landing/guidance.py`](landing/guidance.py) | Convert predictions into velocity targets, feedforward braking acceleration, and propellant budgets. |
| [`landing/state_machine.py`](landing/state_machine.py) | Select the phase and decide when to correct, align at low altitude, and shut down. |
| [`landing/controller.py`](landing/controller.py) | Compute thrust demand during ascent, correction burns, and landing. |
| [`landing/actuator.py`](landing/actuator.py) | Convert thrust demand to attitude and throttle commands and manage staging, landing legs, and RCS. |
| [`landing/krpc_interface.py`](landing/krpc_interface.py) | Read KSP telemetry and usable propellant, send commands, and manage in-game lines. |
| [`landing/simulation/simulator.py`](landing/simulation/simulator.py) | Run the offline simulator with flat terrain, a simplified atmosphere, and fixed time steps. |
| [`landing/recorder.py`](landing/recorder.py), [`landing/replay.py`](landing/replay.py) | Record CSV logs and generate interactive replay reports. |
| [`tests/`](tests/) | Test offline flights, kRPC interface behavior, and replay coordinate conversion. |

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| kRPC connection refused or handshake failed | Load a save, check that the TCP/IP server is listening, and verify `--address` and `--rpc-port`. Check the client version in [`requirements.txt`](requirements.txt) and make sure the game plugin supports the same protocol. |
| No engines found or insufficient thrust | Check the active vessel, part tags, next stage, and thrust-to-weight ratio. |
| The log shows `landing_fuel_reserve` or `skip_correction` | Compare `main_propellant_mass_kg` with `landing_fuel_budget_kg` and check the predicted impact. The first reason indicates that ascent reached the reserve. The second can mean the prediction is already within the target radius, the propellant is insufficient, or there is no valid prediction. |
| Throttle varies during landing | Compare `target_up_speed_mps`, `plan_target_vertical_speed_mps`, and `actuator_throttle`. Landing throttle tracks the target descent speed. |
| Invalid telemetry or game time stopped advancing | Check for pause, time warp, or a change of active vessel. See the CSV fields `error` and `invalid_reason`. |
| The replay shows a vertical line | Check whether the CSV contains 3D positions. Enable `--record-trajectory` for new KSP flights. |

## Development and dependency updates

```powershell
uv run --locked -m unittest discover -s tests -v
```

The optional MP4 export test requires Chrome and generates its own sample log and video.

```powershell
uv run --locked --with playwright --with imageio-ffmpeg tests/replay_export_smoke.py
```

To update the Python kRPC client, sync the dependency and check the locked version.

```powershell
uv sync --upgrade-package krpc
uv tree --locked
uv export --locked --no-emit-project --no-header -o requirements.txt
```

Install the game plugin from the corresponding kRPC release. [uv dependency updates](https://docs.astral.sh/uv/concepts/projects/sync/#upgrading-locked-package-versions) · [kRPC releases](https://github.com/krpc/krpc/releases)

Run from the repository root to keep default logs and replays in `logs/`. Keep the replay templates, scripts, styles and `vendor/` dependencies and licenses in `landing/`.
