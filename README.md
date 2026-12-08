## Quick start

### Prerequisites

- **Workbench and simulation.** 64-bit Windows, Git, and an activated MATLAB installation (**MATLAB R2025b** is the tested release).
- **PolyFly baseline.** For offline planning, install MATLAB Optimization Toolbox and run `.\tools\Setup-PolyFlyCasadi.ps1` once to download and verify CasADi 3.7.2. The PolyFly test launcher runs this setup automatically.
- **Spartan closed-loop flight.** Python 3.12 (`runtime/spartan/venv`) and access to the three Spartan policy checkpoint archives (`camera_dr_3ms_bundle.tar.gz`, `vmhi_camera_dr_bundle.tar.gz`, `vvhi_camera_dr_bundle.tar.gz`), placed under `runtime/spartan/checkpoints/` and exported into `runtime/spartan/`. Checkpoint files are not included in Git (`runtime/` is ignored by Git); all model, export, and runtime code is included in the repository.
- **RViz visualization (optional).** WSL 2 with Ubuntu 20.04, WSLg, default NAT networking, and ROS Noetic with RViz. Follow the [one-time ROS setup](doc/polyfly-troubleshooting.md#one-time-ros-setup). `.\start-polyfly.cmd` and `.\start-spartan-handoff.cmd` use MATLAB ROS Toolbox when installed and automatically bridge to the same WSL RViz session via `spartan_rviz` otherwise.

### Clone and set up Spartan

Clone the `users/edison/spartan` branch in PowerShell.

```powershell
git clone --branch users/edison/spartan https://github.com/arplaboratory/RotorTM.git
cd RotorTM
```

> [!NOTE]
> The Spartan policy checkpoint files are **not** stored in Git. You need access to the three checkpoint archives (`camera_dr_3ms_bundle.tar.gz`, `vmhi_camera_dr_bundle.tar.gz`, and `vvhi_camera_dr_bundle.tar.gz`) before running the export step below.

Place the three Spartan checkpoint archives in `.\runtime\spartan\checkpoints`. Next, create the Python 3.12 virtual environment and export all three models (`3`, `4`, and `6` m/s) into `.\runtime\spartan`:

```powershell
$spartan = '.\runtime\spartan'
py -3.12 -m venv "$spartan\venv"
$python = "$spartan\venv\Scripts\python.exe"
& $python -m pip install torch==2.6.0 --index-url https://download.pytorch.org/whl/cpu
& $python -m pip install onnx==1.17.0 onnxruntime numpy pyyaml pandas scipy casadi opencv-python-headless
foreach ($speed in 3, 4, 6) {
    $modelDir = if ($speed -eq 3) { 'model' } else { "model-${speed}ms" }
    & $python -B tools/export_spartan.py .\runtime\spartan\checkpoints (Join-Path $spartan $modelDir) --speed $speed
    if ($LASTEXITCODE) { throw "Spartan export failed for the $speed m/s model" }
}
```

Each export writes `policy.onnx`, `norm_stats.yaml`, and `parity.json` under `runtime\spartan\{model,model-4ms,model-6ms}` and checks that ONNX Runtime matches the original PyTorch checkpoint within `1e-5`.

For local TensorRT verification, use a separate CUDA-enabled PyTorch + TensorRT Python environment, pass `--tensorrt` to `tools/export_spartan.py` with a separate output directory, and keep `.\runtime\spartan\venv` on the CPU environment above.

### Launch

Open the Workbench and RViz together after completing the ROS setup:

```powershell
.\start-polyfly.cmd
```

For local planning and simulation without RViz, run the MATLAB-only launcher:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFly.ps1
```

If the launcher cannot find MATLAB, append `-MatlabExe "C:\path\to\matlab.exe"` to the launch command.

### Spartan demos

- **8 m forest run.** The default 3 m/s checkpoint uses live depth to navigate around three obstacles toward the fixed payload goal `(8, 0, 0.389)` m. RViz shows the depth view, the predicted horizon, and the measured payload path. Launch `.\start-polyfly.cmd` and apply the [Forest preset](#presets-to-try) to reproduce the scene.
- **16 m handoff run.** Demonstrates the handoff's prescribed two-stage ascent: the quadrotor climbs `0.50` m, climbs another `0.45` m over `2` s, and hovers at `0.95` m before RotorTM dynamics and Spartan navigation begin. The default 3 m/s checkpoint then uses live depth to navigate around one obstacle toward the fixed payload goal `(16, 0, 0.389)` m.

To reproduce the 16 m handoff run, launch the preset with RViz and click **Run Spartan** when the Workbench opens:

```powershell
.\start-spartan-handoff.cmd
```

For the same preset in MATLAB without RViz, run:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFly.ps1 -SpartanHandoff
```

## Workbench

![RotorTM PolyFly and Spartan Workbench showing the Trajectory tab, 3D plot after Run Spartan, and status log](doc/polyfly-workbench.png)

### Trajectory tab

| Control | Description |
| --- | --- |
| **Baseline task** | Selects **Direct goal** (default), **Circle**, or **Min Derivative** for PolyFly and the nominal preview. |
| **Payload goal [x y z] m** | Fixed world-frame target for Spartan and the **Direct goal** baseline (default `8 0 0.389`). Enter `x > 0` and `z > 0.05` m. The baseline also checks the Environment position bounds and allows up to `0.05` m of terminal error per axis. |
| **Takeoff height [m]** | Quadrotor hover altitude above the `z = 0` floor for Spartan and the **Direct goal** and **Min Derivative** baselines (min `0.651` m, default `0.95` m). The payload sits `0.561` m below (`0.389` m by default). The 16 m handoff preset locks the hover height at `0.95` m. |
| **Circle radius / period / cruise time** | Positive radius (`0.6` m), period (`20` s), and cruise duration (`16` s) for **Circle** mode. |
| **Circle height [m]** | Relative vertical climb of the payload from `(0, 0, 0)` before cruising the circle at constant `z` (default `0`). |
| **Min Derivative waypoints [x y z] m** | Soft path waypoints relative to the end of the vertical climb (`Min Derivative` only). The first row must be `0 0 0`, and consecutive rows must differ. |
| **Add waypoint / Delete last row** | Appends a `+0.5 m` x-step row or removes the last waypoint row (keeping at least two rows). |
| **Replanning policy** | Locked to **Always PolyFly**. |
| **Min. intervals (N)** | Minimum time intervals for PolyFly (`N` intervals, `N+1` state nodes, default `80`). The adapter may increase `N` for longer goals or routes. |
| **PF speed / acceleration / jerk** | PolyFly velocity (`0.6` m/s, must be `> 0` in Direct goal), acceleration (`0.4` m/s^2), and jerk (`0.8` m/s^3) limits. |
| **Safety margin [m]** | Required clearance outside the full payload, cable, and quadrotor collision envelope on every obstacle face (default `0.2` m). |
| **A\* grid [m]** | XY grid resolution used by A* initialization (default `0.1` m). Smaller cells resolve narrow corridors at higher search cost without shrinking collision margins. |

### Environment tab

| Control | Description |
| --- | --- |
| **Environment** | Selects **None**, **Single obstacle** (default), or **Forest**. |
| **Generate / reset scene** | Resets the obstacle table for the active **Environment** mode. Required after editing Forest settings and before manual obstacle edits. |
| **Forest seed / count / XY size / spacing** | Reproducible random obstacle generator controls (**Forest** mode only): `seed = 42`, `count = 3`, `min/max XY = 0.2/0.35` m, `spacing = 0.15` m. |
| **Obstacles table (`cx cy cz sx sy sz`)** | Center coordinates and positive full dimensions in metres. Default **Single obstacle** is `[3.5 -0.48 0.6 0.35 0.75 1.2]` for **Direct goal** and `[1 0 0 0.2 2 3]` for **Circle** / **Min Derivative**. |
| **Add obstacle / Delete last row** | Adds a default box row or removes the last row from the obstacle table. |
| **Place obstacle on nominal path** | Places a blocking obstacle along the nominal **Circle** or **Min Derivative** path (disabled in **Direct goal**). |
| **PolyFly position bounds [m]** | Editable `min [m]` / `max [m]` workspace limits for `x`, `y`, `z`. Defaults are `[-5 18; -5 5; 0 0.75]` in **Direct goal** and `[-5 5; -5 5; 0 0.75]` in **Circle** / **Min Derivative**. Each mode keeps its own edited bounds when switching, and planning never expands them automatically. |

### System tab

| Control | Description |
| --- | --- |
| **Payload mass [kg]** | Configurable point-mass payload (default `0.07` kg). The quadrotor mass is fixed at `0.25` kg. |
| **Cable length [m]** | Displayed at `0.561` m and locked to match the trained Spartan checkpoints. |
| **Publish ROS / RViz** | Enables ROS/RViz publishing for the baseline scene, live depth stream, and paths (automatically checked by both `.cmd` launchers). |
| **Play in real time** | Paces simulation visualization to wall-clock time. Uncheck for faster local runs. |
| **Spartan model** | Selects the ONNX checkpoint and its horizontal reference speed limit: `camera_dr_3ms (3 m/s)` (default), `vmhi_camera_dr (4 m/s)`, or `vvhi_camera_dr (6 m/s)`. |
| **Spartan tracking step** | Selects which horizon step the geometric controller tracks. Step 3 is the default (`0.3 s` ahead). Steps 1–10 cover `0.1–1.0 s`. |

### Actions, plot, and log

| Item | Description |
| --- | --- |
| **Preview nominal path** | Checks the selected baseline task against obstacles and **Safety margin [m]**. Turns blocked guides amber in the plot. |
| **Plan PolyFly baseline** | Computes and verifies an optional offline reference using CasADi/IPOPT. A baseline with the same start, goal, and scene can be overlaid on the Spartan run for comparison. |
| **Run Spartan** | Runs directly from the selected scene, takeoff height, and fixed payload goal. After climbing to hover it replans at `10 Hz` from the live depth and measured state. |
| **Top / 3D view** | Toggles the plot axes between 2D XY top view and 3D view. |
| **Plot colors** | **Gray dashed**: input guide (**Amber dashed**: blocked in Preview); **Purple**: PolyFly baseline; **Green**: latest Spartan prediction; **Red**: actual payload track (plus live quadrotor, cable, and payload markers). |
| **Status log** | Reports clearance results, A*/IPOPT timing and diagnostics, endpoint offset, Spartan speed/error/clearance summary, and the output directory path. |

### Presets to try

Start from defaults unless listed below. Select **Environment** before editing obstacle rows; for **Forest**, click **Generate / reset scene** after changing generator parameters and before manual edits. Click **Run Spartan** to fly. Use **Preview nominal path** and **Plan PolyFly baseline** to inspect and compute an offline comparison.

| Trajectory / environment | Settings and expected behavior |
| --- | --- |
| **Direct goal / Single obstacle** *(default)* | Goal `8 0 0.389`, Takeoff height `0.95`, obstacle `3.5 -0.48 0.6 0.35 0.75 1.2`, Spartan `3 m/s`. Preview marks the straight guide amber; Plan builds a collision-free baseline; Spartan navigates past the obstacle using live depth. |
| **Direct goal / None** | Set Environment to **None** and Goal to `16 0 0.389` (`3 m/s`) to match the standard 3 m/s start and target, or try `14 0 0.389` (`4 m/s`) and `15 0 0.389` (`6 m/s`). |
| **Direct goal / Forest** | Goal `8 0 0.389`, Environment **Forest** (`seed = 42`, `count = 3`, `0.2–0.35` m, `spacing = 0.15` m). Click **Generate / reset scene**, then **Run Spartan**. The 3 m/s checkpoint passed the sampled collision check in this preset. |
| **Circle / Single obstacle** | Radius `0.6`, period `20`, cruise time `16`, Circle height `0`, obstacle `-0.6 0 0 0.2 2 3`, and **x min** `-2` (or radius `1.2`, period `16`, cruise `14`, Circle height `0.15`, obstacle `-1.2 1.2 0.45 0.19 0.24 0.9`). Preview reports a conflict and Plan computes an obstacle-aware Circle baseline. |
| **Min Derivative / Single obstacle** | Takeoff height `0.95` (or `0.99`), waypoints `[0 0 0; 0.5 0 0.15; 2.5 0 0]` (or `[0 0 0; 1 0 0.08; 2 0.3 0.08; 3.2 0.7 0.12]` with obstacle `1.6 0.15 0.45 0.20 0.25 0.9`). **Plan PolyFly baseline** generates a detour for this waypoint task. |

Each **Run Spartan** flight writes `summary.json` and `history.mat` under `runtime/spartan/runs/<timestamp>_workbench/`. The history stores normalized policy inputs, decoded horizons, controller references, measured states, and sampled clearances for the payload, cable, and quadrotor. A displayed PolyFly baseline is saved when supplied. For the 16 m handoff preset, `history.mat` also saves the prescribed ascent samples as `handoffAscent`.

### Spartan policy execution

**Takeoff height [m]** sets the hover altitude at which Spartan starts. The standard Workbench flight starts with a taut cable and simulates the vertical climb. The 16 m handoff preset prescribes the ascent and starts the closed-loop dynamics at hover so the camera sees the floor from the handoff height. The handoff checkpoints expect the initial goal in the forward `+x` direction. Their state and predictions use world coordinates.

RotorTM runs Spartan at `10 Hz`. Every `0.1 s`, Spartan uses the latest measured state, preprocessed `64 × 64` depth image, and relative position of the fixed payload goal to generate a new 10-step horizon at `0.1 s` spacing. PolyFly, Circle, and Min Derivative are available as optional offline comparisons. The existing RotorTM geometric controller tracks a configurable segment of the predicted horizon using the checkpoint's speed and acceleration limits. It takes yaw directly from the fifth predicted quaternion (`0.5 s`), holds it for one policy tick, and uses the `0.065` yaw damping gain. The handoff altitude ramp runs for `1 s` in the 3 m/s profile and `2 s` in the 4 and 6 m/s profiles. The controller adapter limits speed and uses position feedback to the same fixed goal within the terminal braking region. Within `0.5 m` of the target and at or below `0.60 m/s`, the controller switches to holding the exact payload goal. The green line shows the latest decoded prediction through this handoff. The simulator reports `goal_reached` after the measured payload stays within `0.10 m` of the goal and at or below `0.10 m/s` for `0.50 s`.

### Live depth camera and RViz

With **Publish ROS / RViz** enabled, **Depth Camera** renders a `480 × 270` pinhole view with the handoff camera's nominal `87°` horizontal field of view. The simulated camera is mounted `0.10` m ahead of and `0.05` m below the quadrotor center and follows its attitude. The Spartan floor sits at `z = 0` m. [D455 specifications](https://www.realsenseai.com/compare-depth-cameras/)

In the Workbench (`run_spartan_demo`), the camera renders at `20 Hz` of simulation time and supplies the latest frame to the policy every `0.1 s`. Metric optical depth (`0.10–6.0` m, `32FC1`) is published on `/polyfly/depth/image`, intrinsics on `/polyfly/depth/camera_info`, and `polyfly_depth_optical_frame` on `/tf`. RViz displays the `0.10–3.0` m preview palette (dark pixels for invalid returns) and publishes `/polyfly/depth/preview` (`rgb8`), alongside `/system/marker`, `/polyfly/reference` (purple), `/spartan/reference` (green), and `/payload/path` (red). The Workbench waits for RViz to paint the initial stationary preview and pauses `2.5` s before starting the flight.

## Common issues

| Symptom or Error ID | Cause and action |
| --- | --- |
| `Spartan:PythonEnvironment` or `Spartan:ModelFiles` | Missing `runtime/spartan/venv` or exported `policy.onnx` / `norm_stats.yaml` under `runtime/spartan/model*`. Place the three `*.tar.gz` checkpoint archives under `runtime/spartan/checkpoints/` and run the setup commands in [Clone and set up Spartan](#clone-and-set-up-spartan). |
| `Spartan:InferenceWorker` or `Spartan:NonfiniteInference` | The Python ONNX worker exited or received invalid data. Check the MATLAB launch terminal for Python errors, verify `onnxruntime` and `opencv-python-headless` in `runtime/spartan/venv`, and do not point MATLAB at a TensorRT-only Python environment. |
| `Spartan:Goal` | **Payload goal [x y z] m** needs a finite world-frame position ahead of the initial camera, with `x > 0` and `z > 0.05` m. The default is `8 0 0.389`. |
| `PolyFly:GoalBounds` or `PolyFly:GoalSpeed` | The direct goal is outside **PolyFly position bounds [m]** (`x max = 18` m by default) or **PF speed [m/s]** is `0`. Adjust the Environment bounds or set a positive speed. |
| `Spartan:TakeoffHeight` or `Spartan:TakeoffClearance` | For **Preview nominal path** and **Plan PolyFly baseline**, `Takeoff height [m]` (`>= 0.651` m) puts `Takeoff height - 0.561` outside Environment `z` bounds (max `1.311` m under default `z max = 0.75` m). `Spartan:TakeoffClearance` triggers when an obstacle (+ margin) blocks the vertical takeoff above `(0, 0)`. |
| `PolyFly:BlockedEndpoint`, `PolyFly:NoPath`, or `PolyFly:SolverFailed` | Start/goal (+ safety margin) overlaps an obstacle, Environment bounds are too tight, **A\* grid [m]** is too coarse for a narrow corridor, or **Min. intervals (N)** / motion limits are too restrictive for IPOPT. |
| `PolyFly:DepthViewTimeout`, `Spartan:RVizCamera`, or `Spartan:RVizSession` | Keep RViz open and visible. Both `.cmd` launchers start the WSL RViz session, which also supports the bridge for installations without ROS Toolbox. Allow MATLAB/WSL traffic through Windows Firewall, confirm WSL 2 `Ubuntu-20.04` + ROS setup succeeded, and keep the repo on a Windows drive visible to WSL (`/mnt/<drive>/...`). |
| `Spartan:FlightFailed` | Spartan collided, timed out, or failed endpoint/speed checks. Check `summary.json` under `runtime/spartan/runs/`. Note `4 m/s` and `6 m/s` checkpoints have lower training success rates (`78.3%`, `71.7%` vs `85%` at `3 m/s`). |
| `PolyFly:ReplayFormat` under `-Action Replay` | `Start-PolyFly.ps1 -Action Replay` (`replay_polyfly`) only supports legacy PolyFly `history.mat` files containing `setup` (from `results/polyfly_interactive/gui_runs/`), not Spartan runs saved under `runtime/spartan/runs/`. |

See [doc/polyfly-troubleshooting.md](doc/polyfly-troubleshooting.md) for WSL/ROS installation steps, replay commands, and the full list of error identifiers.

## Regression tests

Run the PolyFly regression suite (planner, GUI, Circle guidance, depth camera, and recovery):

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFly.ps1 -Action Test
```

With MATLAB R2025b open at the repository root, run the Spartan verification checks and CLI demos after exporting the checkpoints (`verify_spartan_workbench` and `verify_polyfly` also require MATLAB Optimization Toolbox and the CasADi setup from `.\tools\Setup-PolyFlyCasadi.ps1`):

```matlab
addpath('tests');
verify_spartan;
verify_spartan_model_test;
verify_spartan_workbench;
empty = run_spartan_demo('Scene', 'empty');
obstacle = run_spartan_demo('Scene', 'obstacle');
assert(empty.passed && obstacle.passed);
```

CLI `run_spartan_demo` runs save `summary.json` and `history.mat` under `runtime/spartan/runs/` (`ModelDir`, `PythonExe`, and `OutputDir` override the defaults). Set `TrackingStep` to compare horizon samples in MATLAB.

## Credits

This integration uses [RotorTM's MATLAB simulator](https://github.com/arplaboratory/RotorTM/tree/MATLAB) and a MATLAB adaptation of the [PolyFly planner and scene configuration](https://github.com/arplaboratory/polyfly_ral/tree/fd89bf90c542a38a5673a8da722c5d0c7bb511ab). For research use, cite [RotorTM](https://doi.org/10.1109/TRO.2023.3336320) and [PolyFly](https://arxiv.org/abs/2510.15226). RotorTM's license is in [LICENSE](LICENSE).
