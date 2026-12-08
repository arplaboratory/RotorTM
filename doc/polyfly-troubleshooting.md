# PolyFly and Spartan setup and troubleshooting

## One-time ROS setup

### Set up Ubuntu in WSL

RViz uses WSLg on Windows 11 or Windows 10 build 19044 or later. Use WSL 2 with its default NAT networking. If WSL is missing, run `wsl --install --no-distribution` in an administrator PowerShell and restart Windows if prompted. [Microsoft WSLg requirements](https://learn.microsoft.com/en-us/windows/wsl/tutorials/gui-apps)

If Ubuntu 20.04 is missing, update WSL and check the online list.

```powershell
wsl --update
wsl --list --online
```

If `Ubuntu-20.04` appears in the list, run `wsl --install -d Ubuntu-20.04`.

If `Ubuntu-20.04` is still missing from the online list after the update, install the official Ubuntu 20.04 x64 package from the [Microsoft manual installation guide](https://learn.microsoft.com/en-us/windows/wsl/install-manual#downloading-distributions).

Launch the distribution once with `wsl -d Ubuntu-20.04`. Create the Ubuntu user and password when prompted, then type `exit` to return to PowerShell. Run `wsl -l -v` to confirm `Ubuntu-20.04` is registered as version 2. If it shows version 1, run `wsl --set-version Ubuntu-20.04 2`.

### Install ROS Noetic and RViz

Open PowerShell at the cloned repository root. The setup script installs ROS Noetic, RViz, TF2, and `python3-numpy` in Ubuntu. If asked for a `sudo` password, use the Ubuntu user's password.

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFlyROS.ps1 -Mode Setup
```

### Configure MATLAB ROS Toolbox (optional)

`.\start-polyfly.cmd` and `.\start-spartan-handoff.cmd` work with or without MATLAB ROS Toolbox. When ROS Toolbox is not installed, the Workbench bridges scene markers, baselines, Spartan paths, TF transforms, and depth images to WSL RViz via `spartan_rviz`.

If you want MATLAB to publish directly via ROS Toolbox (also required for `replay_polyfly`), install ROS Toolbox in Windows MATLAB R2025b with 64-bit Windows Python 3.9 or 3.10. In MATLAB, open **Home > Preferences > ROS Toolbox**, open **ROS Toolbox Preferences**, select the Windows `python.exe`, and click **Recreate Python Environment**. [MathWorks R2025b ROS Toolbox setup](https://www.mathworks.com/help/releases/R2025b/ros/gs/ros-system-requirements.html)

## Open the Workbench and RViz

From the repository root, run one command in PowerShell:

```powershell
.\start-polyfly.cmd
```

The launcher starts a ROS master and RViz in WSL and checks **Publish ROS / RViz** in the Workbench. Click **Run Spartan** to view the vehicle, cable, payload, obstacles, the latest Spartan prediction, the actual path, and Depth Camera panel in RViz. Use **Plan PolyFly baseline** to add an offline comparison for the same scene and goal. Close MATLAB to stop the ROS master and RViz started by this command.

To open the Workbench without RViz, run:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFly.ps1
```

## Replay a saved flight

`Start-PolyFly.ps1 -Action Replay` (`replay_polyfly.m`) uses ROS Toolbox and expects a legacy PolyFly `history.mat` containing `setup` (for example under `results/polyfly_interactive/gui_runs/`). Spartan Workbench runs write `history.mat` under `runtime/spartan/runs/` without a `setup` field and cannot be replayed directly with `replay_polyfly`.

For a compatible legacy `history.mat`, close the Workbench MATLAB session and launch a ROS master and RViz in two PowerShell terminals at the repository root:

```powershell
# Terminal 1
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFlyROS.ps1 -Mode Master
```

```powershell
# Terminal 2
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFlyROS.ps1 -Mode RViz
```

In a third terminal, select the saved `history.mat` file and replay:

```powershell
$history = Get-ChildItem .\results\polyfly_interactive\gui_runs -Recurse -Filter history.mat |
    Sort-Object LastWriteTime -Descending |
    Select-Object -First 1
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFly.ps1 -Action Replay -HistoryFile $history.FullName
```

Stop the two ROS terminals with **Ctrl+C** when finished.

## Installation and connection

| Symptom or Error ID | Cause and action |
| --- | --- |
| MATLAB executable is missing | Install and activate 64-bit R2025b. Add MATLAB to `PATH` or pass the full `matlab.exe` path with `-MatlabExe`. |
| Missing license, `quadprog`, or an Optimization Toolbox function | Check the installation and license for Optimization Toolbox in the R2025b instance that launched the Workbench. |
| `PolyFly:MissingCasadi`, `PolyFly:CasadiVersion`, or CasADi/MEX load error | Use the Windows 64-bit CasADi 3.7.2 package. Run `.\tools\Setup-PolyFlyCasadi.ps1` from PowerShell. If extraction was interrupted, remove only the extracted CasADi directory under `runtime/casadi` and rerun setup. Check that MATLAB resolves `casadi.CasadiMeta` from this installation. |
| Download or checksum failure | Ensure the Windows machine can download release assets from GitHub. Run setup again to fetch and verify the pinned archive. |
| WSL distribution or ROS Noetic is missing | Confirm `Ubuntu-20.04` is listed as WSL 2 (`wsl -l -v`) and run `Start-PolyFlyROS.ps1 -Mode Setup`. For APT setup errors, inspect Ubuntu package sources and the ROS archive key. ROS Noetic is the ROS 1 release used by this integration. |
| ROS master configuration is missing, or port `11311` is in use | For replay or a manually managed ROS session, start Master in the same clone. If port `11311` is occupied, stop the old master before starting a new one. `.\start-polyfly.cmd` (`-WithRViz`) picks a free ephemeral port automatically. |
| MATLAB cannot connect, or RViz opens without markers | If using ROS Toolbox, check the ROS Toolbox Python configuration and allow MATLAB's ROS connections through Windows Firewall on the WSL network. Keep the launcher running (or keep the Master terminal open for manual sessions). Rerun `.\start-polyfly.cmd` after restarting WSL. Verify the fixed frame is `simulator` and marker/path displays are enabled. Uncheck **Publish ROS / RViz** on the **System** tab to isolate a ROS issue from the MATLAB simulation. |
| `Spartan:RVizSession`, `Spartan:RVizPath`, or `Spartan:RVizBridge` | Without MATLAB ROS Toolbox, RViz publishing requires launching via `.\start-polyfly.cmd` or `.\start-spartan-handoff.cmd` (so `ROTORTM_MASTER_URI` is set) and keeping the repository on a Windows drive letter visible to WSL (`/mnt/<drive>/...`). Check that `Ubuntu-20.04` and `/opt/ros/noetic` are installed and inspect the error message from `spartan_rviz`. |
| `PolyFly:DepthViewTimeout` or `Spartan:RVizCamera` | RViz did not render and acknowledge the initial stationary depth frame before timeout. Keep the RViz window open and visible (not closed or stalled by WSLg), confirm the **Depth Camera** panel is present in `launch/polyfly.rviz`, and try **Run Spartan** again. |
| RViz reports an older mesh format or `_missing_material_` | These warnings come from RotorTM's upstream Hummingbird mesh and may affect model appearance. Check the **Aircraft and payload** display status and files under `mesh/`. Vehicle poses and path messages publish independently of mesh rendering. |
| Automatic ROS or RViz startup fails | Complete the one-time ROS setup and verify WSLg works for GUI apps. Inspect the `ros.log` and `ros.err` files reported by the launcher under `runtime/ros_sessions/`. |
| `PolyFly:ReplayFormat`, `PolyFly:ReplayFile`, or `PolyFly:ReplayScenario` | `replay_polyfly` requires an existing legacy point-mass `history.mat` containing `setup`, `times`, `data`, and `desired`. Spartan runs under `runtime/spartan/runs/` do not write `setup`. A failed run may write only `summary.json`. |

## Spartan setup and runtime

| Symptom or Error ID | Cause and action |
| --- | --- |
| `Spartan:PythonEnvironment` | Missing `runtime/spartan/venv/Scripts/python.exe`. Create the Python 3.12 virtual environment and install the CPU dependencies listed in [README.md](../README.md#clone-and-set-up-spartan). |
| `Spartan:ModelFiles` | Missing `policy.onnx` or `norm_stats.yaml` in `runtime/spartan/model` (`3` m/s), `model-4ms` (`4` m/s), or `model-6ms` (`6` m/s). Place the three Spartan `*.tar.gz` checkpoint archives (requires policy checkpoint access; not included in Git) under `runtime/spartan/checkpoints/` and run `tools/export_spartan.py` for all three speeds (`3`, `4`, `6`). |
| `Spartan:InferenceWorker` or `Spartan:NonfiniteInference` | The Python ONNX inference process (`tools/spartan_runtime.py`) closed unexpectedly or produced nonfinite data. Check the terminal that launched MATLAB for Python stderr tracebacks, verify `onnxruntime`, `opencv-python-headless`, `numpy`, and `pyyaml` in `runtime/spartan/venv`, and ensure MATLAB is not pointed at a TensorRT-only environment. |
| TensorRT vs CPU environment conflict | Keep MATLAB pointed at `runtime/spartan/venv`. Use a separate CUDA/TensorRT Python environment and separate output directory if running `--tensorrt` export verification. |
| `Spartan:SpeedProfile` | Only `3`, `4`, and `6` m/s profiles defined in `tools/spartan_profiles.json` are supported. |
| `Spartan:TestTimeout` or `Spartan:TestRun` | `verify_spartan_model_test` (`spartan_fixed_input`) runs `tools/export_spartan.py --verify-only` against the exported `runtime/spartan/model*` directories. Verify all three models were exported and the Python process completes within 60 s. |

## Inputs, planning and simulation

| Symptom or Error ID | Cause and action |
| --- | --- |
| Numeric field rejects a blank or invalid value | Enter a finite number within the control's limits (for example, `Takeoff height [m] >= 0.651` m and `Circle height [m] >= 0` m). MATLAB shows this validation tooltip in its configured display language. |
| `PolyFly:Workspace`, `PolyFly:Obstacles`, `PolyFly:Waypoints`, or `PolyFly:Goal` | Enter finite numbers: `min < max` for all `x/y/z` bounds; 6-column obstacle rows `cx cy cz sx sy sz` with positive full dimensions; 3 finite coordinates for **Payload goal [x y z] m**; and at least 2 waypoint rows starting with `0 0 0` and distinct consecutive points in **Min Derivative**. Circle radius, period, and cruise time must be positive. |
| `Spartan:Goal`, `PolyFly:GoalBounds`, or `PolyFly:GoalSpeed` | Enter a world-frame **Payload goal [x y z] m** with `x > 0` and `z > 0.05` m for Spartan. The **Direct goal** baseline also requires coordinates inside the **PolyFly position bounds [m]** and a positive **PF speed [m/s]**. |
| `Spartan:TakeoffHeight` or `Spartan:TakeoffClearance` | **Takeoff height [m]** sets quadrotor hover altitude (`payload z = Takeoff height - 0.561`). The vertical climb above `(0, 0)` must clear obstacles and the safety margin. PolyFly additionally checks the Environment `z` bounds. |
| `PolyFly:CircleHeightBounds` or `PolyFly:CircleClimbBlocked` | In **Circle**, `Circle height [m]` places the circle plane outside Environment `z` bounds (`[0, 0.75]` m by default) or an obstacle (+ safety margin) intersects the vertical climb from `(0, 0, 0)`. Increase `z max` or adjust obstacle/height settings. |
| `PolyFly:ForestNotGenerated`, `PolyFly:ForestChanged`, `PolyFly:ForestPacking`, `PolyFly:ForestBounds`, `PolyFly:ForestSize`, or `PolyFly:ForestCentral` | After selecting **Forest** or editing seed/count/size/spacing, click **Generate / reset scene** before planning. Ensure `min_size <= max_size`. If packing fails or the centering obstacle overlaps start/goal, reduce count/size/spacing, expand workspace bounds, or adjust the task. |
| Nominal guide turns amber in Preview | **Preview nominal path** detected an obstacle collision or safety margin violation along the straight/nominal guide (or climb). **Place obstacle on nominal path** works for **Circle** and **Min Derivative**; **Direct goal** uses **Payload goal [x y z] m** and the obstacle table. Click **Plan PolyFly baseline** to plan a detour. |
| `PolyFly:BlockedEndpoint`, `PolyFly:TaskBlocked`, or `PolyFly:CircleTask` | Keep the full quadrotor, cable, and payload clear of obstacles (+ margin) at start and goal, leave room for the detour, and check **PolyFly position bounds [m]** (bounds never expand automatically). |
| `PolyFly:NoPath` (A\* open set is empty) or narrow passage missed | Confirm a corridor exists that fits the full vehicle/cable/payload envelope plus **Safety margin [m]**. Decreasing **A\* grid [m]** helps A* initialization resolve narrow gaps without reducing physical clearance margins. |
| `PolyFly:SolverFailed` or Min Derivative `quadprog` failure | Check scene feasibility, motion limits (`PF speed/acceleration/jerk`), **Min. intervals (N)**, and waypoint geometry. Retry a documented preset to separate scene/input issues from solver setup issues, and read the solver message in the log. |
| `PolyFly:InvalidPlan` or `PolyFly:UnsafeReference` | Independent dense verification found overlap, nonfinite values, or unusable trajectory geometry. Review the nominal path, bounds, obstacles, and motion limits, then click **Plan PolyFly baseline** again. |
| `Spartan:TakeoffTarget` or `Spartan:MissingROSToolbox` | For `run_spartan_demo`, make the supplied `Takeoff` end at `SceneConfig.start` (`takeoff.start + [0;0;takeoff.height]`). Use Windows or MATLAB ROS Toolbox for ROS publishing. |
| `Spartan:FlightFailed`, `Spartan:Quaternion`, `Spartan:CableProjection`, or `Spartan:CableDirection` | Inspect `summary.json` for the status, clearance, goal error, final payload speed, and time spent inside the arrival limits. The payload must stay within `0.10 m` of the goal and at or below `0.10 m/s` for `0.50 s`. The 4 and 6 m/s checkpoints have lower evaluation success rates in the handoff. |
