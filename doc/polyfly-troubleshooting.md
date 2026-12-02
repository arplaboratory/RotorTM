# PolyFly setup and troubleshooting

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

Open PowerShell at the cloned repository root. The setup script installs ROS Noetic, RViz, and TF2 in Ubuntu. If asked for a `sudo` password, use the Ubuntu user's password.

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFlyROS.ps1 -Mode Setup
```

### Configure MATLAB ROS Toolbox

Install ROS Toolbox in the Windows MATLAB installation. For R2025b, use 64-bit Windows Python 3.9 or 3.10. In MATLAB, open **Home > Preferences > ROS Toolbox**, open **ROS Toolbox Preferences**, select the Windows `python.exe`, and click **Recreate Python Environment**. [MathWorks R2025b ROS Toolbox setup](https://www.mathworks.com/help/releases/R2025b/ros/gs/ros-system-requirements.html)

## Open the Workbench and RViz

From the repository root, run one command in PowerShell.

```powershell
.\start-polyfly.cmd
```

The launcher starts a ROS master and RViz in WSL and selects **Publish ROS / RViz** in the Workbench. Plan and run a preset to see the vehicle, cable, payload, obstacles and paths in RViz. Close MATLAB to stop the ROS master and RViz started by this command.

To open the Workbench by itself, run this command in PowerShell.

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFly.ps1
```

## Replay a saved flight

When finished simulating, close the MATLAB Workbench session. For replay, launch a ROS master and RViz in two PowerShell terminals at the repository root.

```powershell
# Terminal 1
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFlyROS.ps1 -Mode Master
```

```powershell
# Terminal 2
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFlyROS.ps1 -Mode RViz
```

In a third terminal, use the history path from the Workbench log or select the most recent GUI run.

```powershell
$history = Get-ChildItem .\results\polyfly_interactive\gui_runs -Recurse -Filter history.mat |
    Sort-Object LastWriteTime -Descending |
    Select-Object -First 1
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFly.ps1 -Action Replay -HistoryFile $history.FullName
```

Replay uses recorded samples and can also play a run originally simulated with ROS disabled. Stop the two ROS terminals with **Ctrl+C** when finished.

## Installation and connection

| Symptom | Cause and action |
| --- | --- |
| MATLAB executable is missing | Install and activate 64-bit R2025b. Add MATLAB to `PATH` or pass the full `matlab.exe` path with `-MatlabExe`. |
| Missing license, `quadprog`, or an Optimization Toolbox function | Check the installation and license for Optimization Toolbox in the R2025b instance that launched the Workbench. |
| `PolyFly:MissingCasadi`, `PolyFly:CasadiVersion`, or CasADi/MEX load error | Use the Windows 64-bit CasADi 3.7.2 package. Run `.\tools\Setup-PolyFlyCasadi.ps1` from PowerShell. If extraction was interrupted, remove only the extracted CasADi directory under `runtime/casadi` and rerun setup. Check that MATLAB resolves `casadi.CasadiMeta` from this installation. |
| Download or checksum failure | Ensure the Windows machine can download release assets from GitHub. Run setup again to fetch and verify the pinned archive. |
| WSL distribution or ROS Noetic is missing | Confirm Ubuntu 20.04 is listed as WSL 2 and run ROS Setup. For APT setup errors, inspect the Ubuntu package sources and the ROS archive key. ROS Noetic is the ROS 1 release used by this integration. |
| ROS master configuration is missing, or port `11311` is in use | For replay or a manually managed ROS session, start Master in the same clone. If port 11311 is occupied, stop the old master before starting a new one. `-WithRViz` picks a separate port automatically. |
| MATLAB cannot connect, or RViz opens without markers | Check the ROS Toolbox Python configuration and allow MATLAB's ROS connections through Windows Firewall on the WSL network. Keep the launcher running. For a manual session, keep the Master terminal open. Rerun `.\start-polyfly.cmd` after restarting WSL. Verify that the fixed frame is `simulator` and the marker and path displays are enabled. Run with **Publish ROS / RViz** off to isolate a ROS issue from the MATLAB simulation. |
| RViz reports an older mesh format or `_missing_material_` | These warnings come from RotorTM's upstream Hummingbird mesh and may affect model appearance. Check the **Aircraft and payload** display status and the files under `mesh/`. Vehicle poses and path messages are published independently of mesh rendering. |
| Automatic ROS or RViz startup fails | Complete the one-time ROS setup and check WSLg. Look at the `ros.log` and `ros.err` files reported by the launcher under `runtime/ros_sessions/`. |
| Replay reports an invalid history or unsupported scenario | Use a `history.mat` with time, state and reference samples from a RotorTM single-quadrotor point-mass run. A failed run may produce only `summary.json`. |

## Inputs, planning and simulation

| Symptom | Cause and action |
| --- | --- |
| A numeric field rejects a blank or invalid value | Enter a number within the field limits. MATLAB displays this validation tooltip in its configured display language. |
| Invalid waypoints, goal, obstacles or workspace | Use finite numbers. Enter three goal coordinates, or at least two waypoint rows starting at `0 0 0`, with distinct consecutive points. Obstacle rows are `cx cy cz sx sy sz`, with positive full dimensions. Each workspace row needs `min < max`. Circle radius, period and cruise time must be positive in the Workbench. |
| Forest generation failed or settings changed | Check that minimum size does not exceed maximum size, and click **Generate / reset scene** after edits. If placement fails, reduce obstacle count, size or spacing, or expand the configured workspace. If the centering obstacle overlaps a task endpoint, change the task or its scene. |
| Nominal reference is blocked | Plan with PolyFly to try a detour. **Place obstacle on nominal path** is for Circle or Min Derivative. The direct planner uses the goal and the obstacle table. |
| Endpoint blocked, empty route, or no safe Circle phase | Keep the complete vehicle, cable and payload clear at the start and goal, leave room for the detour, and check the PolyFly bounds. Bounds are never expanded automatically. Circle guidance points may shift to maintain traversal order. |
| A* open set is empty, or a narrow passage is missed | Check that a corridor can fit the system and configured margin. A finer XY grid can help the A* initialization resolve an open passage. It does not increase physical space. |
| `PolyFly:SolverFailed` or a Min Derivative `quadprog` failure | Check scene feasibility, motion limits, interval budget, and the specified waypoint geometry. Retry a documented preset to distinguish an input or scene problem from a solver installation problem. Read the original solver message in the log. |
| `PolyFly:InvalidPlan`, `PolyFly:UnsafeReference`, or a geometry check fails | Independent sampling detected overlap, nonfinite values, or unusable reference geometry. Review the nominal path, bounds, obstacles and motion limits, then plan again. |
| Run is disabled, or the plan is stale | Click **Check / plan with PolyFly** again. A preview alone does not enable Run. Input changes invalidate the prepared result. |
| Simulation reports a collision, fails to converge, or fails validation | Open the run's `summary.json`. Check physical parameters, obstacle spacing and the actual path. Compare endpoint tracking error with requested-goal error. Sampled clearance is useful for diagnosis and is limited by the geometry and sampling interval. |
