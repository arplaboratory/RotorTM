# PolyFly setup and troubleshooting

## Live RViz and replay

Use WSL 2 with Ubuntu 20.04, WSLg, and the default WSL NAT network. The Windows MATLAB installation needs ROS Toolbox and a compatible Windows Python environment configured in the ROS Toolbox preferences. Follow the [MathWorks requirements and configuration steps](https://www.mathworks.com/help/ros/gs/ros-system-requirements.html) for R2025b. The Python environment is for MATLAB's ROS Toolbox.

Install Ubuntu and start it once to complete setup if needed.

```powershell
wsl --install -d Ubuntu-20.04
wsl -l -v
```

If the Ubuntu distribution shows version 1, run `wsl --set-version Ubuntu-20.04 2`. Use `wsl --update` to update WSLg if needed. Then open PowerShell in the cloned repository and install ROS Noetic and RViz into WSL. This step may prompt for the Ubuntu user's sudo password.

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFlyROS.ps1 -Mode Setup
```

In two PowerShell terminals at the repository root, run these commands and keep the terminals open.

```powershell
# Terminal 1
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFlyROS.ps1 -Mode Master
```

```powershell
# Terminal 2
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFlyROS.ps1 -Mode RViz
```

In a third terminal, open the Workbench with ROS enabled. The **Publish ROS / RViz** checkbox in the System tab is selected when the launcher supplies the ROS network settings.

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFly.ps1 -UseROS
```

Plan and run a preset. RViz displays the vehicle, cable, payload, obstacles and paths in the `simulator` fixed frame. To replay a completed point-mass run, wait until the Workbench finishes and close its MATLAB session before replaying on the same topics. Keep Master and RViz running. Use the history path from the Workbench log, or select the most recent GUI run.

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
| ROS master configuration is missing, or port `11311` is in use | Start Master in the same clone before RViz or MATLAB. If the port is occupied, stop the old master and restart Master to refresh the Windows and WSL IP addresses. |
| MATLAB cannot connect, or RViz opens without markers | Check the ROS Toolbox Python configuration, keep the Master terminal open, and check that Windows Firewall allows MATLAB's ROS connections on the WSL network. Reopen MATLAB with `-UseROS` after restarting WSL. Verify that the fixed frame is `simulator` and the marker and path displays are enabled. Run with **Publish ROS / RViz** off to isolate a ROS issue from the MATLAB simulation. |
| RViz reports an older mesh format or `_missing_material_` | These warnings come from RotorTM's upstream Hummingbird mesh and may affect model appearance. Check the **Aircraft and payload** display status and the files under `mesh/`. Vehicle poses and path messages are published independently of mesh rendering. |
| RViz fails to open a display | Check WSLg and update WSL. RViz can be restarted independently while the ROS master remains running. |
| Replay reports an invalid history or unsupported scenario | Use a `history.mat` with time, state and reference samples from a RotorTM single-quadrotor point-mass run. A failed run may produce only `summary.json`. |

## Inputs, planning and simulation

| Symptom | Cause and action |
| --- | --- |
| Invalid waypoints, goal, obstacles or workspace | Use finite numbers. Enter three goal coordinates, or at least two waypoint rows starting at `0 0 0`, with distinct consecutive points. Obstacle rows are `cx cy cz sx sy sz`, with positive full dimensions. Each workspace row needs `min < max`. Circle radius, period and cruise time must be positive in the Workbench. |
| Forest generation failed or settings changed | Check that minimum size does not exceed maximum size, and click **Generate / reset scene** after edits. If placement fails, reduce obstacle count, size or spacing, or expand the configured workspace. If the centering obstacle overlaps a task endpoint, change the task or its scene. |
| Nominal reference is blocked | Plan with PolyFly to try a detour. **Place obstacle on nominal path** is for Circle or Min Derivative. The direct planner uses the goal and the obstacle table. |
| Endpoint blocked, empty route, or no safe Circle phase | Keep the complete vehicle, cable and payload clear at the start and goal, leave room for the detour, and check the PolyFly bounds. Bounds are never expanded automatically. Circle guidance points may shift to maintain traversal order. |
| A* open set is empty, or a narrow passage is missed | Check that a corridor can fit the system and configured margin. A finer XY grid can help the A* initialization resolve an open passage. It does not increase physical space. |
| `PolyFly:SolverFailed` or a Min Derivative `quadprog` failure | Check scene feasibility, motion limits, interval budget, and the specified waypoint geometry. Retry a documented preset to distinguish an input or scene problem from a solver installation problem. Read the original solver message in the log. |
| `PolyFly:InvalidPlan`, `PolyFly:UnsafeReference`, or a geometry check fails | Independent sampling detected overlap, nonfinite values, or unusable reference geometry. Review the nominal path, bounds, obstacles and motion limits, then plan again. |
| Run is disabled, or the plan is stale | Click **Check / plan with PolyFly** again. A preview alone does not enable Run. Input changes invalidate the prepared result. |
| Simulation reports a collision, fails to converge, or fails validation | Open the run's `summary.json`. Check physical parameters, obstacle spacing and the actual path. Compare endpoint tracking error with requested-goal error. Sampled clearance is useful for diagnosis and is limited by the geometry and sampling interval. |
