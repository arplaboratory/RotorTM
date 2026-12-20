# PolyFly in MATLAB Online

Run a suspended-payload flight in your browser with a MathWorks account. No local MATLAB, ROS or WSL installation is needed.

[![Open in MATLAB Online][online-badge]](https://matlab.mathworks.com/open/matlabdrive/v1?namespace=SHARED&id=341ec623-e767-4310-a15b-c80356090b27&file=StartPolyFly.m)

1. Click **Open in MATLAB Online** and sign in.
2. Review the [shared launcher](https://drive.mathworks.com/sharing/341ec623-e767-4310-a15b-c80356090b27/StartPolyFly.m). If you trust it, tick the checkbox and select **Save a Copy**. MATLAB opens `StartPolyFly.m`.
3. Click **Run** in the editor. The launcher clones the lab's `users/edison/add_polyfly` branch, sets up CasADi and IPOPT, and opens the Workbench. The first run can take a few minutes.

**Next time** — Open your saved `PolyFly-Launcher/StartPolyFly.m` in MATLAB Drive and click **Run**. It reuses `RotorTM-PolyFly-Git` and leaves edits and results in place. See [other ways to start](doc/matlab-online.md#other-ways-to-start) if the button is unavailable.

**Start a flight** — Click **Check / plan with PolyFly**, choose a viewing option above **Run verified trajectory**, then click **Run**.

* **Watch live 3D** shows the aircraft, cable, payload, obstacles and forward depth in MATLAB. Pause the simulation or replay the completed flight at 0.25–4× speed.
* **Export RViz replay** runs without the 3D window. After a successful flight in either mode, click **Show RViz ZIP**, then right-click the ZIP in **Files** and select **Download**. [Play it locally](doc/matlab-online.md#play-a-downloaded-flight-in-rviz) with ROS Noetic and RViz. Local MATLAB is optional.

To try a preset, open **RotorTM-PolyFly-Git → examples** in MATLAB Drive, double-click a script below and click **Run**. The three preset scripts also accept `playback = "live"` or `"rviz"` and open a four-panel flight report.

| Example | What to expect | Command from the project root |
| --- | --- | --- |
| [Single obstacle](examples/demo_polyfly_single.m) | Fly around a wall | `run("examples/demo_polyfly_single.m")` |
| [Forest](examples/demo_polyfly_forest.m) | Navigate three obstacles with seed 42 | `run("examples/demo_polyfly_forest.m")` |
| [Circle](examples/demo_circle.m) | Test the simulator without a solver | `run("examples/demo_circle.m")` |
| [Workbench](examples/demo_workbench.m) | Adjust a scene, click **Plan**, then **Run**. Requires live IPOPT | `run("examples/demo_workbench.m")` |

[online-badge]: https://www.mathworks.com/images/responsive/global/open-in-matlab-online.svg

The obstacle scripts try live planning first. Set `mode = "saved"` to skip the native solver download and simulate a verified reference. Both modes compute a fresh flight and show the measured clearance. See [online setup, solver modes and verification](doc/matlab-online.md).

## Desktop quick start

### Prerequisites

- **Workbench, planning, and simulation.** Use 64-bit Windows, Git, and an activated MATLAB installation with Optimization Toolbox. **MATLAB R2025b is the tested release.** The launcher downloads and verifies CasADi 3.7.2 on first use, so the computer needs access to GitHub.
- **To also use RViz.** Add MATLAB ROS Toolbox and configure a compatible Windows Python in its settings. Use WSL 2 with Ubuntu 20.04, WSLg, default NAT networking, and ROS Noetic with RViz. Follow the [one-time ROS setup](doc/polyfly-troubleshooting.md#one-time-ros-setup).

### Start

Clone this branch in PowerShell.

```powershell
git clone --branch users/edison/add_polyfly https://github.com/arplaboratory/RotorTM.git
cd RotorTM
```

Open the Workbench and RViz together after completing the ROS setup.

```powershell
.\start-polyfly.cmd
```

For local planning and simulation in the Workbench, run the MATLAB-only launcher.

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFly.ps1
```

If the launcher cannot find MATLAB, append `-MatlabExe "C:\path\to\matlab.exe"` to either startup command.

## Workbench

![RotorTM PolyFly Workbench with the trajectory controls, plot, and status log](doc/polyfly-workbench.png)

| Area | What to use it for |
| --- | --- |
| **Trajectory** | Pick Circle, Min Derivative, or PolyFly (direct). Set a positive Circle radius, period, and cruise time, edit the Min Derivative waypoints, or enter a direct goal. Set the replanning policy, minimum interval count, motion limits, margin and A* grid. |
| **Environment** | Choose None, Single obstacle, or Forest. Generate or reset the scene. Edit obstacle centers and full dimensions in metres, and scroll to edit the PolyFly position bounds. **Place obstacle on nominal path** works with Circle and Min Derivative. |
| **System** | Set payload mass and cable length, and toggle real-time playback or ROS/RViz publishing. Turn off real-time playback for faster local simulation. |
| **Preview → Plan → Run** | Preview checks a nominal reference. Plan keeps a clear nominal trajectory under **PolyFly if blocked**, or runs PolyFly under **Always PolyFly**. Direct PolyFly uses the goal and obstacles and requires Plan. Run is enabled after verification. Changes to the trajectory, scene, or physical parameters require a new plan. |
| **Plot and log** | Gray is the input guide, purple is the execution reference, and red is the simulated payload path. Switch between top and 3D views. The log shows progress, clearance, tracking, and the result folder. |

### Presets to try

Start with defaults unless listed below. Select the environment before editing obstacle rows. For Forest, click **Generate / reset scene** after editing the generator settings and before any manual obstacle edits. Click **Plan** and then **Run**. Preview is optional.

| Trajectory / environment | Settings and expected behavior |
| --- | --- |
| Circle / None | Radius `0.6`, period `20`, cruise time `16`. **PolyFly if blocked** keeps the clear nominal Circle. |
| Circle / Single obstacle | Use the same Circle settings. Set the obstacle row to `-0.6 0 0 0.2 2 3` and set the x minimum to `-2`. Preview reports a conflict and Plan computes a detour. |
| Min Derivative / Single obstacle | Use the default waypoint and obstacle tables. PolyFly routes around the obstacle. |
| Min Derivative / None | Choose **Always PolyFly** to plan even when the nominal reference is clear. |
| PolyFly (direct) / Single obstacle or Forest | Use goal `2.5 0 0`. The single obstacle uses the default table. Forest uses seed `42`, count `3`, sizes `0.2–0.35` m and spacing `0.15` m. |

A run writes `summary.json` and `history.mat` under `results/polyfly_interactive/gui_runs/`. Endpoint tracking error measures convergence to the actual reference endpoint. Requested-goal error measures the distance to your requested target. PolyFly allows a terminal position deviation of up to `0.05` m per coordinate in the optimization. Clearance is sampled for the quadrotor, cable, and payload.

### Live depth camera

With RViz publishing enabled, **Depth Camera** shows the view from 10 cm ahead of and 5 cm below the quadrotor center. The camera points along the nose and follows the simulated attitude. The image shows the configured obstacles and the ground at `z = 0 m`. RViz shows the same surface as a solid gray floor with a color that stays constant as the view moves. Run **PolyFly (direct) / Single obstacle** to see the obstacle move through the view.

The Workbench waits for RViz to draw the stationary preview and displays it for another 2.5 seconds before starting the flight. The fixed panel shows the depth at the center crosshair, a color scale in meters, and dark pixels where the camera has no valid return.

The pinhole camera captures `320 × 240` pixels at `10 Hz` of simulation time with a `110°` horizontal field of view. The fixed preview palette spans `0.10–3.0 m` and uses its farthest color for valid depths beyond 3 m. ROS publishes metric optical-axis depth over `0.10–6.0 m` as `32FC1` on `/polyfly/depth/image`, with intrinsics on `/polyfly/depth/camera_info` and the optical frame on `/tf`. The RViz viewer provides the colorized `rgb8` stream on `/polyfly/depth/preview`.

## Optional regression tests

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\Start-PolyFly.ps1 -Action Test
```

The suite generates its own inputs and runs the planner, GUI and closed-loop regressions. See the [troubleshooting guide](doc/polyfly-troubleshooting.md) for setup and common errors, or [replay a saved flight](doc/polyfly-troubleshooting.md#replay-a-saved-flight).

## Credits

This integration uses [RotorTM's MATLAB simulator](https://github.com/arplaboratory/RotorTM/tree/MATLAB) and a MATLAB adaptation of the [PolyFly planner and scene configuration](https://github.com/arplaboratory/polyfly_ral/tree/fd89bf90c542a38a5673a8da722c5d0c7bb511ab). For research use, cite [RotorTM](https://doi.org/10.1109/TRO.2023.3336320) and [PolyFly](https://arxiv.org/abs/2510.15226). RotorTM's license is in [LICENSE](LICENSE).
