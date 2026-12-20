# PolyFly in MATLAB Online

[![Open in MATLAB Online](https://www.mathworks.com/images/responsive/global/open-in-matlab-online.svg)](https://matlab.mathworks.com/open/matlabdrive/v1?namespace=SHARED&id=341ec623-e767-4310-a15b-c80356090b27&file=StartPolyFly.m)

## Open the interactive Workbench

Use a MathWorks account with MATLAB Online R2026a or later. The first run needs access to GitHub and enough space in MATLAB Drive for the project, solver and flight results.

1. Click **Open in MATLAB Online**, sign in and wait for MATLAB Online to load.
2. When the MATLAB Drive dialog appears, review the [shared launcher](https://drive.mathworks.com/sharing/341ec623-e767-4310-a15b-c80356090b27/StartPolyFly.m) against [the repository copy](../StartPolyFly.m). If you trust it, tick the checkbox and click **Save a Copy**.
3. Wait for `StartPolyFly.m` to appear in the editor. Click the green **▶ Run** button in the top toolbar to open the Workbench GUI. On first use, the launcher clones `users/edison/add_polyfly` into `RotorTM-PolyFly-Git` and sets up CasADi and IPOPT. This can take a few minutes.

**Returning to the demo** — Open your saved `PolyFly-Launcher/StartPolyFly.m` in MATLAB Drive and click **Run** again. Opening the file only displays the script. If you already have a project checkout, you can also open `examples/demo_workbench.m` inside it and click **Run**.

## Choose how to watch

1. In the Workbench, keep **PolyFly (direct)** and the default single obstacle. Click **2 Check / plan with PolyFly** and wait for **3 Run verified trajectory** to become available. Preview is optional for nominal trajectories such as Circle. Plan again after changing flight parameters.
2. Select **Watch live 3D** for a second window with the simulated flight, or **Export RViz replay** to generate a ZIP without opening the viewer or pacing the simulation in real time.
3. Click **3 Run verified trajectory**. The Workbench plots the payload path and reports the flight checks in the log. Both modes support [downloading a replay](#play-a-downloaded-flight-in-rviz).

![Interactive Workbench after live planning and simulation in MATLAB Online](polyfly-online-workbench.png)

### Inspect the flight in MATLAB

Use **Pause** during the flight. Drag to rotate the view, zoom in, follow the quadrotor or switch to **Top view**. Closing the viewer lets the simulation continue. Network latency and rendering can slow playback.

![Single-obstacle flight with the simulated depth camera measuring 0.79 m at the crosshair](polyfly-3d.png)

The purple line marks the planned trajectory and the red line tracks the simulated payload. The forward camera measures depth at the crosshair. The scale runs from 0.10 m to 3+ m. Valid depths beyond 3 m stay purple, while **Center** still reports the measured distance. Dark pixels indicate no valid return.

After the flight, click **Replay**, change the speed from 0.25× to 4× or drag the timeline. The [completed flight](polyfly-flight-replay.png) shows the full path around the wall and the camera reading at the final frame.

## Play a downloaded flight in RViz

### Find the ZIP in MATLAB Drive

1. Wait for **Passed** in the Workbench log, then click **Show RViz ZIP**. In **Watch live 3D** mode this creates the ZIP from the completed flight without running it again. In **Export RViz replay** mode MATLAB creates the ZIP automatically.
2. MATLAB opens the flight's `rviz` folder. Minimize the Workbench if it covers the **Files** panel. Right-click the ZIP and choose **Download**.
3. To find the file later, open the run's timestamped folder in MATLAB Drive. The folder name and ZIP name use the same timestamp.

```text
RotorTM-PolyFly-Git/results/polyfly_interactive/gui_runs/
└── <timestamp>/
    ├── history.mat
    └── rviz/
        └── PolyFly-<timestamp>.zip
```

### Play the recording locally

Extract the entire ZIP into a writable folder and keep the files together. Local playback requires Ubuntu 20.04 with ROS Noetic, RViz, rosbag, tf2_ros and visualization_msgs. No local MATLAB installation or planner is needed.

| Environment | How to start |
| --- | --- |
| Windows with WSL 2, WSLg and the `Ubuntu-20.04` distribution | Double-click `Replay.cmd` in the extracted folder. |
| Ubuntu 20.04 or a compatible WSL terminal | Open a terminal in the extracted folder and run `bash replay.sh`. |

The player builds `flight.bag` from `flight.json`, starts a separate ROS master and loops the flight until you close RViz. The replay shows the quadrotor, cable, payload, obstacles, goal and both paths. The orange rotor points forward. For the depth camera and timeline, use **Watch live 3D** in MATLAB.

### Replay a preset from the MATLAB Command Window

In the three preset scripts, set `playback = "live"` or `"rviz"` independently of the planning mode. After an RViz export, use `cd(fileparts(report.replay_file))` to locate the ZIP. To revisit a preset flight from the project root, use either of these commands with the returned report.

```matlab
file = fullfile(report.output_dir,"history.mat");
viewer = PolyFlyViewer.fromHistory(file);
viewer.toggle()
archive = pf_export_rviz(file)
```

## Project copies and updates

The launcher reuses `RotorTM-PolyFly-Git` without pulling updates. To update, open that folder in **Files**, save your changes and use **Source Control → Pull**. If the folder belongs to a different repository or branch, the launcher stops. Keep your existing work and choose a new destination in a writable copy of the script. For an existing PolyFly checkout or an extracted ZIP, open `examples/demo_workbench.m` inside that copy and click **Run** directly.

## Other ways to start

Download [StartPolyFly.m](../StartPolyFly.m) with **Download raw file** on GitHub. Upload the file to [MATLAB Online](https://matlab.mathworks.com/), open it and click **Run**.

To clone manually instead, select the root of MATLAB Drive and run this once in the Command Window.

```matlab
repo = gitclone("https://github.com/arplaboratory/RotorTM.git","RotorTM-PolyFly-Git", ...
    Branch="users/edison/add_polyfly",SingleBranch=true);
cd(repo.WorkingFolder)
run("examples/demo_workbench.m")
```

If you have the project archive `RotorTM-PolyFly.zip`, upload it to a writable MATLAB Drive folder, select that folder and run the following once. The smaller `PolyFly-<timestamp>.zip` contains a recorded flight for RViz and cannot launch the Workbench.

```matlab
unzip("RotorTM-PolyFly.zip")
cd("RotorTM-PolyFly")
run("examples/demo_workbench.m")
```

Start with Circle to verify Java/YAML loading, the controller and MATLAB graphics without downloading solver binaries. The obstacle examples use a 70 g payload on a 0.5 m cable and a target of [2.5, 0, 0] m. The forest uses three obstacles and seed 42. The Workbench requires live planning. Min Derivative in the Workbench requires Optimization Toolbox.

## Choose the planning mode

Edit `mode` at the top of either obstacle script, then run the whole file.

| Mode | Behavior |
| --- | --- |
| `"auto"` | Probe IPOPT. If setup fails, show the reason and try the matching saved plan. |
| `"live"` | Require a fresh optimization. Change the goal or forest seed here. |
| `"saved"` | Skip native setup and validate the packaged trajectory against the default scene. |

A planning failure, a changed scene or a failed collision check stops execution. A saved plan contains the optimized states, controls, timing, configuration and solver diagnostics. Both modes compute the controller, dynamics, tracking errors and clearance again. For a saved plan, the solver time and iterations describe the original optimization.

Live setup downloads the [CasADi 3.7.2 release](https://github.com/casadi/casadi/releases/tag/3.7.2) for 64-bit Linux or Windows, checks SHA-256 and unpacks it under `runtime/casadi`. The Linux ZIP is about 76 MB. Leave room for extraction and flight histories. Later runs reuse the extracted package. Run `env = setup_polyfly_online()` to inspect platform, toolbox and solver availability. A successful probe solves a one-variable IPOPT problem.

If downloads or native libraries are unavailable, select `"saved"` before running. If a checksum fails, discard the named invalid ZIP. If an extracted installation is incomplete, move that package folder out of the cache and retry in a fresh session. The distance checker uses `quadprog` where available and otherwise solves the same separated-box distance problem by examining bounded faces and edges.

## Interpret the results

![MATLAB Online forest flight with a saved reference, simulated trajectory, tracking error and sampled distances](polyfly-online-docked.png)

MATLAB Online R2026b Update 2 on Linux passed the saved single-obstacle and forest simulations and the nominal Circle test. Endpoint tracking errors were 0.971, 0.682 and 0.631 mm respectively. The figure shows a new cloud simulation using the saved forest plan. Compare the [Windows R2025b live planning run](polyfly-online-forest.png). The optimizer permits a 0.05 m deviation in each goal coordinate. Check `report.requested_goal_error` separately.

**Flight acceptance and planning margin are separate checks.** The minimum sampled reference distances in those runs were 0.185 and 0.186 m, both below the requested 0.20 m margin. The flight check requires positive sampled clearance for payload, cable and quadrotor along with the existing tracking and physical checks. Sampling does not establish continuous collision avoidance.

Each script prints `report.output_dir`. Open `summary.json` for the pass flag, `workflow.plan_source`, metrics and planner diagnostics. The saved states are in `history.mat` and the sampled flight clearances are in `collision_controls.mat`. Non-Windows runs record unavailable process metrics as NaN.

## Verification and publishing

In a MATLAB Online R2026b Update 2 Linux session, the first CasADi setup and IPOPT probe took 34.1 s. Both example scripts selected live planning. These measurements are from one session and include different workspace bounds for the Workbench and script presets.

| Live run | IPOPT time | Endpoint tracking error | Minimum sampled reference distance |
| --- | ---: | ---: | ---: |
| Workbench, default obstacle | 9.49 s | 0.947 mm | 0.181 m |
| Single obstacle script | 37.42 s | 0.968 mm | 0.186 m |
| Forest script | 56.89 s | 0.682 mm | 0.186 m |

All three flight audits passed. The Workbench returned `Solved_To_Acceptable_Level`. Both scripts returned `Solve_Succeeded`. The single-obstacle solve emitted intermediate NaN warnings. The final states, controls, intervals and objective were finite. All three sampled reference minima fell below the configured 0.20 m margin.

From the project root, run `addpath tests; verify_polyfly_online` for the packaged plans, mismatched scenes, geometry and Circle. Run `verify_polyfly_viewer` and `verify_polyfly_playback` for the live viewer, both Workbench choices and ZIP contents. Run `verify_polyfly_online(true)` to include both live optimizations. To regenerate reference data, run each obstacle example in live mode, check its report and copy only the resulting `plan.mat` to the corresponding `examples/data/single.mat` or `examples/data/forest.mat`. Repeat the saved-plan tests.

The [MathWorks GitHub link format](https://www.mathworks.com/help/matlab/matlab_env/open-github-repositories-in-matlab-online.html) has no documented branch selector. In testing, it cloned the lab's default `Python/ROS` branch. The launcher uses [gitclone](https://www.mathworks.com/help/matlab/ref/gitclone.html) with `Branch="users/edison/add_polyfly"` and `SingleBranch=true`. These options require MATLAB R2026a or later.

The badges in the README and this guide point to a read-only MATLAB Drive share. Keep only `StartPolyFly.m` in the shared folder. When the launcher changes, update the shared copy and verify it matches the repository. A new share ID requires updating both badges and preview links. Previously saved copies stay unchanged.

The following optional maintainer check applies only if the lab later includes the examples on its default branch.

```powershell
.\tools\Set-OnlineBadges.ps1 -Repository arplaboratory/RotorTM -Preview
.\tools\Set-OnlineBadges.ps1 -Repository arplaboratory/RotorTM
```

The second command checks the public default branch against the local entry points and plan files before updating the README. It never pushes changes. After each release, check all four links from a clean MATLAB Drive folder. Record MATLAB release, account tier, initial download and repeat-run times, source mode and flight results. Verify that direct links open the intended files, then click **Run**. The cloud tests above used the ZIP distribution.
