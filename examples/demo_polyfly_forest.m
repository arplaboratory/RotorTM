%% Fly through a reproducible three-obstacle forest
% Click Run. The simulation and flight audit always run in this MATLAB session.
% "auto" tries live IPOPT first. "saved" skips the download. "live" requires IPOPT.
% Changing the scene requires live planning.
mode = "auto";
playback = "live"; % "live" for 3D or "rviz" for a downloadable replay
goal = [2.5; 0; 0];  % payload target in metres
seed = 42;  % change to generate a different forest

%% Run RotorTM and inspect the plots
addpath(fileparts(fileparts(mfilename('fullpath'))));
rotortm_add_paths;
report = pf_online_example("forest", Mode=mode, Goal=goal, Seed=seed, View=playback);
