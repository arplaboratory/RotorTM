%% Route a suspended payload around one wall
% Click Run. The simulation and flight audit always run in this MATLAB session.
% "auto" tries live IPOPT first. "saved" skips the download. "live" requires IPOPT.
% Changing the scene requires live planning.
mode = "auto";
playback = "live"; % "live" for 3D or "rviz" for a downloadable replay
goal = [2.5; 0; 0];  % payload target in metres

%% Run RotorTM and inspect the plots
addpath(fileparts(fileparts(mfilename('fullpath'))));
rotortm_add_paths;
report = pf_online_example("single", Mode=mode, Goal=goal, View=playback);
