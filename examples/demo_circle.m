%% Track a circle without obstacles or a native solver
% Click Run. The simulation and flight audit always run in this MATLAB session.

%% Run RotorTM and inspect the plots
addpath(fileparts(fileparts(mfilename('fullpath'))));
rotortm_add_paths;
playback = "live"; % "live" for 3D or "rviz" for a downloadable replay
report = pf_online_example("circle", View=playback);
