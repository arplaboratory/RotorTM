function root=rotortm_add_paths
% Add the RotorTM source folders without scanning dependencies or results.
root=fileparts(mfilename('fullpath'));
addpath(root);
for folder={'config','control','dynamics','polyfly','repro','runsim','traj','utils'}
 addpath(genpath(fullfile(root,folder{1})));
end
end
