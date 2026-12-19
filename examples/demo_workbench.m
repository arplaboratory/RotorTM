%% Interactive PolyFly Workbench
% Requires live planning. Click Plan and then Run. ROS is disabled here.
addpath(fileparts(fileparts(mfilename('fullpath'))));
setup_polyfly_online();
app = run_rotortm_gui('polyfly');
app.PublishROS.Value = false;
% Keep this control out of the desktop callback's input re-enable loop.
app.PublishROS.Tag = 'pf_online_ros';
app.PublishROS.Enable = 'off';
app.RealTime.Value = false;
