%% Interactive PolyFly Workbench
% Requires live planning. Click Plan and then Run. ROS is disabled here.
addpath(fileparts(fileparts(mfilename('fullpath'))));
setup_polyfly_online();
app = PolyFlyWorkbench('on',true);
% Keep the action buttons visible when the browser clips a tall figure.
app.Radius.Parent.Scrollable = 'on';
app.Window.Position(4) = min(730,app.Window.Position(4));
app.Window.Position(2) = max(10,app.Window.Position(2));
