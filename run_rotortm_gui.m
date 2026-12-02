function app=run_rotortm_gui(mode)
% Launch the PolyFly Workbench or the original RotorTM App Designer UI.
root=rotortm_add_paths;
if nargin>0&&strcmpi(mode,'polyfly'),app=PolyFlyWorkbench;return;end
cd(root);
setappdata(0,'RotorTMRuntimeOptions',struct('UseTrajectoryDuration',true,'MaxPathPoints',2000));
app=RotorTM_GUI;
rotortm_style_gui(app.figure1);
% Prevent long simulation callbacks from being interrupted by another Run.
app.run_button.Interruptible='off'; app.run_button.BusyAction='cancel';
figure(app.figure1);drawnow;
end
