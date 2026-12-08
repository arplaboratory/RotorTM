function verify_spartan_workbench(publishROS,kind,speed)
% Exercise the fixed-goal entry point and its optional offline comparison.
if nargin<1,publishROS=false;end
if nargin<2,kind='polyfly';end
if nargin<3,speed=3;end
rotortm_add_paths;
gui=PolyFlyWorkbench('off');
cleanup=onCleanup(@()delete(gui.Window));
assert(strcmp(gui.Trajectory.Value,'polyfly')&&~ismember('spartan',gui.Trajectory.ItemsData));
assert(strcmp(gui.Goal.Value,'8 0 0.389')&&gui.CableLength.Value==.561);
gui.PublishROS.Value=publishROS;
gui.RealTime.Value=publishROS;
gui.SpartanSpeed.Value=speed;
gui.Trajectory.Value=kind;
gui.kindChanged();
if speed~=3
 gui.Environment.Value='none';
 gui.generateEnvironment();
 if speed==4,gui.Goal.Value='14 0 0.389';else,gui.Goal.Value='15 0 0.389';end
end

% A planner-only input must never block a Spartan run.
gui.Speed.Value=0;
gui.invalidate();
goal=gui.payloadGoal();
assert(isempty(gui.Prepared)&&strcmp(gui.RunButton.Enable,'on'));
gui.runFlight();
assert(isempty(gui.LastError),gui.LastError);
flight=gui.LastReport;
assert(flight.passed&&flight.final_goal_error_m<=.10&&flight.final_payload_speed_mps<=.10);
assert(flight.goal_settle_time_s==.50&&flight.final_goal_settled_s>=.50-1e-9);
assert(flight.policy_rate_hz==10&&flight.max_update_interval_error_s<1e-9);
assert(flight.yaw_prediction_time_s==.5&&flight.altitude_ramp_time_s==1+(speed>3));
assert(flight.tracking_step==gui.TrackingStep.Value&&~flight.guides_from_polyfly);
profile=spartan_profiles(speed);
assert(flight.spartan_speed_limit_mps==speed);
assert(strcmp(flight.spartan_checkpoint,sprintf('ep%04d',profile.epoch)));
assert(flight.max_reference_speed_mps<=speed+1e-9);
assert(flight.takeoff_vertical_m>0&&flight.takeoff_height_error_m<.025);
assert(flight.takeoff_max_horizontal_excursion_m<.02);
assert(abs(flight.takeoff_hover_quad_z_m-gui.TakeoffHeight.Value)<1e-9);
assert(isempty(findobj(gui.Axes,'Tag','pf_reference')));
assert(isscalar(findobj(gui.Axes,'Tag','spartan_reference'))&&isscalar(findobj(gui.Axes,'Tag','pf_actual')));
saved=load(fullfile(flight.output_dir,'history.mat'),'polyflyPlan','goal','updates','takeoff','data','times','diagnostics');
assert(isempty(saved.polyflyPlan)&&isequal(saved.goal,goal));
prediction=findobj(gui.Axes,'Tag','spartan_reference');
assert(isequal([prediction.XData;prediction.YData;prediction.ZData],saved.updates(end).plan.payload), ...
 'The green path must show the latest policy prediction, including during terminal hold.');
assert(flight.policy_start_s>saved.takeoff.duration);
assert(all([saved.updates.goal]==goal,'all'));
assert(all(abs(diff([saved.updates.time])-.1)<1e-9));
times=[saved.times{1},saved.diagnostics.final_time];
actual=[saved.data{1},saved.diagnostics.final_state];
settled=times>=saved.diagnostics.final_time-.50-1e-9;
assert(all(vecnorm(actual(1:3,settled)-goal)<=.10+1e-9));
assert(all(vecnorm(actual(4:6,settled))<=.10+1e-9));
direction=goal(1:2)-saved.takeoff.start(1:2);
direction=direction/norm(direction);
overshoot=max(direction.'*(actual(1:2,:)-goal(1:2)));
assert(overshoot<=.10,'The payload overshot the goal plane by more than the arrival tolerance.');
if publishROS
 assert(flight.rviz.frames>0,'No live depth was published.');
 if exist('rosinit','file')==0
  assert(flight.rviz.painted>0&&flight.rviz.depth_changes>0,'RViz did not render changing depth.');
 end
end

if strcmp(kind,'polyfly')&&speed==3
 gui.Speed.Value=.6;
 gui.planTrajectory();
 assert(isempty(gui.LastError),gui.LastError);
 baseline=gui.Prepared;
 assert(baseline.workflow.used_polyfly&&baseline.plan.verification.passed);
 assert(isequal(baseline.config.goal,goal));
 gui.runFlight();
 assert(isempty(gui.LastError),gui.LastError);
 comparison=load(fullfile(gui.LastReport.output_dir,'history.mat'),'polyflyPlan','goal','updates','data');
 assert(gui.LastReport.passed&&~gui.LastReport.guides_from_polyfly);
 assert(isequal(comparison.polyflyPlan.X,baseline.plan.X)&&isequal(comparison.goal,goal));
 assert(isequal([comparison.updates.time],[saved.updates.time]));
 assert(max(abs(comparison.data{1}-saved.data{1}),[],'all')<1e-9, ...
  'Displaying a PolyFly baseline must leave the Spartan flight unchanged.');
 assert(isscalar(findobj(gui.Axes,'Tag','pf_reference')));
end
fprintf('Spartan fixed-goal Workbench check passed for %s at %g m/s.\n',kind,speed);
end
