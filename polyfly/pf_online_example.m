function report=pf_online_example(scenario,options)
%PF_ONLINE_EXAMPLE Plan, simulate and evaluate a point-mass flight without ROS.
arguments
 scenario (1,1) string {mustBeMember(scenario,["single","forest","circle"])}
 options.Mode (1,1) string {mustBeMember(options.Mode,["auto","live","saved"])}="auto"
 options.Goal (3,1) double {mustBeFinite}=[2.5;0;0]
 options.Seed (1,1) double {mustBeInteger,mustBeNonnegative}=42
 options.Plot (1,1) logical=true
 options.View (1,1) string {mustBeMember(options.View,["live","rviz"])}="live"
end
circle=scenario=="circle";
env=setup_polyfly_online(~circle && options.Mode~="saved");
settings=struct('start',[0;0;0],'radius',.6,'period',20,'duration',16, ...
 'path',[],'mass',.07,'length',.5,'initial_slack',false);
c=pf_configuration([],pf_pointmass_setup(settings.mass,settings.length));
c.goal=options.Goal;
if scenario=="forest"
 forest=struct('seed',options.Seed,'count',3,'min_size',.2,'max_size',.35,'spacing',.15);
 [c.obstacles,metadata]=generate_forest_matlab(c,forest);
end
if circle
 c.obstacles=struct('center',{},'size',{});
 prepared=pf_workflow('circle',settings,c,'if_blocked');
 source='nominal';
elseif env.ipopt
 % Planning or collision failures here must never select a different plan.
 prepared=pf_workflow('polyfly',settings,c,'if_blocked',false,@disp);
 source='live';
else
 if options.Mode=="live"
  error('PolyFly:SolverUnavailable','Live planning unavailable. %s',env.reason);
 elseif options.Mode=="auto"
  warning('PolyFly:SavedPlan','Solver setup failed (%s). Trying the saved plan.',env.reason);
 end
 prepared=loadVerifiedPlan(env.root,scenario,c);
 source='precomputed';
end
if scenario=="forest",prepared.workflow.forest=metadata;end
prepared.workflow.plan_source=source;
prepared.workflow.example=char(scenario);
fprintf('PolyFly %s | %s reference | simulating closed-loop flight...\n',scenario,source);
if ~isempty(prepared.plan)
 p=prepared.plan;
 fprintf('Plan generation (%s): %s, %d iterations, %.2f s. Margin satisfied: %d\n', ...
  source,p.solver_status,p.iterations,p.solve_seconds,p.verification.margin_satisfied);
 fprintf('Minimum sampled reference distance %.3f m (planning margin %.3f m).\n', ...
  min(p.verification.min_verified_distance),c.margin);
end
live=options.Plot && options.View=="live";
report=run_rotortm_demo('Scenario','pointmass','Trajectory',prepared.workflow.source_kind, ...
 'PreparedTrajectory',prepared,'PayloadMass',settings.mass,'CableLength',settings.length, ...
 'PublishROS',false,'ConnectROS',false,'RealTime',live,'Visualize',false,'NativeViewer',live);
fprintf('Flight passed: %d | RMSE %.4f m | endpoint %.3f mm | requested goal %.4f m\n', ...
 report.passed,report.rmse,1000*report.endpoint_error,report.requested_goal_error);
if ~circle
 fprintf('Sampled clearance lower bounds (payload, cable, quadrotor): %.3f / %.3f / %.3f m\n', ...
  report.polyfly.min_clearance_lower_bound);
end
fprintf('Results: %s\n',report.output_dir);
if options.Plot
 history=load(fullfile(report.output_dir,'history.mat'),'times','data','desired');
 pf_plot_results(prepared,history,report);
end
assert(report.passed,'PolyFly:FlightFailed','Flight validation failed. See %s.',report.output_dir);
if options.View=="rviz"
 report.replay_file=pf_export_rviz(fullfile(report.output_dir,'history.mat'));
 fprintf('RViz ZIP: %s\nRun cd(fileparts(report.replay_file)), then right-click the ZIP in Files and choose Download.\n',report.replay_file);
end
end

function prepared=loadVerifiedPlan(root,scenario,c)
file=fullfile(root,'examples','data',scenario+".mat");
assert(isfile(file),'PolyFly:MissingPlan','Missing plan %s. Restore the example data or use live mode.',file);
s=load(file,'plan');plan=s.plan;
c.task_kind='polyfly';
assert(isequaln(plan.config,c),'PolyFly:SavedMismatch', ...
 'This saved plan only matches the default scene and physical parameters. Restore defaults or use live mode.');
assert(all(isfinite(plan.h)) && all(plan.h>0) && isequal(plan.time,[0;cumsum(plan.h)]), ...
 'PolyFly:SavedTime','Invalid saved plan time grid.');
plan.verification=pf_verify_plan(plan);
workflow=struct('source_kind','polyfly','policy','if_blocked','replanned',false, ...
 'used_polyfly',true,'preview_only',false,'offline',true);
prepared=struct('handle',@(t,s)pf_reference(t,s,plan),'stop',plan.X(1:3,end), ...
 'finish',plan.time(end),'plan',plan,'nominal',[],'config',c,'workflow',workflow, ...
 'start',c.start,'scenario','pointmass');
end
