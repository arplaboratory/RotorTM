function verify_polyfly_circle_task
root=fileparts(fileparts(mfilename('fullpath')));out=fullfile(root,'results','polyfly_flexible_circle','circle');
addpath(root);rotortm_add_paths;previous=cd(root);cleanup=onCleanup(@()cd(previous));
if ~isfolder(out),mkdir(out);end
report=struct('passed',false,'checks',{{}},'cases',{{}},'failures',{{}});
settings=struct('start',[0;0;0],'radius',.6,'period',20,'duration',16,'path',[0 0 0;.5 0 .15;2.5 0 0], ...
 'mass',.07,'length',.5,'initial_slack',false);
base=pf_configuration([],pf_pointmass_setup(.07,.5));
config=base;config.lower(1)=-2; % This fixture explicitly allows its detour.
for name={'reported_wall','earlier_wall','inward_detour','reported_three_obstacles'}
 try
  c=config;
  switch name{1}
   case 'reported_wall',c.obstacles=struct('center',[-1;-.4;0],'size',[.2;1;3]);
   case 'earlier_wall',c.obstacles=struct('center',[-.75;-.4;0],'size',[.2;1;3]);
   case 'inward_detour',c.obstacles=struct('center',[-1.4;0;0],'size',[.2;.2;3]);
   case 'reported_three_obstacles'
    settings.radius=1;c.lower(1:2)=[-5;-5];c.upper(1:2)=[5;5];
    c.obstacles(1)=struct('center',[-2;0;0],'size',[.2561810178271044;.3426071459614874;3]);
    c.obstacles(2)=struct('center',[-1;-1;0],'size',[.30979909127171074;.2897987726295555;3]);
    c.obstacles(3)=struct('center',[-1.3;.9;0],'size',[.2087125418252299;.32992642186624027;3]);
  end
  prepared=pf_workflow('circle',settings,c,'if_blocked',false,@disp);plan=prepared.plan;
  assert(isequal(prepared.config.lower,c.lower)&&isequal(prepared.config.upper,c.upper));
  assert(prepared.config.circle_task.tracking_weight==6000&&size(prepared.config.checkpoint_positions,2)>=10);
  assert(strcmp(prepared.config.circle_task.checkpoint_mode,'soft')&&strcmp(plan.verification.checkpoint_mode,'soft'));
  assert(plan.verification.checkpoint_residual>1e-4,'Guide points must be allowed to move.');
  assert(any(prepared.config.circle_task.moved));
  assert(prepared.config.global_planner_robot_radius==c.global_planner_robot_radius);
  if strcmp(name{1},'inward_detour')
   radius=vecnorm(prepared.config.checkpoint_positions(1:2,:)-prepared.config.circle_task.center(1:2));
   assert(any(radius<settings.radius-.05),'Keep inward detours available.');
  end
  assert(max(abs(plan.X(:,end)-[c.start;zeros(6,1)]))<.0502);
  assert(isequal(prepared.stop,plan.X(1:3,end)));
  final=prepared.handle(prepared.finish,[]);near=prepared.handle(prepared.finish-1e-8,[]);
  assert(norm(final.pos_des-near.pos_des)<1e-7);
  ts=unique([0:.01:prepared.finish,prepared.finish]);pos=zeros(3,numel(ts));
  for k=1:numel(ts),s=prepared.handle(ts(k),[]);pos(:,k)=s.pos_des;end
  center=prepared.config.circle_task.center;angle=unwrap(atan2(pos(2,:)-center(2),pos(1,:)-center(1)));
  endpointAngleTolerance=asin(min(1,sqrt(2)*.0502/settings.radius));
  assert(abs(angle(end)-angle(1)-prepared.config.circle_task.requested_sweep)<endpointAngleTolerance);
  assert(-sum(min(diff(angle),0))<.02);
  folder=fullfile(out,name{1});if ~isfolder(folder),mkdir(folder);end
  save(fullfile(folder,'prepared.mat'),'prepared');
  flight=run_rotortm_demo('Scenario','pointmass','Trajectory','circle','PreparedTrajectory',prepared, ...
   'PayloadMass',.07,'CableLength',.5,'PublishROS',false,'ConnectROS',false,'RealTime',false,'Visualize',false,'OutputDir',folder);
  assert(flight.passed);
  history=load(fullfile(folder,'history.mat'),'data','diagnostics');
  actual=[history.data{1}(1:2,:),history.diagnostics.final_state(1:2)];
  theta=unwrap(atan2(actual(2,:)-center(2),actual(1,:)-center(1)));
  actualSweep=theta(end)-theta(1);
  assert(abs(actualSweep-prepared.config.circle_task.requested_sweep)<endpointAngleTolerance+.01);
  report.cases{end+1}=struct('name',name{1},'N',numel(plan.h),'turns',(angle(end)-angle(1))/(2*pi), ...
   'actual_turns',actualSweep/(2*pi),'guide_count',size(prepared.config.checkpoint_positions,2), ...
   'guide_deviation',plan.verification.checkpoint_residual,'moved_guides',nnz(prepared.config.circle_task.moved),'iterations',plan.iterations,'timing',prepared.workflow.timing,'planner_timing',plan.timing, ...
   'endpoint_tracking_error',flight.endpoint_error,'requested_goal_error',flight.requested_goal_error,'flight_passed',flight.passed);
 catch ex
  report.failures{end+1}=struct('name',name{1},'id',ex.identifier,'message',ex.message,'stack',{ex.stack});
 end
 rotortm_write_json(fullfile(out,'validation.json'),report);
end
try
 settings.radius=.6;free=base;free.lower(1)=-2;free.obstacles=struct('center',{},'size',{});
 retained=pf_workflow('circle',settings,free,'if_blocked');
 assert(~retained.workflow.used_polyfly&&~isfield(retained.config,'circle_task'));
 report.checks{end+1}='Unobstructed Circle retains the original reference';
 partial=settings;partial.duration=8;nominal=pf_nominal('circle',partial);
 c=pf_task_config(free,pf_pointmass_setup(.07,.5),nominal);c=pf_reference_route(c,nominal);
 assert(abs(c.circle_task.requested_sweep-2*pi)>.5&&norm(c.goal-nominal.stop)<1e-9);
 report.checks{end+1}='Partial Circle keeps its requested sweep and goal';
 elevatedSettings=settings;elevatedSettings.height=.5;
 elevatedConfig=config;elevatedConfig.upper(3)=1.5;
 elevatedConfig.obstacles=struct('center',[-1;-.4;.5],'size',[.2;1;1.5]);
 elevatedPrepared=pf_workflow('circle',elevatedSettings,elevatedConfig,'if_blocked',false,@disp);
 elevatedPlan=elevatedPrepared.plan;
 assert(elevatedPrepared.workflow.used_polyfly);
 assert(norm(elevatedPlan.X(1:3,1)-[0;0;0])<1e-6);
 assert(max(abs(elevatedPlan.X(:,end)-[0;0;.5;zeros(6,1)]))<.0502);
 elevatedFlight=run_rotortm_demo('Scenario','pointmass','Trajectory','circle','PreparedTrajectory',elevatedPrepared, ...
  'PayloadMass',.07,'CableLength',.5,'PublishROS',false,'ConnectROS',false,'RealTime',false,'Visualize',false,'OutputDir',fullfile(out,'elevated_wall'));
 assert(elevatedFlight.passed);
 report.checks{end+1}='Elevated Circle climbs from (0,0,0), detours at z=0.5 m, and tracks the closed flight';
 report.passed=isempty(report.failures)&&numel(report.cases)==4;
catch ex
 report.failures{end+1}=struct('id',ex.identifier,'message',ex.message,'stack',{ex.stack});
end
rotortm_write_json(fullfile(out,'validation.json'),report);disp(report);
if ~report.passed,error('PolyFly:CircleRegression','Circle regression failed');end
end
