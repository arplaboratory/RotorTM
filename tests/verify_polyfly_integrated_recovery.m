function directPrepared=verify_polyfly_integrated_recovery
directPrepared=[];
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);rotortm_add_paths;
out=fullfile(root,'results','polyfly_user_decisions','integrated_recovery');if ~isfolder(out),mkdir(out);end
report=struct('passed',false,'checks',{{}},'cases',{{}},'failures',{{}});
try
 previous=cd(root);cleanup=onCleanup(@()cd(previous));pf_setup;
 settings=struct('start',[0;0;0],'radius',.6,'period',20,'duration',16, ...
  'path',[0 0 0;.5 0 .15;2.5 0 0],'mass',.07,'length',.5,'initial_slack',false);
 c=pf_configuration([],pf_pointmass_setup(.07,.5));
 assert(c.horizon==80&&c.upper(4)==.6&&c.upper(7)==.4&&c.jerk_limit==.8);
 assert(c.margin==.2&&c.min_dt==.01&&c.max_dt==.3&&isinf(c.tube_distance));
 assert(c.solver_max_iterations>1000);
 report.checks{end+1}='integrated parameters, flexible iteration budget, source acceptance tolerance';
 a=c;a.obstacles=struct('center',{},'size',{});
 synthetic=struct('config',a,'X',zeros(9,2),'U',[.8000125874;0;0],'h',.1,'time',[0;.1]);
 synthetic.X(:,2)=pf_step(synthetic.X(:,1),synthetic.U,.1);
 diagnostic=pf_verify_plan(synthetic);assert(diagnostic.passed&&diagnostic.bound_violation>1e-5);
 report.checks{end+1}='small bound violations are diagnostic rather than extra execution gates';
 nominal=pf_nominal('circle',settings);assert(norm(nominal.stop)<1e-10);
 free=pf_workflow('circle',settings,a,'if_blocked');assert(~free.workflow.used_polyfly);
 report.checks{end+1}='unobstructed Circle preview and direct execution retained';
 clearMinimum=pf_workflow('minimum_derivative',settings,a,'if_blocked');
 assert(~clearMinimum.workflow.used_polyfly&&~clearMinimum.workflow.source_check.blocked);
 forcedMinimum=pf_workflow('minimum_derivative',settings,a,'always');
 assert(forcedMinimum.workflow.used_polyfly&&forcedMinimum.workflow.replanned);
 report.checks{end+1}='clear Min Derivative retained or replanned according to policy';
 long=settings;long.radius=2.2;nominalLong=pf_nominal('circle',long);
 longInput=a;longInput.lower(1:2)=[-5;-4];longInput.upper(1:2)=[5;4];
 longConfig=pf_task_config(longInput,pf_pointmass_setup(.07,.5),nominalLong);
 longConfig=pf_reference_route(longConfig,nominalLong);assert(longConfig.horizon>180);
 report.checks{end+1}='Circle adaptation no longer has the arbitrary 180-interval cap';
 ui=PolyFlyWorkbench('off');uiCleanup=onCleanup(@()delete(ui.Window));
 assert(ui.Horizon.Value==80&&ui.Speed.Value==.6&&ui.Margin.Value==.2);
 ui.Trajectory.Value='circle';ui.kindChanged;
 guide=findall(ui.Axes,'Tag','pf_guide');assert(~isempty(guide)&&strcmp(guide.LineStyle,'--'));
 ui.Horizon.Value=200;[~,uiConfig]=ui.inputs;assert(uiConfig.horizon==200);
 report.checks{end+1}='integrated live GUI and unrestricted N input';
 forestOptions=struct('seed',42,'count',3,'min_size',.2,'max_size',.35,'spacing',.15);
 [forest,forestMeta]=generate_forest_matlab(c,forestOptions);again=generate_forest_matlab(c,forestOptions);
 assert(isequal(forest,again)&&numel(forest)==3);report.forest=forestMeta;
 report.checks{end+1}='integrated Forest generation and reproducible seed';
 saveProgress;
 % Reproduce the user's closed Circle and the wall crossing its nominal path.
 wall=c;wall.lower(1)=-2;wall.obstacles=struct('center',[-.6;0;0],'size',[.2;2;3]);
 attemptCase('circle_user_wall','circle',wall,true);
 % Also verify the prior integration's Min Derivative and direct entry points.
 attemptCase('minimum_single','minimum_derivative',c,true);
 attemptCase('polyfly_single','polyfly',c,false);
 report.passed=isempty(report.failures);
catch ex
 report.failures{end+1}=struct('id',ex.identifier,'message',ex.message,'stack',{ex.stack});
end
saveProgress;disp(report);
if ~report.passed,error('PolyFly:RecoveryCheck','Integrated recovery check failed; see validation.json');end
 function saveProgress
  rotortm_write_json(fullfile(out,'validation.json'),report);
 end
 function attemptCase(name,kind,config,flight)
  try,runCase(name,kind,config,flight);catch caseError
   report.failures{end+1}=struct('case',name,'id',caseError.identifier,'message',caseError.message,'stack',{caseError.stack});saveProgress;
  end
 end
 function runCase(name,kind,config,flight)
  entry=struct('name',name,'planned',false,'flight_attempted',flight,'flight_passed',[]);
  if ~strcmp(kind,'polyfly')
   referenceNominal=pf_nominal(kind,settings);task=pf_task_config(config,pf_pointmass_setup(.07,.5),referenceNominal);
   task=pf_reference_route(task,referenceNominal);rotortm_write_json(fullfile(out,[name '_task.json']),task);
  end
  prepared=pf_workflow(kind,settings,config,'if_blocked');
  assert(prepared.workflow.used_polyfly);
  assert(prepared.plan.solver_options.acceptable_tol==1e-4&&~isfield(prepared.plan.solver_options,'max_cpu_time'));
  if strcmp(kind,'circle')
   assert(norm(prepared.config.goal)<1e-10&&size(prepared.config.checkpoint_positions,2)>0);
   assert(sum(vecnorm(diff(prepared.plan.X(1:3,:),1,2)))>1);
  end
  assert(max(abs(prepared.plan.X(:,end)-[prepared.config.goal;zeros(6,1)]))<.0502);
  folder=fullfile(out,name);if ~isfolder(folder),mkdir(folder);end
  save(fullfile(folder,'prepared.mat'),'prepared');
  if strcmp(kind,'polyfly'),directPrepared=prepared;end
  entry.planned=true;entry.N=numel(prepared.plan.h);entry.duration=prepared.finish;
  entry.verification=prepared.plan.verification;entry.iterations=prepared.plan.iterations;
  report.cases{end+1}=entry;saveProgress;
  if flight
   result=run_rotortm_demo('Scenario','pointmass','Trajectory',kind,'PreparedTrajectory',prepared, ...
    'PayloadMass',.07,'CableLength',.5,'PublishROS',false,'ConnectROS',false,'RealTime',false, ...
    'Visualize',false,'OutputDir',folder);
   entry.flight_passed=result.passed;entry.rmse=result.rmse;entry.max_position_error=result.max_position_error;
   entry.endpoint_error=result.endpoint_error;entry.clearance=result.polyfly.min_clearance_lower_bound;
   report.cases{end}=entry;saveProgress;
   assert(result.passed,'PolyFly:RecoveryFlight','Flight failed: %s',name);
  end
 end
end
