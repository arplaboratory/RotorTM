function verify_polyfly_source_decisions
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);rotortm_add_paths;
out=fullfile(root,'results','polyfly_user_decisions');if ~isfolder(out),mkdir(out);end
previous=cd(root);cleanup=onCleanup(@()cd(previous));
report=struct('passed',false,'checks',{{}});
try
 setup=pf_pointmass_setup(.07,.5);base=pf_configuration([],setup);
 request=base;request.lower(1)=0;request.upper(1)=3;request.global_planner_robot_radius=.07;
 c=pf_task_config(request,setup,[]);
 assert(isequal(c.lower,request.lower)&&isequal(c.upper,request.upper)&&c.global_planner_robot_radius==.07);
 report.checks{end+1}='U02/U04: preserve supplied position bounds and A* radius';
 a=base;a.obstacles=struct('center',{},'size',{});a.horizon=1;a.goal=zeros(3,1);
 point=[.01;-.02;.03];p=struct('config',a,'X',[[point;zeros(6,1)],[point;zeros(6,1)]],'U',zeros(3,1),'h',.1,'time',[0;.1]);
 near=pf_reference(.1-1e-9,[],p);held=pf_reference(.1,[],p);
 assert(norm(near.pos_des-held.pos_des)<1e-12&&isequal(held.pos_des,point)&&norm(held.pos_des-a.goal)>.01);
 d=pf_verify_plan(p);assert(d.passed&&d.endpoint_residual==.03);
 report.checks{end+1}='U01: source terminal deviation remains allowed; no position snap at terminal hold';
 [~,R]=pf_geometry([zeros(6,1);1;0;-9.81],base);
 assert(all(isfinite(R{2}),'all')&&abs(R{2}(1,1)-sqrt(1e-5))<1e-14);
 [~,R]=pf_geometry(zeros(9,1),base);
 assert(abs(R{2}(1,1)-sqrt(1+1e-5))<1e-14&&abs(R{2}(2,2)+1/sqrt(1+1e-5))<1e-14);
 report.checks{end+1}='U06: cable-frame entries match the source 1e-5 formula';
 settings=struct('start',[0;0;0],'radius',.6,'period',20,'duration',16,'path',[0 0 0;.5 0 .15;2.5 0 0], ...
  'mass',.07,'length',.5,'initial_slack',false);
 stale=base;stale.task_kind='circle';stale.seed_path=[base.start,base.goal];
 stale.checkpoint_positions=[9;9;9];stale.checkpoint_indices=3;
 stale.circle_task=struct('reference_positions',zeros(3,base.horizon+1),'tracking_weight',6000,'center',[-.6;0;0],'direction',1);
 nominal=pf_nominal('minimum_derivative',settings);
 c=pf_task_config(stale,setup,nominal);
 assert(strcmp(c.task_kind,'minimum_derivative')&&~any(isfield(c,{'circle_task','seed_path','checkpoint_positions','checkpoint_indices'})));
 c=pf_reference_route(c,nominal);
 assert(~isfield(c,'circle_task')&&~isfield(c,'checkpoint_positions')&&strcmp(c.reference_task.waypoint_mode,'soft'));
 assert(isequal(c.reference_task.requested_waypoints,settings.path'));
 report.checks{end+1}='U03/U07: Min Derivative keeps soft waypoint metadata; no hard waypoint equalities or leaked Circle data';
 direct=stale;direct.task_kind='polyfly';direct.goal=[.3;0;0];direct.horizon=20;
 direct.global_planner_robot_radius=.07;direct.obstacles=struct('center',{},'size',{});
 plan=pf_plan(direct,@disp);
 assert(~any(isfield(plan.config,{'circle_task','checkpoint_positions','seed_path'}))&&plan.config.global_planner_robot_radius==.07);
 assert(max(abs(plan.X(:,end)-[direct.goal;zeros(6,1)]))<.0502);
 report.checks{end+1}='U04/U07: low-level planner ignores stale Circle task data and preserves the explicit radius';
 manual=base;manual.seed_path=[base.start,base.goal];manual=pf_task_config(manual,setup,[]);
 assert(isfield(manual,'seed_path'));
 ui=PolyFlyWorkbench('off');uiCleanup=onCleanup(@()delete(ui.Window));
 assert(isequal(ui.WorkspaceTable.Data,[-5 18;-5 5;base.lower(3) base.upper(3)]));
 ui.Trajectory.Value='circle';ui.kindChanged();
 assert(isequal(ui.WorkspaceTable.Data,[-5 5;-5 5;base.lower(3) base.upper(3)]));
 bounds=ui.WorkspaceTable.Data;bounds(1,:)=[0,3];ui.WorkspaceTable.Data=bounds;
 [~,fromUi]=ui.inputs;assert(fromUi.lower(1)==0&&fromUi.upper(1)==3);
 ui.Trajectory.Value='polyfly';ui.kindChanged();ui.Goal.Value='2 0 0.389';
 bounds=ui.WorkspaceTable.Data;bounds(1,:)=[0,3];ui.WorkspaceTable.Data=bounds;
 [~,fromUi]=ui.inputs;assert(fromUi.lower(1)==0&&fromUi.upper(1)==3);
 report.checks{end+1}='U02 GUI: each task workspace is editable and preserved';
 report.passed=true;
catch ex
 report.error=struct('id',ex.identifier,'message',ex.message,'stack',{ex.stack});
end
rotortm_write_json(fullfile(out,'source_decisions_validation.json'),report);disp(report);
if ~report.passed,error('PolyFly:SourceDecisions','Source decision checks failed');end
end
