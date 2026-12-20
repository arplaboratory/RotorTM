function report=run_rotortm_demo(varargin)
% RUN_ROTORTM_DEMO Run the upstream MATLAB controllers and dynamics.
% Example: run_rotortm_demo('Scenario','cable3','Trajectory','circle')
parser=inputParser;
addParameter(parser,'Scenario','cable3'); addParameter(parser,'Trajectory','circle');
addParameter(parser,'Radius',1); addParameter(parser,'Period',10); addParameter(parser,'Duration',10); addParameter(parser,'Height',0);
addParameter(parser,'Path',[]); addParameter(parser,'TimeLimit',[]); addParameter(parser,'PublishROS',true);
addParameter(parser,'Visualize',true); addParameter(parser,'ConnectROS',true); addParameter(parser,'RealTime',true);
addParameter(parser,'WallTimeLimit',Inf); addParameter(parser,'HistorySeconds',Inf);
addParameter(parser,'PlannerConfig',[]);addParameter(parser,'PreparedTrajectory',[]);
addParameter(parser,'PayloadMass',[]);addParameter(parser,'CableLength',[]);
addParameter(parser,'WaitForDepthView',false);
addParameter(parser,'NativeViewer',false);
addParameter(parser,'OutputDir',''); addParameter(parser,'InitialSlack',false); parse(parser,varargin{:}); args=parser.Results;
root=rotortm_add_paths; previous=cd(root); cwdCleanup=onCleanup(@() cd(previous));
% Persistent controller/dynamics state must not leak between independent runs.
clear hybrid_cooperative_rigidbody_pl_transportationEOM single_payload_geometric_controller cooperative_suspended_payload_controller
clear cooperative_attitude_controller cooperative_payload_controller
setup=rotortm_load_scenario(args.Scenario);
if ~isempty(args.PayloadMass)||~isempty(args.CableLength)
 assert(strcmp(args.Scenario,'pointmass'),'PolyFly:Scenario','Physical overrides require pointmass');
 setup=pf_pointmass_setup(args.PayloadMass,args.CableLength);
end
params=setup.payload_params;
if args.InitialSlack
 assert(strcmp(params.mechanism_type,'Cable'),'RotorTM:SlackFixture','Slack fixture requires cables');
 rotation=QuatToRot(setup.start(4:7))';
 for k=1:params.nquad
  setup.robots{k}=setup.start(1:3)+rotation*params.rho_vec_list(:,k)+[0;0;0.8*params.cable_length(k)];
 end
end
plannerConfig=[];
if strcmpi(args.Trajectory,'polyfly'),plannerConfig=pf_configuration(args.PlannerConfig,setup);end
prepared=args.PreparedTrajectory;sceneConfig=[];
if isempty(prepared)
 [traj,stop,finish,plan]=rotortm_trajectory(args.Trajectory,setup.start,args.Radius,args.Period,args.Duration,args.Path,plannerConfig,args.Height);
 if ~isempty(plan),sceneConfig=plan.config;end
else
 assert(strcmp(args.Scenario,'pointmass')&&~prepared.workflow.preview_only,'PolyFly:Prepared','A verified pointmass plan is required');
 assert(norm(prepared.start-setup.start(1:3))<1e-9&&abs(prepared.config.mass_load-params.mass)<1e-12&&abs(prepared.config.cable_length-params.cable_length)<1e-12,'PolyFly:PreparedMismatch','Physical parameters changed; plan again');
 traj=prepared.handle;stop=prepared.stop;finish=prepared.finish;plan=prepared.plan;sceneConfig=prepared.config;
end
if ~isempty(plan)
 stop=plan.X(1:3,end);
 if ~isempty(prepared),prepared.stop=stop;end
end
scenePlan=struct('config',sceneConfig,'time',[0;finish]);
if isempty(args.TimeLimit), args.TimeLimit=finish+30; end
if isempty(args.OutputDir)
 args.OutputDir=fullfile(root,'results',version('-release'),[char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '_' args.Scenario '_' args.Trajectory]);
end
if ~isfolder(args.OutputDir), mkdir(args.OutputDir); end
args.OutputDir=char(java.io.File(args.OutputDir).getCanonicalPath());
if ~isempty(plan),save(fullfile(args.OutputDir,'plan.mat'),'plan');end
if args.PublishROS && args.ConnectROS, rotortm_connect_ros; end
scenePublishers={};sceneMessages={};depthFrame=[];initialFrame=[];
if ~isempty(sceneConfig)&&args.PublishROS
 pf_clear_visualization;
 sketch=struct('start',sceneConfig.start,'goal',sceneConfig.goal,'waypoints',zeros(3,0),'guide',[sceneConfig.start,stop]);
 if ~isempty(prepared)&&~isempty(prepared.nominal)
  sketch=pf_input_sketch(prepared.workflow.source_kind,prepared.nominal.settings,stop);
 end
 camera=pf_depth_camera(sceneConfig);
 [depthFrame,primeDepthFrame]=pf_depth_stream(camera);
 initialFrame=@(state)primeDepthFrame(state(7:9),state(13:16),args.WaitForDepthView);
 [scenePublishers,sceneMessages]=pf_publish_scene(scenePlan,traj,sketch);
end
viewer=[];
if args.NativeViewer
 assert(~isempty(prepared)&&~args.PublishROS,'PolyFly:Viewer','Use a prepared point-mass trajectory without ROS.');
 viewer=PolyFlyViewer(prepared);
 initialFrame=@(state)viewer.record(0,state);
end
options=struct('TimeLimit',args.TimeLimit,'MinRunTime',finish,'StopAtGoal',true, ...
 'RealTime',args.RealTime,'PublishROS',args.PublishROS,'PublishDesiredPath',isempty(sceneConfig),'WallTimeLimit',args.WallTimeLimit, ...
 'HistorySeconds',args.HistorySeconds,'MaxPathPoints',2000,'InitialFrameHook',initialFrame,'FrameHook',@record_frame);
if isfinite(args.WallTimeLimit), options.StopAtGoal=false; end
bufferTime=[]; bufferState=[]; bufferDesired=[]; segment=0; lastFlush=0; lastResource=-Inf; lastFrameWall=0;
errorSum=0; sampleCount=0; maxError=0; maxQuaternionError=0; maxCableExcess=0;
cableTransitions=0; previousSlack=[]; resources=[]; lastWarning=''; lastwarn('');
resourceFile=fopen(fullfile(args.OutputDir,'resources.csv'),'w');
resourceCleanup=onCleanup(@() fclose(resourceFile));
fprintf(resourceFile,'wall_seconds,simulation_seconds,working_set_bytes,cpu_seconds,last_frame_age_seconds\n');
try
 if strcmp(params.mechanism_type,'Rigid Link')
  runner=@rigid_links_test_trajectory;
 elseif params.nquad==1
  runner=@hybrid_test_trajectory;
 else
  runner=@cooperative_hybrid_test_trajectory;
 end
 [data,desired,times,code,diagnostics]=runner(setup.robots,setup.start,stop,args.Visualize,traj,params,setup.quad,options);
 flush_segment;
 final=diagnostics.final_state; finalDesired=traj(diagnostics.final_time,[]);
 report=struct('release',version('-release'),'version',version,'scenario',setup.name,'trajectory',args.Trajectory, ...
 'status',diagnostics.status,'termination_code',code,'trajectory_finish',finish,'simulation_seconds',diagnostics.final_time, ...
 'wall_seconds',diagnostics.wall_seconds,'rmse',sqrt(errorSum/max(1,sampleCount)), ...
 'max_position_error',maxError,'endpoint_error',norm(final(1:3)-stop), ...
 'final_speed',norm(final(4:6)),'final_tracking_error',norm(final(1:3)-finalDesired.pos_des), ...
 'max_quaternion_norm_error',maxQuaternionError,'max_cable_excess',maxCableExcess, ...
 'cable_transitions',cableTransitions,'samples',sampleCount,'fixture',setup.fixture,'output_dir',args.OutputDir);
 [lastWarning,warningId]=lastwarn; report.warning=lastWarning; report.warning_id=warningId;
 if ~isempty(sceneConfig)
  report.requested_goal_error=norm(final(1:3)-sceneConfig.goal);
  report.planned_endpoint_offset=norm(stop-sceneConfig.goal);
 end
 report.goal_pass=diagnostics.final_time>=finish && report.endpoint_error<0.001 && report.final_speed<0.001;
 report.soak_pass=strcmp(report.status,'wall_duration_reached') && report.wall_seconds>=args.WallTimeLimit;
 report.passed=(report.goal_pass || report.soak_pass) && report.max_quaternion_norm_error<1e-3 && report.max_cable_excess<=5e-3 && ~strcmp(report.status,'collision');
 if ~isempty(sceneConfig)
  audit=pf_audit_flight(data,times,diagnostics,scenePlan,setup,traj);
  save(fullfile(args.OutputDir,'collision_controls.mat'),'audit');
  report.polyfly=rmfield(audit,{'time','gaps','thrust','moments','saturated'});
  if ~isempty(plan),report.planner=struct('source_commit',plan.config.source_commit,'status',plan.solver_status,'seconds',plan.solve_seconds,'verification',plan.verification);end
  if ~isempty(prepared),report.workflow=prepared.workflow;end
  report.passed=report.passed&&audit.passed;
 end
 save(fullfile(args.OutputDir,'history.mat'),'data','desired','times','diagnostics','args','setup','report','plan','prepared','-v7.3');
 rotortm_write_json(fullfile(args.OutputDir,'summary.json'),report);
 if ~isempty(viewer),viewer.finish(report.passed);end
catch exception
 if ~isempty(viewer),viewer.finish(false);end
 flush_segment;
 report=struct('release',version('-release'),'scenario',setup.name,'trajectory',args.Trajectory, ...
  'status','failed','passed',false,'identifier',exception.identifier,'message',exception.message,'stack',{exception.stack});
 rotortm_write_json(fullfile(args.OutputDir,'summary.json'),report);
 rethrow(exception);
end
 function record_frame(time,state,reference,wall)
  e=norm(state(1:3)-reference.pos_des); errorSum=errorSum+e^2; sampleCount=sampleCount+1; maxError=max(maxError,e);
  bufferTime(end+1)=time; bufferState(:,end+1)=state; bufferDesired(:,end+1)=[reference.pos_des;reference.vel_des];
  if strcmp(params.payload_type,'Point Mass')
   quaternion=state(13:16); distances=norm(state(7:9)-state(1:3));
  else
   quaternion=state(7:10);
   if strcmp(params.mechanism_type,'Cable')
    qstates=reshape(state(14:end),13,params.nquad);
    distances=vecnorm(qstates(1:3,:)-(state(1:3)+QuatToRot(quaternion)'*params.rho_vec_list),2,1);
    quaternion=[quaternion;reshape(qstates(7:10,:),[],1)];
   end
  end
  if ~isempty(sceneConfig)
   [centers,rotations,half]=pf_actual_geometry(state,sceneConfig);
   assert(all(pf_clearances(centers,rotations,half,sceneConfig)>0),'PolyFly:ActualCollision','Actual system intersects obstacle at t=%g',time);
  end
  if ~isempty(sceneConfig)&&args.PublishROS&&mod(sampleCount,20)==1
   send(scenePublishers{1},sceneMessages{1});send(scenePublishers{2},sceneMessages{2});
  end
  if ~isempty(depthFrame)
   depthFrame(time,state(7:9),state(13:16));
  end
  if ~isempty(viewer),viewer.record(time,state);end
  quaternion=reshape(quaternion,4,[]);
  maxQuaternionError=max(maxQuaternionError,max(abs(vecnorm(quaternion)-1)));
  if strcmp(params.mechanism_type,'Cable')
   maxCableExcess=max(maxCableExcess,max(distances-params.cable_length));
   slack=distances<params.cable_length-1e-4;
   if ~isempty(previousSlack), cableTransitions=cableTransitions+sum(slack~=previousSlack); end
   previousSlack=slack;
  end
  if wall-lastResource>=1
   frameGap=wall-lastFrameWall;
   if args.PublishROS && sampleCount>1 && frameGap>5
    error('RotorTM:PublishGap','No simulation publication for %.3f seconds',frameGap);
   end
   bytes=NaN;cpu=NaN;
   if ispc
    proc=System.Diagnostics.Process.GetCurrentProcess(); proc.Refresh();
    bytes=double(proc.WorkingSet64);cpu=proc.TotalProcessorTime.TotalSeconds;
   end
   fprintf(resourceFile,'%.6f,%.6f,%.0f,%.6f,%.6f\n',wall,time,bytes,cpu,wall-lastFrameWall);
   lastResource=wall;
  end
  lastFrameWall=wall;
  if wall-lastFlush>=60, flush_segment; lastFlush=wall; end
 end
 function flush_segment
  if isempty(bufferTime), return; end
  segment=segment+1;
  segmentTime=bufferTime; segmentState=bufferState; segmentDesired=bufferDesired;
  save(fullfile(args.OutputDir,sprintf('segment_%04d.mat',segment)),'segmentTime','segmentState','segmentDesired');
  bufferTime=[]; bufferState=[]; bufferDesired=[];
 end
end
