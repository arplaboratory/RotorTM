function [handle,stop,finish,plan]=rotortm_trajectory(kind,start,radius,period,duration,path,plannerConfig,height)
plan=[];if nargin<7,plannerConfig=[];end
if nargin<8||isempty(height),height=0;end
switch lower(char(kind))
 case 'circle'
  clear circle
  [~,stop]=circle([],[],start(1:3),radius,period,duration,height);
  info=rotortm_trajectory_info();
  finish=info.finish; handle=@circle;
 case 'minimum_derivative'
  clear min_snap_traj_generator
  if isempty(path), path=start(1:3)'+[0 0 0;0.5 0 0.25;0.5 0.5 0.25;0 0.5 0]; end
  assert(norm(path(1,:)'-start(1:3))<1e-9,'RotorTM:PathStart','Path must begin at payload initial position');
  n=size(path,1);
  settings=struct('max_diff',6,'max_exponent',11,'max_vel',2,'max_acc',4,'dim',3,'num_coeff',12, ...
   'total_traj_num',n-1,'cor_wid',0.5,'nc',10,'pt_num',n,'cor_constraint',false,'max_iteration',300);
  finish=sum(allocate_time(path,settings.max_vel,settings.max_acc));
  min_snap_traj_generator([],[],path,settings);
  stop=path(end,:)'; handle=@min_snap_traj_generator;
 case 'polyfly'
  assert(~isempty(plannerConfig),'PolyFly:Configuration','PolyFly requires its physical configuration');
  plan=pf_plan(plannerConfig);stop=plan.X(1:3,end);finish=plan.time(end);
  handle=@(t,s)pf_reference(t,s,plan);
 otherwise
  error('RotorTM:UnknownTrajectory','Choose circle, minimum_derivative or polyfly');
end
end
