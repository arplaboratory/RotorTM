function plan=pf_plan(c,progress)
if nargin<2,progress=@(~)[];end
totalClock=tic;preparationClock=tic;
% MATLAB port of PolyFly planner.py, commit fd89bf9.
% Retains triple-integrator, variable segment time, jerk-difference cost,
% and separate dual polytope separation constraints for all three components.
pf_setup;import casadi.*
progress('Preparing PolyFly planner...');
validateattributes(c.margin,{'numeric'},{'scalar','positive','finite'});
for o=c.obstacles
 assert(all(isfinite([o.center;o.size]))&&all(o.size>0),'PolyFly:Obstacle','Invalid obstacle geometry');
end
for endpoint={c.start}
 [centers,R,half]=pf_geometry([endpoint{1};zeros(6,1)],c);
 assert(all(pf_clearances(centers,R,half,c)>0),'PolyFly:BlockedEndpoint','System endpoint intersects obstacle');
end
kind='polyfly';if isfield(c,'task_kind'),kind=c.task_kind;end
if ~strcmp(kind,'circle')&&isfield(c,'circle_task')
 c=pf_reset_task_data(c);
end
c.task_kind=kind;
isCircle=strcmp(kind,'circle')&&isfield(c,'circle_task');
if isfield(c,'seed_path'),seed=c.seed_path;else,seed=pf_seed(c);end
assert(size(seed,2)>1&&sum(vecnorm(diff(seed,1,2)))>1e-6,'PolyFly:EmptySeed','No nontrivial route');
N=c.horizon;
arc=[0,cumsum(vecnorm(diff(seed,1,2)))];init=interp1(arc',seed',linspace(0,arc(end),N+1)','linear')';
trackingTarget=init;trackingWeight=c.Qi;
if isCircle
 assert(isequal(size(c.circle_task.reference_positions),size(init)),'PolyFly:TaskReference','Task reference must match the state nodes.');
 trackingTarget=c.circle_task.reference_positions;trackingWeight=c.circle_task.tracking_weight;
end
[insideTube,tubeDistances,active]=pf_source_selection(c,init);
preparationSeconds=toc(preparationClock);modelClock=tic;
progress(sprintf('Building optimization model: N=%d, %d obstacles...',N,numel(c.obstacles)));
op=Opti;X=op.variable(9,N+1);U=op.variable(3,N);h=op.variable(N,1);
% Source state bounds apply to nodes 1:N, with no additional velocity reserve.
lower=repmat(c.lower,1,N);upper=repmat(c.upper,1,N);
bounded=X(:,1:N);op.subject_to(bounded(:)>=lower(:));op.subject_to(bounded(:)<=upper(:));
op.subject_to(U(:)>=-c.jerk_limit);op.subject_to(U(:)<=c.jerk_limit);
op.subject_to(h>=c.min_dt);op.subject_to(h<=c.max_dt);
op.subject_to(X(:,1)==[c.start;zeros(6,1)]);
goal=[c.goal;zeros(6,1)];op.subject_to(X(:,end)>=goal-.05);op.subject_to(X(:,end)<=goal+.05);
op.subject_to(X(7:8,1)==0);op.subject_to(X(4:8,end)==0);
% Circle intermediate points guide the reference and initialization only.
op.subject_to(U(:,1)==0);op.subject_to(U(:,end)==0);
% Preserve the direction of the requested Circle task.
if isCircle
 radial=X(1:2,:)-repmat(c.circle_task.center(1:2),1,N+1);
 advance=c.circle_task.direction*(radial(1,:).*X(5,:)-radial(2,:).*X(4,:));
 op.subject_to(advance>=0);
end
dh=h(2:end)-h(1:end-1);op.subject_to(dh>=-0.05);op.subject_to(dh<=0.05);
for k=1:N,op.subject_to(X(:,k+1)==pf_step(X(:,k),U(:,k),h(k)));end
op.set_initial(X,[init;zeros(6,N+1)]);op.set_initial(U,0);op.set_initial(h,0.15);
% Source collision constraints use the N interval start nodes.
Xs=X(:,1:N);M=N;seedSamples=init(:,1:N);
A=[eye(3);-eye(3)];
allCenters=cell(M,3);allRotations=allCenters;allHalf=allCenters;seedCenters=allCenters;seedRotations=allCenters;
for k=1:M
 [centers,Rs,halves]=pf_geometry(Xs(:,k),c);allCenters(k,:)=centers;allRotations(k,:)=Rs;allHalf(k,:)=halves;
 [cn,rn]=pf_geometry([seedSamples(:,k);zeros(6,1)],c);seedCenters(k,:)=cn;seedRotations(k,:)=rn;
end
for b=1:numel(c.obstacles)
 obs=c.obstacles(b);B=[obs.center+obs.size/2;-obs.center+obs.size/2];
 for component=1:3
  lam=op.variable(6,M);mu=op.variable(6,M);
  li=zeros(6,M);mi=li;
  for k=find(active(b,:))
   op.subject_to(lam(:,k)>=0);op.subject_to(mu(:,k)>=0);
   center=allCenters{k,component};R=allRotations{k,component};half=allHalf{k,component};
   op.subject_to(-[half;half]'*mu(:,k)+(A*center-B)'*lam(:,k)>=c.margin);
   op.subject_to(A'*mu(:,k)+R'*A'*lam(:,k)==0);
   normal=A'*lam(:,k);op.subject_to(normal'*normal<=1);
   cn=seedCenters(k,:);rn=seedRotations(k,:);hn=allHalf(k,:);
   axes=A';gap=zeros(6,1);
   for axis=1:6
    n=axes(:,axis);
    gap(axis)=n'*(cn{component}-obs.center)-abs(n)'*(obs.size/2)-abs(rn{component}'*n)'*hn{component};
   end
   [~,axis]=max(gap);n=axes(:,axis);local=-rn{component}'*n;
   li(:,k)=[max(n,0);max(-n,0)];mi(:,k)=[max(local,0);max(-local,0)];
  end
  op.set_initial(lam,li);op.set_initial(mu,mi);
 end
end
cost=trackingWeight/N*sumsqr(X(1:3,:)-trackingTarget)+c.Qu/N*sumsqr(U(:,2:end)-U(:,1:end-1))+c.Qtime/N*sum(h);
op.minimize(cost);
options=struct('print_level',0,'max_iter',c.solver_max_iterations,'tol',1e-7,'acceptable_tol',1e-4);
op.solver('ipopt',struct('expand',true,'print_time',false),options);
modelSeconds=toc(modelClock);
progress('Solving trajectory with IPOPT...');clock=tic;
try
 sol=op.solve;
catch ex
 error('PolyFly:SolverFailed','IPOPT failed; no simulation started. %s',ex.message);
end
solveSeconds=toc(clock);stats=sol.stats;
plan=struct('X',full(sol.value(X)),'U',full(sol.value(U)),'h',full(sol.value(h)), ...
 'config',c,'seed',seed,'cost',full(sol.value(cost)),'solver_status',stats.return_status, ...
 'iterations',stats.iter_count,'solve_seconds',solveSeconds,'casadi_version',casadi.CasadiMeta.version, ...
 'solver_options',options,'solver_iteration_budget',options.max_iter,'inside_tube',insideTube,'tube_distances',tubeDistances,'active_obstacle_nodes',active);
plan.time=[0;cumsum(plan.h)];
progress(sprintf('Optimization finished (%d iterations, %.2f s). Checking collisions...',plan.iterations,solveSeconds));
verifyClock=tic;plan.verification=pf_verify_plan(plan);verificationSeconds=toc(verifyClock);
plan.timing=struct('preparation_seconds',preparationSeconds,'model_seconds',modelSeconds,'solve_seconds',solveSeconds, ...
 'verification_seconds',verificationSeconds,'total_seconds',toc(totalClock));
end
