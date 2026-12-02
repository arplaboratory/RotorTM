function diagnostics=pf_verify_plan(plan)
% Report numerical residuals; retain the requested independent collision audit.
clock=tic;c=plan.config;residual=0;
for k=1:numel(plan.h),residual=max(residual,norm(pf_step(plan.X(:,k),plan.U(:,k),plan.h(k))-plan.X(:,k+1),Inf));end
minimum=inf(1,3);minimumDistance=minimum;boundViolation=0;finite=true;
times=unique([0:c.verify_dt:plan.time(end),plan.time']);
for t=times
 s=pf_reference(t,[],plan);x=[s.pos_des;s.vel_des;s.acc_des];
 finite=finite&&all(isfinite([x;s.jrk_des]));
 if ~finite,break;end
 [centers,R,half]=pf_geometry(x,c);
 for b=1:numel(c.obstacles)
  for component=1:3
   gap=pf_box_clearance(centers{component},R{component},half{component},c.obstacles(b));
   minimum(component)=min(minimum(component),gap);
   if gap>0&&gap<c.margin,distance=pf_box_distance(centers{component},R{component},half{component},c.obstacles(b));else,distance=gap;end
   minimumDistance(component)=min(minimumDistance(component),distance);
  end
 end
 boundViolation=max([boundViolation;x-c.upper;c.lower-x;abs(s.jrk_des)-c.jerk_limit]);
end
endpoint=max(norm(plan.X(:,1)-[c.start;zeros(6,1)],Inf),norm(plan.X(:,end)-[c.goal;zeros(6,1)],Inf));
checkpointResidual=0;checkpointCount=0;checkpointMode='none';
if isfield(c,'circle_task')
 checkpointMode='legacy';
 if isfield(c.circle_task,'checkpoint_mode'),checkpointMode=c.circle_task.checkpoint_mode;end
end
if isfield(c,'checkpoint_positions')
 checkpointCount=size(c.checkpoint_positions,2);
 if checkpointCount>0,checkpointResidual=max(abs(plan.X(1:3,c.checkpoint_indices)-c.checkpoint_positions),[],'all');end
end
diagnostics=struct('checkpoint_residual',checkpointResidual,'checkpoint_count',checkpointCount,'checkpoint_mode',checkpointMode, ...
 'dynamics_residual',residual,'endpoint_residual',endpoint,'bound_violation',boundViolation, ...
 'min_clearance_lower_bound',minimum,'min_verified_distance',minimumDistance,'margin_satisfied',all(minimumDistance>=c.margin), ...
 'sample_dt',c.verify_dt,'method','dense sampled geometry; not a continuous collision proof');
diagnostics.elapsed_seconds=toc(clock);diagnostics.sample_count=numel(times);
diagnostics.passed=finite&&all(minimumDistance>0);
assert(diagnostics.passed,'PolyFly:InvalidPlan','Independent collision check failed: nonfinite reference or physical overlap; clearance=%s',mat2str(minimumDistance));
end
