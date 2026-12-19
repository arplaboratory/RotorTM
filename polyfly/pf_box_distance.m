function distance=pf_box_distance(center,R,half,obs)
% Independent convex closest-points QP, for verifying dual collision constraints.
gap=pf_box_clearance(center,R,half,obs);
if gap<=0,distance=gap;return;end
D=[R,-eye(3)];delta=center-obs.center;
persistent hasQP options
if isempty(hasQP),hasQP=~isempty(which('quadprog')) && license('test','Optimization_Toolbox');end
if ~hasQP
 distance=pf_separated_distance(D,delta,[half;obs.size/2]);
 return
end
if isempty(options),options=optimoptions('quadprog','Display','off','OptimalityTolerance',1e-10,'ConstraintTolerance',1e-10);end
[z,~,flag]=quadprog(2*(D'*D),2*D'*delta,[],[],[],[],-[half;obs.size/2],[half;obs.size/2],[],options);
assert(flag>0,'PolyFly:DistanceQP','Independent distance QP failed');
distance=norm(D*z+delta);
end
