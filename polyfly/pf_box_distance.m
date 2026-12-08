function distance=pf_box_distance(center,R,half,obs)
% Independent convex closest-points QP, for verifying dual collision constraints.
gap=pf_box_clearance(center,R,half,obs);
if gap<=0,distance=gap;return;end
D=[R,-eye(3)];delta=center-obs.center;
persistent options geometricSolver
H=2*(D'*D);g=2*D'*delta;bounds=[half;obs.size/2];
if exist('quadprog','file')&&exist('optimoptions','file')
 if isempty(options),options=optimoptions('quadprog','Display','off','OptimalityTolerance',1e-10,'ConstraintTolerance',1e-10);end
 [z,~,flag]=quadprog(H,g,[],[],[],[],-bounds,bounds,[],options);
 assert(flag>0,'PolyFly:DistanceQP','Independent distance QP failed');
else
 % The existing CasADi dependency provides the same bound-constrained QP.
 if isempty(geometricSolver)
  pf_setup;
  sparsity=struct('h',casadi.Sparsity.dense(6,6),'a',casadi.Sparsity.dense(0,6));
  geometricSolver=casadi.conic('box_distance','qrqp',sparsity, ...
   struct('print_header',false,'print_iter',false,'print_info',false,'error_on_fail',true));
 end
 % The Hessian has three redundant directions in the closest-points formulation.
 solution=geometricSolver('h',H+1e-10*eye(6),'g',g,'lbx',-bounds,'ubx',bounds);
 z=full(solution.x);
end
distance=norm(D*z+delta);
end
