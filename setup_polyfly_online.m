function env=setup_polyfly_online(requirePlanner)
%SETUP_POLYFLY_ONLINE Prepare paths and optionally install/test CasADi + IPOPT.
% Pass false for Circle or a saved plan. Neither needs the native solver.
if nargin<1,requirePlanner=true;end
root=rotortm_add_paths;
env=struct('root',root,'platform',computer('arch'),'release',version('-release'), ...
 'optimization',~isempty(which('quadprog')),'casadi',false,'ipopt',false,'reason','');
assert(usejava('jvm'),'PolyFly:Java','YAML scenario loading requires Java.');
if ~requirePlanner,return;end
try
 pf_setup(true);
 env.casadi=true;
 op=casadi.Opti();
 x=op.variable();
 op.minimize((x-2)^2);
 op.solver('ipopt',struct('print_time',false),struct('print_level',0));
 sol=op.solve();
 assert(abs(full(sol.value(x))-2)<1e-6,'PolyFly:Probe','Unexpected IPOPT test result.');
 env.ipopt=true;
catch ex
 env.reason=ex.message;
 if nargout==0,rethrow(ex);end
end
end
