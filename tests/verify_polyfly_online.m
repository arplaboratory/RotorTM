function verify_polyfly_online(includeLive)
% Run from the repository root with addpath tests; verify_polyfly_online
% Pass true to also install/check the native solver and replan both scenes.
if nargin<1,includeLive=false;end
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);rotortm_add_paths;
checkDistances;
for scenario=["single","forest"]
 expectMismatch(scenario);
 saved=pf_online_example(scenario,Mode="saved",Plot=false);
 checkFlight(saved,'precomputed');
 assert(saved.planner.verification.passed);
 if includeLive
  live=pf_online_example(scenario,Mode="live",Plot=false);
  checkFlight(live,'live');
  assert(live.planner.verification.passed);
 end
end
circle=pf_online_example("circle",Plot=false);
checkFlight(circle,'nominal');
assert(~circle.workflow.used_polyfly);
disp('PolyFly online example checks passed.');
end

function checkFlight(r,source)
assert(r.passed && r.goal_pass && strcmp(r.workflow.plan_source,source));
assert(r.polyfly.collision_free && all(r.polyfly.min_clearance_lower_bound>0));
assert(r.endpoint_error<1e-3 && r.final_speed<1e-3 && r.max_cable_excess<=5e-3);
summary=jsondecode(fileread(fullfile(r.output_dir,'summary.json')));
assert(summary.passed && strcmp(summary.workflow.plan_source,source));
assert(isfile(fullfile(r.output_dir,'history.mat')));
end

function expectMismatch(scenario)
try
 if scenario=="single"
  pf_online_example(scenario,Mode="saved",Goal=[2;0;0],Plot=false);
 else
  pf_online_example(scenario,Mode="saved",Seed=39,Plot=false);
 end
catch ex
 if strcmp(ex.identifier,'PolyFly:SavedMismatch'),return;end
 rethrow(ex);
end
error('PolyFly:TestMismatch','A stale plan was accepted.');
end

function checkDistances
% Axis-aligned closest points on a face, an edge and a corner.
D=[eye(3),-eye(3)];b=.5*ones(6,1);
for delta=[2 2 2;0 2 2;0 0 2]
 assert(abs(pf_separated_distance(D,delta,b)-norm(max(0,delta-1)))<1e-12);
end
a=pi/4;R=[cos(a) -sin(a) 0;sin(a) cos(a) 0;0 0 1];
d=pf_separated_distance([R,-eye(3)],[2;0;0],b);
assert(abs(d-(1.5-sqrt(.5)))<1e-12);
end
