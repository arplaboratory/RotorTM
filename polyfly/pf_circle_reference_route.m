function c=pf_circle_reference_route(c,nominal)
c=pf_reset_task_data(c);c.task_kind='circle';
% Circle guidance is replaceable task data, never an exact waypoint constraint.
p=nominal.state(1:3,:);arc=[0,cumsum(vecnorm(diff(p,1,2)))];
[arc,ids]=unique(arc,'stable');p=p(:,ids);
center=nominal.settings.start(:)-[nominal.settings.radius;0;0];
angles=unwrap(atan2(p(2,:)-center(2),p(1,:)-center(1)));
sweep=angles(end)-angles(1);
% Resolve obstacle transitions more finely than the displayed guidance points.
count=max(ceil(arc(end)/.07),ceil(abs(sweep)/(pi/36)))+1;
progress=linspace(0,arc(end),max(3,count));
original=interp1(arc',p',progress','linear')';
try
 [route,seedInfo]=pf_circle_seed(c,original,center);
catch ex
 if ~strcmp(ex.identifier,'PolyFly:CircleTask'),rethrow(ex);end
 % A conservative warm start must not add a new feasibility requirement.
 c=pf_circle_astar_seed(c,nominal);
 c.circle_task.seed_info=struct('method','A* Circle fallback','reason',ex.message);
 return;
end
routeArc=[0,cumsum(vecnorm(diff(route,1,2)))];
[routeArc,keep]=unique(routeArc,'stable');route=route(:,keep);progress=progress(keep);
N=max(c.horizon,ceil(routeArc(end)/.07));
nodes=linspace(0,routeArc(end),N+1);
phase=interp1(routeArc,progress,nodes,'linear');
reference=interp1(routeArc',route',nodes','linear')';
nominalReference=interp1(arc',p',phase','linear')';
% About twice the former density; blocked locations are replaced, not dropped.
guideProgress=linspace(0,arc(end),max(4,ceil(arc(end)/.35)+1));
guides=interp1(progress',route',guideProgress','linear')';
originalGuides=interp1(arc',p',guideProgress','linear')';
guideArc=interp1(progress,routeArc,guideProgress,'linear');
c.horizon=N;c.seed_path=route;
c.checkpoint_positions=guides(:,2:end-1);
c.checkpoint_indices=round(guideArc(2:end-1)/routeArc(end)*N)+1;
c.circle_task=struct('center',center,'checkpoint_mode','soft', ...
 'original_checkpoints',originalGuides(:,2:end-1), ...
 'reference_positions',reference,'nominal_positions',nominalReference, ...
 'tracking_weight',6000,'moved',vecnorm(guides(:,2:end-1)-originalGuides(:,2:end-1))>1e-6, ...
 'reference_progress',phase/arc(end),'reference_length',arc(end), ...
 'direction',sign(sweep),'requested_sweep',sweep,'seed_info',seedInfo);
end
