function c=pf_reference_route(c,nominal)
c=pf_reset_task_data(c);c.task_kind=nominal.kind;
if strcmp(nominal.kind,'circle'),c=pf_circle_reference_route(c,nominal);return;end
% Intermediate nominal points guide initialization; they are not hard waypoints.
p=nominal.state(1:3,:);arc=[0,cumsum(vecnorm(diff(p,1,2)))];
[arc,ids]=unique(arc,'stable');p=p(:,ids);
assert(arc(end)>1e-5,'PolyFly:EmptyTask','Reference path has no motion');
targets=linspace(0,arc(end),max(4,ceil(arc(end)/0.7)+1));
candidates=interp1(arc',p',targets','linear')';anchors=c.start;
for k=2:size(candidates,2)-1
 candidates(1:2,k)=round(candidates(1:2,k)/c.grid)*c.grid;
 [centers,R,half]=pf_geometry([candidates(:,k);zeros(6,1)],c);
 if all(pf_clearances(centers,R,half,c)>c.margin)&&norm(candidates(:,k)-anchors(:,end))>1e-6
  anchors(:,end+1)=candidates(:,k);
 end
end
anchors(:,end+1)=c.goal;
assert(size(anchors,2)>2||norm(c.goal-c.start)>1e-6,'PolyFly:TaskBlocked','No safe checkpoints remain; move obstacles or change the reference');
route=c.start;joinArc=0;
for k=1:size(anchors,2)-1
 if norm(anchors(:,k+1)-anchors(:,k))<1e-6,continue;end
 part=c;part.start=anchors(:,k);part.goal=anchors(:,k+1);
 if norm(part.goal(1:2)-part.start(1:2))<1e-8,segment=[part.start,part.goal];else,segment=pf_seed(part);end
 % A* operates in XY; restore the vertical reference interpolation along each leg.
 lengths=[0,cumsum(vecnorm(diff(segment(1:2,:),1,2)))];
 if lengths(end)>0,segment(3,:)=linspace(anchors(3,k),anchors(3,k+1),size(segment,2));end
 route=[route,segment(:,2:end)];
 joinArc(end+1)=sum(vecnorm(diff(route,1,2)));
end
arcLength=sum(vecnorm(diff(route,1,2)));N=max(c.horizon,max(ceil(arcLength/0.07),6*size(anchors,2)));
c.horizon=N;c.seed_path=route;
c.reference_task=struct('kind',nominal.kind,'requested_waypoints',nominal.settings.path', ...
 'seed_anchors',anchors,'waypoint_mode','soft');
end
