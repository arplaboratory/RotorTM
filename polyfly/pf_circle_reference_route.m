function c=pf_circle_reference_route(c,nominal)
c=pf_reset_task_data(c);c.task_kind='circle';
% Circle guidance is replaceable task data, never an exact waypoint constraint.
height=0;
if isfield(nominal.settings,'height')&&~isempty(nominal.settings.height)
 height=nominal.settings.height;
end
validateattributes(height,{'numeric'},{'scalar','real','finite','nonnegative'});
targetZ=c.start(3)+height;
assert(targetZ>=c.lower(3)-1e-12&&targetZ<=c.upper(3)+1e-12,'PolyFly:CircleHeightBounds', ...
 'Circle height %.3f m puts the trajectory at z = %.3f m outside Environment bounds [%.3f, %.3f] m. Increase z max on the Environment tab.', ...
 height,targetZ,c.lower(3),c.upper(3));
p=nominal.state(1:3,:);
if height>0
 climbEnd=[c.start(1);c.start(2);targetZ];
 verifyVerticalClimbClear(c,c.start,targetZ);
 idxMove=find(vecnorm(p(1:2,:)-c.start(1:2))>1e-7,1,'first');
 if isempty(idxMove)
  pCircle=[climbEnd,c.goal];
 else
  pCircle=[climbEnd,p(:,idxMove:end)];
 end
 pCircle(3,:)=targetZ;
 climbCount=max(2,ceil(height/.07)+1);
 climbRoute=[repmat(c.start(1:2),1,climbCount);linspace(c.start(3),targetZ,climbCount)];
 climbLen=height;
else
 climbEnd=c.start;
 pCircle=p;
 climbRoute=zeros(3,0);
 climbLen=0;
end
arcCircle=[0,cumsum(vecnorm(diff(pCircle,1,2)))];
[arcCircle,ids]=unique(arcCircle,'stable');pCircle=pCircle(:,ids);
center=[nominal.settings.start(1)-nominal.settings.radius;nominal.settings.start(2);targetZ];
angles=unwrap(atan2(pCircle(2,:)-center(2),pCircle(1,:)-center(1)));
sweep=angles(end)-angles(1);
% Resolve obstacle transitions more finely than the displayed guidance points.
count=max(ceil(arcCircle(end)/.07),ceil(abs(sweep)/(pi/36)))+1;
progress=linspace(0,arcCircle(end),max(3,count));
original=interp1(arcCircle',pCircle',progress','linear')';
cPlane=c;cPlane.start=climbEnd;
minHorizon=c.horizon;
try
 [circleRoute,seedInfo]=pf_circle_seed(cPlane,original,center);
 circleArc=[0,cumsum(vecnorm(diff(circleRoute,1,2)))];
 [circleArc,keep]=unique(circleArc,'stable');circleRoute=circleRoute(:,keep);progress=progress(keep);
 guideProgress=linspace(0,arcCircle(end),max(4,ceil(arcCircle(end)/.35)+1));
 guides=interp1(progress',circleRoute',guideProgress','linear')';
 originalGuides=interp1(arcCircle',pCircle',guideProgress','linear')';
 guideArc=interp1(progress,circleArc,guideProgress,'linear');
 moved=vecnorm(guides(:,2:end-1)-originalGuides(:,2:end-1))>1e-6;
catch ex
 if ~strcmp(ex.identifier,'PolyFly:CircleTask'),rethrow(ex);end
 % A conservative warm start must not add a new feasibility requirement.
 [circleRoute,circleArc,progress,guides,originalGuides,guideArc,moved,anchorCount]=pf_circle_astar_seed(cPlane,nominal,pCircle,center);
 minHorizon=max(minHorizon,6*anchorCount);
 seedInfo=struct('method','A* Circle fallback','reason',ex.message);
end
if height>0
 route=[climbRoute(:,1:end-1),circleRoute];
else
 route=circleRoute;
end
routeArc=[0,cumsum(vecnorm(diff(route,1,2)))];
[routeArc,keepRoute]=unique(routeArc,'stable');route=route(:,keepRoute);
N=max(minHorizon,ceil(routeArc(end)/.07));
nodes=linspace(0,routeArc(end),N+1);
reference=interp1(routeArc',route',nodes','linear')';
if height>0
 onClimb=nodes<=climbLen;
 phase=zeros(size(nodes));
 phase(~onClimb)=interp1(circleArc,progress,min(circleArc(end),max(0,nodes(~onClimb)-climbLen)),'linear');
 nominalReference=zeros(3,numel(nodes));
 nominalReference(:,onClimb)=[repmat(c.start(1:2),1,nnz(onClimb));c.start(3)+nodes(onClimb)];
 nominalReference(:,~onClimb)=interp1(arcCircle',pCircle',phase(~onClimb)','linear')';
else
 phase=interp1(circleArc,progress,min(circleArc(end),nodes),'linear');
 nominalReference=interp1(arcCircle',pCircle',phase','linear')';
end
% About twice the former density; blocked locations are replaced, not dropped.
c.horizon=N;c.seed_path=route;
c.checkpoint_positions=guides(:,2:end-1);
c.checkpoint_indices=round((climbLen+guideArc(2:end-1))/routeArc(end)*N)+1;
c.circle_task=struct('center',center,'checkpoint_mode','soft', ...
 'original_checkpoints',originalGuides(:,2:end-1), ...
 'reference_positions',reference,'nominal_positions',nominalReference, ...
 'tracking_weight',6000,'moved',moved, ...
 'reference_progress',phase/arcCircle(end),'reference_length',arcCircle(end), ...
 'direction',sign(sweep),'requested_sweep',sweep,'height',height,'seed_info',seedInfo);
end

function verifyVerticalClimbClear(c,startPos,targetZ)
zSamples=linspace(startPos(3),targetZ,max(3,ceil((targetZ-startPos(3))/.02)+1));
minDistance=inf;
for z=zSamples
 [centers,R,half]=pf_geometry([startPos(1:2);z;zeros(6,1)],c);
 for b=1:numel(c.obstacles)
  for body=1:3
   d=pf_box_clearance(centers{body},R{body},half{body},c.obstacles(b));
   if d>0&&d<c.margin+.05
    d=pf_box_distance(centers{body},R{body},half{body},c.obstacles(b));
   end
   minDistance=min(minDistance,d);
  end
 end
end
if minDistance<c.margin-1e-4
 error('PolyFly:CircleClimbBlocked', ...
  'Vertical climb path from z = %.3f m to %.3f m is blocked by an obstacle (minimum clearance %.3f m < margin %.3f m).', ...
  startPos(3),targetZ,minDistance,c.margin);
end
end
