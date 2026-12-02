function c=pf_circle_astar_seed(c,nominal)
c=pf_reset_task_data(c);c.task_kind='circle';
% Preserve Circle phases, including phases whose nominal positions are blocked.
p=nominal.state(1:3,:);arc=[0,cumsum(vecnorm(diff(p,1,2)))];
[arc,ids]=unique(arc,'stable');p=p(:,ids);
targets=linspace(0,arc(end),max(4,ceil(arc(end)/.35)+1));
points=interp1(arc',p',targets','linear')';
center=nominal.settings.start(:)-[nominal.settings.radius;0;0];
probe=c;probe.goal=probe.start;[~,occupancy]=pf_source_seed(probe);
anchors=c.start;moved=false(1,size(points,2));original=points;
for k=2:size(points,2)-1
 target=points(:,k);candidate=target;
 if ~free(candidate,c,occupancy)
  direction=target(1:2)-center(1:2);radius=norm(direction);direction=direction/radius;found=false;
  maxRadius=norm(max(abs(c.lower(1:2)-center(1:2)),abs(c.upper(1:2)-center(1:2))));
  step=c.grid/4;
  radii=[radius,radius+step:step:maxRadius,radius-step:-step:step];
  [~,order]=sort(abs(radii-radius));radii=radii(order);
  for r=radii
   candidate=[center(1:2)+r*direction;target(3)];
   if any(candidate<c.lower(1:3))||any(candidate>c.upper(1:3)),continue;end
   if free(candidate,c,occupancy),found=true;break;end
  end
  assert(found,'PolyFly:CircleTask','Cannot place the Circle phase clear of the obstacles within the configured workspace.');
  moved(k)=true;
 end
 anchors(:,end+1)=candidate;
end
anchors(:,end+1)=c.goal;
route=c.start;routeProgress=0;joinArc=0;
for k=1:size(anchors,2)-1
 nominalArc=linspace(targets(k),targets(k+1),max(3,ceil((targets(k+1)-targets(k))/.04)+1));
 nominalLeg=interp1(arc',p',nominalArc','linear')';
 keepNominal=~moved(k)&&~moved(k+1);
 if keepNominal
  for j=1:size(nominalLeg,2)
   if ~free(nominalLeg(:,j),c,occupancy),keepNominal=false;break;end
  end
 end
 if keepNominal
  part=nominalLeg;
 else
  leg=c;leg.start=anchors(:,k);leg.goal=anchors(:,k+1);part=pf_seed(leg);
  part(3,:)=linspace(leg.start(3),leg.goal(3),size(part,2));
 end
 legArc=[0,cumsum(vecnorm(diff(part,1,2)))];
 progress=targets(k)+(targets(k+1)-targets(k))*legArc/legArc(end);
 route=[route,part(:,2:end)];routeProgress=[routeProgress,progress(2:end)];
 joinArc(end+1)=sum(vecnorm(diff(route,1,2)));
end
routeArc=[0,cumsum(vecnorm(diff(route,1,2)))];
N=max(c.horizon,max(ceil(routeArc(end)/.07),6*size(anchors,2)));
nodes=linspace(0,routeArc(end),N+1);
phase=interp1(routeArc,routeProgress,nodes,'linear');
c.horizon=N;c.seed_path=route;
c.checkpoint_positions=anchors(:,2:end-1);
c.checkpoint_indices=round(joinArc(2:end-1)/joinArc(end)*N)+1;

nominalReference=interp1(arc',p',phase','linear')';
reference=interp1(routeArc',route',nodes','linear')';
c.circle_task=struct('center',center,'original_checkpoints',original(:,2:end-1), ...
 'checkpoint_mode','soft','nominal_positions',nominalReference,'reference_positions',reference,'tracking_weight',6000,'moved',moved(2:end-1),'reference_progress',phase/arc(end),'reference_length',arc(end),'direction',sign(unwrapSweep(p,center)),'requested_sweep',unwrapSweep(p,center));
end
function yes=free(point,c,occupancy)
cellIndex=pf_python_round((point(1:2)-c.lower(1:2))/c.grid)+1;
if any(cellIndex<1)||cellIndex(1)>size(occupancy.blocked,1)||cellIndex(2)>size(occupancy.blocked,2)||occupancy.blocked(cellIndex(1),cellIndex(2)),yes=false;return;end
[centers,R,half]=pf_geometry([point;zeros(6,1)],c);
yes=true;
for o=c.obstacles
 for k=1:3
  gap=pf_box_clearance(centers{k},R{k},half{k},o);
  if gap<=0,yes=false;return;end
  if gap<c.margin&&pf_box_distance(centers{k},R{k},half{k},o)<c.margin,yes=false;return;end
 end
end
end

function sweep=unwrapSweep(p,center)
phase=unwrap(atan2(p(2,:)-center(2),p(1,:)-center(1)));sweep=phase(end)-phase(1);
end
