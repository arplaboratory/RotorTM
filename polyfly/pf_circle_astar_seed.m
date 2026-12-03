function [route,routeArc,routeProgress,anchors,original,guideArc,moved,anchorCount]=pf_circle_astar_seed(c,nominal,p,center)
% Preserve Circle phases in the target horizontal plane, including phases whose nominal positions are blocked.
if nargin<3||isempty(p),p=nominal.state(1:3,:);end
if nargin<4||isempty(center),center=[nominal.settings.start(1)-nominal.settings.radius;nominal.settings.start(2);c.start(3)];end
arc=[0,cumsum(vecnorm(diff(p,1,2)))];
[arc,ids]=unique(arc,'stable');p=p(:,ids);
targets=linspace(0,arc(end),max(4,ceil(arc(end)/.35)+1));
points=interp1(arc',p',targets','linear')';
planar=filterPlanarObstacles(c,c.start(3));
probe=planar;probe.goal=probe.start;[~,occupancy]=pf_source_seed(probe);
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
  leg=planar;leg.start=anchors(:,k);leg.goal=anchors(:,k+1);part=pf_seed(leg);
  part(3,:)=linspace(leg.start(3),leg.goal(3),size(part,2));
 end
 legArc=[0,cumsum(vecnorm(diff(part,1,2)))];
 progress=targets(k)+(targets(k+1)-targets(k))*legArc/legArc(end);
 route=[route,part(:,2:end)];routeProgress=[routeProgress,progress(2:end)];
 joinArc(end+1)=sum(vecnorm(diff(route,1,2)));
end
routeArc=[0,cumsum(vecnorm(diff(route,1,2)))];
[routeArc,keep]=unique(routeArc,'stable');route=route(:,keep);routeProgress=routeProgress(keep);
guideArc=joinArc;
moved=moved(2:end-1);
anchorCount=size(anchors,2);
end

function planar=filterPlanarObstacles(c,targetZ)
planar=c;
if isempty(c.obstacles),return;end
[centers,R,half]=pf_geometry([c.start(1:2);targetZ;zeros(6,1)],c);
keep=false(1,numel(c.obstacles));
for b=1:numel(c.obstacles)
 o=c.obstacles(b);oZMin=o.center(3)-o.size(3)/2;oZMax=o.center(3)+o.size(3)/2;
 for body=1:3
  zHalf=sum(abs(R{body}(3,:)).*half{body}');
  if oZMax>=centers{body}(3)-zHalf-c.margin&&oZMin<=centers{body}(3)+zHalf+c.margin
   keep(b)=true;break;
  end
 end
end
planar.obstacles=c.obstacles(keep);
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
