function items=pf_sketch_primitives(sketch)
% Shared RGB and 3-D guide geometry for RViz task-input markers.
style=pf_visual_style;items=struct('name',{},'type',{},'points',{},'color',{});
p=sketch.guide;segments=zeros(3,0);
lengths=[0,cumsum(vecnorm(diff(p,1,2)))];[lengths,idx]=unique(lengths,'stable');p=p(:,idx);
if numel(lengths)>1
 for a=0:.13:lengths(end)
  b=min(a+.08,lengths(end));
  segments=[segments,interp1(lengths',p',[a;b],'linear')'];
 end
end
items(end+1)=struct('name','input_guide','type',5,'points',segments,'color',style.guide);
theta=linspace(0,2*pi,41);circle=[.035*cos(theta);.035*sin(theta);zeros(size(theta))];
items(end+1)=struct('name','input_start','type',4,'points',sketch.start+circle,'color',style.start);
for k=1:size(sketch.waypoints,2)
 items(end+1)=struct('name',sprintf('input_waypoint_%d',k),'type',4,'points',sketch.waypoints(:,k)+circle,'color',style.waypoint);
end
theta=pi/2+(0:9)*pi/5;r=repmat([.065 .027],1,5);v=sketch.goal+[r.*cos(theta);r.*sin(theta);zeros(size(theta))];
triangles=zeros(3,30);
for k=1:10,triangles(:,3*k-2:3*k)=[sketch.goal,v(:,k),v(:,mod(k,10)+1)];end
items(end+1)=struct('name','input_goal','type',11,'points',triangles,'color',style.goal);
end
