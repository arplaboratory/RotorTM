function [path,info]=pf_source_seed(c)
% Literal algorithm port of global_planner.py and Planner.get_global_plan.
% Preserve sampled boundary occupancy, weighted heuristic, move/tie order,
% diagonal moves and the source's omission of the goal from the returned seed.
edges=zeros(2,0);
for o=c.obstacles
 xmin=o.center(1)-o.size(1)/2;xmax=o.center(1)+o.size(1)/2;
 ymin=o.center(2)-o.size(2)/2;ymax=o.center(2)+o.size(2)/2;
 for k=0:fix(o.size(1)*10)
  edges(:,end+1)=[xmin+k*0.1;ymin];edges(:,end+1)=[xmin+k*0.1;ymax];
 end
 for k=0:fix(o.size(2)*10)
  edges(:,end+1)=[xmin;ymin+k*0.1];edges(:,end+1)=[xmax;ymin+k*0.1];
 end
end
nx=pf_python_round((c.upper(1)-c.lower(1))/c.grid);
ny=pf_python_round((c.upper(2)-c.lower(2))/c.grid);
blocked=false(nx,ny);radius=2*c.global_planner_robot_radius;
for ix=0:nx-1
 for iy=0:ny-1
  p=[c.lower(1)+ix*c.grid;c.lower(2)+iy*c.grid];
  blocked(ix+1,iy+1)=any(sqrt(sum((edges-p).^2,1))<=radius);
 end
end
start=pf_python_round((c.start(1:2)-c.lower(1:2))/c.grid);
goal=pf_python_round((c.goal(1:2)-c.lower(1:2))/c.grid);
% Open set is insertion ordered, as in Python dict. Updating a cost retains order.
nodes=[start;0;0];open=1;closed=false(1,1);explored=zeros(2,0);
moves=[1 0;0 1;-1 0;0 -1;-1 -1;-1 1;1 -1;1 1];
while true
 assert(~isempty(open),'PolyFly:NoPath','A* open set is empty (source behavior).');
 score=nodes(3,open)+1.5*sqrt(sum((nodes(1:2,open)-goal).^2,1));
 [~,at]=min(score);current=open(at);q=nodes(1:2,current);
 explored(:,end+1)=c.lower(1:2)+q*c.grid;
 if all(q==goal),break;end
 open(at)=[];closed(current)=true;
 for m=1:8
  next=q+moves(m,:)';world=c.lower(1:2)+next*c.grid;
  if any(world<c.lower(1:2))||any(world>=c.upper(1:2)),continue;end
  if blocked(next(1)+1,next(2)+1),continue;end
  found=find(all(nodes(1:2,:)==next,1),1);
  if ~isempty(found)&&closed(found),continue;end
  cost=nodes(3,current)+norm(moves(m,:));
  if isempty(found)
   nodes(:,end+1)=[next;cost;current];closed(end+1)=false;open(end+1)=size(nodes,2);
  elseif cost<nodes(3,found)
   nodes(3:4,found)=[cost;current];
  end
 end
end
ids=current;parent=nodes(4,current);
while parent~=0,ids(end+1)=parent;parent=nodes(4,parent);end
reverse=c.lower(1:2)+nodes(1:2,ids)*c.grid; % goal to start
forward=reverse(:,end:-1:2); % Python range(len(rx)-1,0,-1), excludes goal
path=[forward;zeros(1,size(forward,2))];
info=struct('boundary_samples',edges,'blocked',blocked,'reverse_path',reverse, ...
 'explored',explored,'robot_radius',radius,'heuristic_weight',1.5);
end
