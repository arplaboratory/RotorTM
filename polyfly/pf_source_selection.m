function [inside,minimum,active]=pf_source_selection(c,positions)
% planner.py find_tube_distances and per-node constraint_min_dist checks.
inside=false(1,numel(c.obstacles));minimum=inf(size(inside));
active=false(numel(c.obstacles),c.horizon);
corners=[-1 -1 -1;-1 -1 1;-1 1 -1;-1 1 1;1 -1 -1;1 -1 1;1 1 -1;1 1 1]';
for b=1:numel(c.obstacles)
 o=c.obstacles(b);distance=sqrt(sum((positions-o.center).^2,1));
 minimum(b)=min(distance);
 for vertex=o.center+corners.*(o.size/2)
  minimum(b)=min(minimum(b),min(sqrt(sum((positions-vertex).^2,1))));
 end
 inside(b)=minimum(b)<c.tube_distance;
 active(b,:)=inside(b)&distance(1:c.horizon)<=c.constraint_min_dist;
end
end
