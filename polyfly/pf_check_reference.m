function check=pf_check_reference(fn,finish,c,dt)
if nargin<4,dt=c.verify_dt;end
minimum=inf(1,3);firstConflict=NaN;firstCollision=NaN;
for t=unique([0:dt:finish,finish])
 s=fn(t,[]);x=[s.pos_des;s.vel_des;s.acc_des];
 assert(all(isfinite(x)),'PolyFly:Reference','Reference contains nonfinite values');
 [centers,R,half]=pf_geometry(x,c);
 assert(all(cellfun(@(v)all(isfinite(v(:))),[centers,R])),'PolyFly:ReferenceGeometry','Reference acceleration makes cable geometry singular');
 distances=inf(1,3);
 for b=1:numel(c.obstacles)
  for k=1:3
   d=pf_box_clearance(centers{k},R{k},half{k},c.obstacles(b));
   if d>0&&d<c.margin+0.05,d=pf_box_distance(centers{k},R{k},half{k},c.obstacles(b));end
   distances(k)=min(distances(k),d);
  end
 end
 minimum=min(minimum,distances);
 if any(distances<c.margin-1e-4)&&isnan(firstConflict),firstConflict=t;end
 if any(distances<=0)&&isnan(firstCollision),firstCollision=t;end
end
check=struct('blocked',any(minimum<c.margin-1e-4),'collides',any(minimum<=0), ...
 'min_clearance',minimum,'first_conflict_time',firstConflict,'first_collision_time',firstCollision,'sample_dt',dt);
end
