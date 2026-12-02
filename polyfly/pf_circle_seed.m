function [route,info]=pf_circle_seed(c,nominal,center)
% Circle-only warm start. Source A* and nonlinear constraints are unchanged.
% Search both radial directions jointly so consecutive phases share a corridor.
% Hovering component AABBs plus margin are conservative initialization geometry.
[centers,rotations,half]=pf_geometry([zeros(3,1);zeros(6,1)],c);
lo=zeros(3,0);hi=lo;
for obstacle=c.obstacles
 for body=1:3
  extent=abs(rotations{body})*half{body}+obstacle.size/2+c.margin;
  origin=obstacle.center-centers{body};
  lo(:,end+1)=origin-extent;hi(:,end+1)=origin+extent;
 end
end
step=min(c.grid/2,.05);
maxRadius=norm(max(abs(c.lower(1:2)-center(1:2)),abs(c.upper(1:2)-center(1:2))));
radii=unique([step:step:maxRadius,norm(nominal(1:2,1)-center(1:2))]);
candidates=cell(1,size(nominal,2));parents=candidates;
for k=1:numel(candidates)
 if k==1
  points=c.start;
 elseif k==numel(candidates)
  points=c.goal;
 else
  direction=nominal(1:2,k)-center(1:2);direction=direction/norm(direction);
  points=[center(1:2)+direction*radii;repmat(nominal(3,k),1,numel(radii))];
 end
 valid=all(points>=c.lower(1:3)-1e-12&points<=c.upper(1:3)+1e-12,1);
 for b=1:size(lo,2)
  valid=valid&~all(points>=lo(:,b)&points<=hi(:,b),1);
 end
 candidates{k}=points(:,valid);
end
cost=0;previous=candidates{1};
if isempty(previous),error('PolyFly:CircleTask','Circle start is blocked in the initialization geometry.');end
for k=2:numel(candidates)
 current=candidates{k};n=size(previous,2);m=size(current,2);
 if m==0,error('PolyFly:CircleTask','No clear Circle guidance at phase %d within the configured workspace.',k);end
 % Matrices index previous candidate by row, current candidate by column.
 from=repelem(previous,1,m);to=repmat(current,1,n);
 % reshape order is current first, previous second.
 valid=segmentFree(from,to,lo,hi);
 valid=reshape(valid,m,n)';
 previousRadius=vecnorm(previous(1:2,:)-center(1:2))';
 currentRadius=vecnorm(current(1:2,:)-center(1:2));
 nominalRadius=norm(nominal(1:2,k)-center(1:2));
 legLength=norm(nominal(:,k)-nominal(:,k-1));
 score=cost(:)+legLength*(currentRadius-nominalRadius).^2+ ...
  .2*(previousRadius-currentRadius).^2;
 score(~valid)=Inf;
 [cost,parent]=min(score,[],1);parents{k}=parent;
 if all(isinf(cost)),error('PolyFly:CircleTask','No connected Circle initialization at phase %d; check obstacles and workspace.',k);end
 previous=current;
end
[~,index]=min(cost);route=zeros(3,numel(candidates));
for k=numel(candidates):-1:1
 route(:,k)=candidates{k}(:,index);
 if k>1,index=parents{k}(index);end
end
info=struct('method','joint radial Circle warm start','radial_step',step, ...
 'phase_count',numel(candidates),'body_geometry','hover AABBs plus configured margin; initialization only');
end

function free=segmentFree(from,to,lo,hi)
free=true(1,size(from,2));delta=to-from;
for b=1:size(lo,2)
 enter=zeros(1,size(from,2));leave=ones(1,size(from,2));possible=true(1,size(from,2));
 for axis=1:3
  d=delta(axis,:);parallel=abs(d)<1e-12;safeD=d;safeD(parallel)=1;
  t1=(lo(axis,b)-from(axis,:))./safeD;t2=(hi(axis,b)-from(axis,:))./safeD;
  near=min(t1,t2);far=max(t1,t2);near(parallel)=-Inf;far(parallel)=Inf;
  possible=possible&~(parallel&(from(axis,:)<lo(axis,b)|from(axis,:)>hi(axis,b)));
  enter=max(enter,near);leave=min(leave,far);
 end
 free=free&~(possible&enter<=leave);
end
end
