function gap=pf_box_clearance(center,R,half,obs)
% Same 15 separating axes as the integrated implementation, evaluated in a batch.
crossAxes=[zeros(1,3),R(3,:),-R(2,:);-R(3,:),zeros(1,3),R(1,:);R(2,:),-R(1,:),zeros(1,3)];
lengths=sqrt(sum(crossAxes.^2,1));keep=lengths>1e-9;
axes=[eye(3),R,crossAxes(:,keep)./lengths(keep)];
delta=center-obs.center;projected=abs(axes'*delta);
support=abs(axes')*(obs.size/2)+abs(axes'*R)*half;
gap=max(projected-support);
end
