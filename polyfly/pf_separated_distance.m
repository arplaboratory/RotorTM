function distance=pf_separated_distance(D,delta,bounds)
% Solve min ||delta + D*z||, |z| <= bounds for strictly separated boxes.
% At an optimum each free column is perpendicular to the nonzero residual.
% At most two are independent in 3D. Dependent free coordinates can be
% moved along their null space to a bound without changing the residual.
persistent pairs signs
if isempty(pairs)
 pairs=nchoosek(1:6,2);
 signs=2*(dec2bin(0:15,4).'-'0')-1;
end
distance=Inf;
for k=1:size(pairs,1)
 free=pairs(k,:);fixed=true(6,1);fixed(free)=false;
 r=delta+D(:,fixed)*(bounds(fixed).*signs);
 A=D(:,free);b=bounds(free);
 % All four edges (including their endpoints) plus the interior projection.
 for j=1:2
  a=A(:,j);s=A(:,3-j)*b(3-j);
  edge=[r+s,r-s];
  z=max(-b(j),min(b(j),-(a.'*edge)/(a.'*a)));
  distance=min(distance,min(vecnorm(edge+a*z)));
 end
 if rank(A)==2
  z=-(A\r);
  inside=all(abs(z)<=b,1);
  if any(inside)
   distance=min(distance,min(vecnorm(r(:,inside)+A*z(:,inside))));
  end
 end
end
end
