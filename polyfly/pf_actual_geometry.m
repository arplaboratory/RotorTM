function [centers,rotations,half]=pf_actual_geometry(s,c)
payload=s(1:3);quad=s(7:9); d=payload-quad; length=norm(d);
assert(length>1e-9,'PolyFly:ZeroCable','Coincident quad/payload');
z=d/length; reference=[1;0;0];if abs(z'*reference)>0.9,reference=[0;1;0];end
y=cross(z,reference);y=y/norm(y);x=cross(y,z);
centers={payload,(payload+quad)/2,quad};
rotations={eye(3),[x,y,z],QuatToRot(s(13:16))'};
half={c.payload_half,[c.cable_radius;c.cable_radius;length/2],c.robot_half};
end
