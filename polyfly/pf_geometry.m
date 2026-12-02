function [centers,rotations,half]=pf_geometry(x,c)
% Planning geometry, with RotorTM cable length measured payload-to-quad CENTER.
g=x(7:9)+[0;0;9.81]; p=-g/sqrt(g'*g);
den=sqrt(p(2)^2+p(3)^2+1e-5);
Rc=[den,0,p(1);-p(2)*p(1)/den,p(3)/den,p(2);-p(3)*p(1)/den,-p(2)/den,p(3)];
b3=-p; b2=[0;1;0]; b1=cross(b2,b3); b1=b1/sqrt(b1'*b1); b2=cross(b3,b1);
Rq=[b1,b2,b3];
centers={x(1:3),x(1:3)-c.cable_length/2*p,x(1:3)-c.cable_length*p};
rotations={eye(3),Rc,Rq};
half={c.payload_half,[c.cable_radius;c.cable_radius;c.cable_length/2],c.robot_half};
end
