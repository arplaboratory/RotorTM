function s=pf_nominal_reference(t,s,nominal)
if isempty(s),s=struct;end
if t>=nominal.finish
 x=[nominal.stop;zeros(6,1)];j=zeros(3,1);
else
 t=max(0,t);k=find(nominal.time<=t,1,'last');h=nominal.time(k+1)-nominal.time(k);u=(t-nominal.time(k))/h;C=nominal.coefficients(:,:,k);
 p=[1,u,u^2,u^3,u^4,u^5]*C;v=[0,1,2*u,3*u^2,4*u^3,5*u^4]*C/h;
 a=[0,0,2,6*u,12*u^2,20*u^3]*C/h^2;j=([0,0,0,6,24*u,60*u^2]*C/h^3)';
 x=[p';v';a'];
end
s.pos_des=x(1:3);s.vel_des=x(4:6);s.acc_des=x(7:9);s.jrk_des=j;
s.qd_yaw_des=0;s.qd_yawdot_des=0;s.quat_des=[1 0 0 0];s.omega_des=[0 0 0];
end
