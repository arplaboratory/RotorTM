function s=pf_reference(t,s,plan)
if isempty(s),s=struct;end
if t>=plan.time(end)
 p=plan.X(1:3,end);v=zeros(3,1);a=v;j=v;
else
 t=max(0,t);k=find(plan.time<=t,1,'last');k=min(k,size(plan.U,2));
 x=pf_step(plan.X(:,k),plan.U(:,k),t-plan.time(k));
 p=x(1:3);v=x(4:6);a=x(7:9);j=plan.U(:,k);
end
s.pos_des=p;s.vel_des=v;s.acc_des=a;s.jrk_des=j;
s.qd_yaw_des=0;s.qd_yawdot_des=0;s.quat_des=[1,0,0,0];s.omega_des=[0,0,0];
end
