function [state,duration] = rotortm_vertical_climb(time,start,height)
% Minimum-jerk vertical ascent with zero horizontal motion.
duration=0;
if height>0
    duration=max([.5,1.875*height/.4,sqrt((10/sqrt(3))*height/.3),(60*height/.6)^(1/3)]);
end
u=min(1,max(0,time/max(duration,eps)));
d=height*[10*u^3-15*u^4+6*u^5; ...
          (30*u^2-60*u^3+30*u^4)/max(duration,eps); ...
          (60*u-180*u^2+120*u^3)/max(duration,eps)^2; ...
          (60-360*u+360*u^2)/max(duration,eps)^3];
if time<0||time>=duration,d(2:4)=0;end
state=struct('pos_des',start(:)+[0;0;d(1)],'vel_des',[0;0;d(2)], ...
    'acc_des',[0;0;d(3)],'jrk_des',[0;0;d(4)],'qd_yaw_des',0,'qd_yawdot_des',0);
end
