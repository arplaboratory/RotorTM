function nominal=pf_nominal(kind,settings)
% Freeze the original generator as a C2 quintic Hermite representation.
height=0;if isfield(settings,'height')&&~isempty(settings.height),height=settings.height;end
[fn,stop,finish]=rotortm_trajectory(kind,settings.start,settings.radius,settings.period,settings.duration,settings.path,[],height);
time=linspace(0,finish,max(2,ceil(finish/0.04)+1));state=zeros(9,numel(time));
for k=1:numel(time)
 s=fn(time(k),[]);state(:,k)=[s.pos_des;s.vel_des;s.acc_des];
end
state(:,end)=[stop;zeros(6,1)];
coef=zeros(6,3,numel(time)-1);M=[1 1 1;3 4 5;6 12 20];
for k=1:numel(time)-1
 h=time(k+1)-time(k);p=state(1:3,k)';v=state(4:6,k)'*h;a=state(7:9,k)'*h^2/2;
 rhs=[state(1:3,k+1)'-p-v-a;state(4:6,k+1)'*h-v-2*a;state(7:9,k+1)'*h^2-2*a];
 coef(:,:,k)=[p;v;a;M\rhs];
end
nominal=struct('kind',kind,'time',time,'state',state,'coefficients',coef,'stop',stop,'finish',finish,'settings',settings);
end
