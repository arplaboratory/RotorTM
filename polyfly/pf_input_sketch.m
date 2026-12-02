function sketch=pf_input_sketch(kind,settings,goal)
% Geometry-only input feedback: no trajectory generator or optimizer calls.
start=settings.start(:);waypoints=zeros(3,0);
switch kind
 case 'circle'
  r=settings.radius;theta=linspace(0,2*pi,241);
  guide=start+[r*(cos(theta)-1);r*sin(theta);zeros(size(theta))];
  omega=2*pi/settings.period;ramp=omega/(pi/40);
  angle=omega*(settings.duration+ramp);
  goal=start+[r*(cos(angle)-1);r*sin(angle);0];
  if norm(goal-start)<1e-10,goal=start;end
 case 'minimum_derivative'
  points=settings.path;
  if ~isnumeric(points)||size(points,2)~=3||isempty(points)||any(~isfinite(points(:)))
   points=start';
  end
  guide=points';start=guide(:,1);goal=guide(:,end);
  if size(guide,2)>2,waypoints=guide(:,2:end-1);end
 otherwise
  if numel(goal)~=3||any(~isfinite(goal)),goal=start;end
  goal=goal(:);guide=[start,goal];
end
sketch=struct('start',start,'goal',goal,'waypoints',waypoints,'guide',guide);
end
