function prepared=pf_workflow(kind,settings,input,policy,previewOnly,progress)
% Offline workflow: nominal reference -> collision check -> optional PolyFly.
if nargin<4,policy='if_blocked';end
if nargin<5,previewOnly=false;end
if nargin<6,progress=@(~)[];end
totalClock=tic;stageClock=tic;
progress('Preparing nominal trajectory...');
previous=cd(fileparts(fileparts(mfilename('fullpath'))));cleanup=onCleanup(@()cd(previous));
assert(ismember(policy,{'if_blocked','always'}),'PolyFly:Policy','Unknown replanning policy');
setup=pf_pointmass_setup(settings.mass,settings.length);
if isfield(settings,'start'),setup.start(1:3)=settings.start(:);end
nominal=[];plan=[];
if ~strcmp(kind,'polyfly')
 nominal=pf_nominal(kind,settings);
end
c=pf_task_config(input,setup,nominal);
assert(~settings.initial_slack,'PolyFly:TautReference','Interactive planning requires the taut initial condition');
if strcmp(kind,'circle')
 height=0;if isfield(settings,'height')&&~isempty(settings.height),height=settings.height;end
 validateattributes(height,{'numeric'},{'scalar','real','finite','nonnegative'});
 targetZ=c.start(3)+height;
 assert(targetZ>=c.lower(3)-1e-12&&targetZ<=c.upper(3)+1e-12,'PolyFly:CircleHeightBounds', ...
  'Circle height %.3f m puts the trajectory at z = %.3f m outside Environment bounds [%.3f, %.3f] m. Increase z max on the Environment tab.', ...
  height,targetZ,c.lower(3),c.upper(3));
end
nominalSeconds=toc(stageClock);checkSeconds=0;routeSeconds=0;
sourceCheck=[];replanned=false;
if isempty(nominal)
 fn=[];finish=0;stop=c.goal;
 if previewOnly
  % Check the straight input guide with the hanging vehicle geometry.
  delta=c.goal-c.start;
  duration=max(.04,2*norm(delta));
  guide=@(t,~)struct('pos_des',c.start+(t/duration)*delta, ...
   'vel_des',zeros(3,1),'acc_des',zeros(3,1));
  progress('Checking the straight input guide...');
  stageClock=tic;
  sourceCheck=pf_check_reference(guide,duration,c,.04);
  checkSeconds=toc(stageClock);
 end
else
 fn=@(t,s)pf_nominal_reference(t,s,nominal);finish=nominal.finish;stop=nominal.stop;
 progress('Checking nominal trajectory clearance...');stageClock=tic;
 sourceCheck=pf_check_reference(fn,finish,c,0.02);checkSeconds=toc(stageClock);
end
need=isempty(nominal)||strcmp(policy,'always')||sourceCheck.blocked;
if ~previewOnly&&need
 if strcmp(kind,'circle'),progress('Preparing obstacle-aware Circle guidance...');else,progress('Preparing A* initialization...');end
 stageClock=tic;
 if ~isempty(nominal),c=pf_reference_route(c,nominal);end
 if isfield(c,'circle_task')
  progress(sprintf('Circle guidance: %d flexible points; N=%d.',size(c.checkpoint_positions,2),c.horizon));
 end
 routeSeconds=toc(stageClock);
 plan=pf_plan(c,progress);fn=@(t,s)pf_reference(t,s,plan);finish=plan.time(end);stop=plan.X(1:3,end);replanned=~isempty(nominal);
elseif ~previewOnly
 verified=pf_check_reference(fn,finish,c);
 assert(~verified.blocked,'PolyFly:UnsafeReference','Reference failed dense verification');
end
timing=struct('nominal_seconds',nominalSeconds,'nominal_check_seconds',checkSeconds,'route_seconds',routeSeconds,'total_seconds',toc(totalClock));
workflow=struct('source_kind',kind,'policy',policy,'replanned',replanned,'used_polyfly',~isempty(plan),'preview_only',previewOnly,'source_check',sourceCheck,'offline',true,'timing',timing);
prepared=struct('handle',fn,'stop',stop,'finish',finish,'plan',plan,'nominal',nominal,'config',c,'workflow',workflow,'start',c.start,'scenario','pointmass');
end
