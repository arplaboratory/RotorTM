classdef PolyFlyWorkbench < handle
 properties
  Window;Axes;Log;Trajectory;Policy;Environment;Radius;Period;Duration;Height;Goal;TakeoffHeight;CircleHeightLabel;TakeoffHeightLabel
  PathTable;ObstaclesTable;WorkspaceTable;Seed;Count;MinSize;MaxSize;Spacing
  Horizon;Speed;Acceleration;Jerk;Margin;Grid;Mass;CableLength;PublishROS;RealTime;SpartanSpeed;TrackingStep
  PreviewButton;PlanButton;RunButton;GenerateButton;PlaceButton
  Prepared=[];PreviewData=[];LastError='';LastReport=[];ForestMetadata=[];Root;Busy=false
  RVizBridge=[];ScenePublishers=[]
  HandoffTakeoff=false
  ActiveKind='polyfly';DirectBounds=[-5 18;-5 5;0 .75];LegacyBounds=[-5 5;-5 5;0 .75]
 end
 methods
  function obj=PolyFlyWorkbench(visible)
   if nargin<1,visible='on';end
   obj.Root=fileparts(fileparts(mfilename('fullpath')));
   rotortm_add_paths;
   screen=get(groot,'ScreenSize');width=min(1360,screen(3)-80);height=min(830,screen(4)-130);
   obj.Window=uifigure('Name','RotorTM | PolyFly and Spartan','Position',[80 60 width height],'Visible',visible,'Color','w');
   if isprop(obj.Window,'Theme'),obj.Window.Theme='light';end
   obj.Window.CloseRequestFcn=@(~,~)obj.close();
   main=uigridlayout(obj.Window,[1,2]);main.ColumnWidth={430,'1x'};main.BackgroundColor='w';
   left=uigridlayout(main,[7,1]);left.RowHeight={30,'1x',34,34,34,24,35};left.BackgroundColor='w';left.RowSpacing=6;left.Padding=8;
   uilabel(left,'Text','1 quadrotor + 1 point-mass payload','FontWeight','bold');
   tabs=uitabgroup(left);
   trajTab=uitab(tabs,'Title','Trajectory');envTab=uitab(tabs,'Title','Environment');sysTab=uitab(tabs,'Title','System');
   g=uigridlayout(trajTab,[19,2]);g.ColumnWidth={160,'1x'};g.RowSpacing=4;g.Padding=8;g.RowHeight={25,25,25,25,25,25,25,80,24,25,25,25,25,25,25,25,25,25,'1x'};
   if isprop(g,'Scrollable'),g.Scrollable='on';end
   obj.Trajectory=obj.dropdown(g,1,'Baseline task',{'Circle','Min Derivative','Direct goal'},{'circle','minimum_derivative','polyfly'},'polyfly');
   obj.Goal=obj.text(g,2,'Payload goal [x y z] m','8 0 0.389');
   obj.Radius=obj.number(g,3,'Circle radius [m]',.6,[eps Inf]);
   obj.Period=obj.number(g,4,'Circle period [s]',20,[eps Inf]);
   obj.Duration=obj.number(g,5,'Circle cruise time [s]',16,[eps Inf]);
   [obj.Height,obj.CircleHeightLabel]=obj.number(g,6,'Circle height [m]',0,[0 Inf]);
   [obj.TakeoffHeight,obj.TakeoffHeightLabel]=obj.number(g,17,'Takeoff height [m]',.95,[.651 Inf]);
   obj.TakeoffHeight.Tooltip='Quadrotor height above the floor when navigation starts. The payload hangs 0.561 m below it.';
   obj.Height.Tooltip='Vertical takeoff height from (0, 0, 0) before cruising the circle at constant z.';
   label=uilabel(g,'Text','Min Derivative waypoints [x y z] m');label.Layout.Row=7;label.Layout.Column=[1 2];
   obj.PathTable=uitable(g,'Data',[0 0 0;.5 0 .15;2.5 0 0],'ColumnName',{'x','y','z'},'ColumnEditable',true(1,3),'RowName',[],'Tag','pf_input');
   obj.PathTable.Tooltip='Waypoints relative to the end of the vertical ascent. The first row is 0 0 0.';
   obj.PathTable.Layout.Row=8;obj.PathTable.Layout.Column=[1 2];obj.PathTable.CellEditCallback=@(~,~)obj.invalidate();
   b=uibutton(g,'Text','Add waypoint','ButtonPushedFcn',@(~,~)obj.addWaypoint(),'Tag','pf_input');b.Layout.Row=9;b.Layout.Column=1;
   b=uibutton(g,'Text','Delete last row','ButtonPushedFcn',@(~,~)obj.removeWaypoint(),'Tag','pf_input');b.Layout.Row=9;b.Layout.Column=2;
   obj.Policy=obj.dropdown(g,10,'Replanning policy',{'Always PolyFly'},{'always'},'always');
   obj.Horizon=obj.number(g,11,'Min. intervals (N)',80,[1 Inf]);
   obj.Speed=obj.number(g,12,'PF speed [m/s]',.6,[0 Inf]);
   obj.Acceleration=obj.number(g,13,'PF acceleration [m/s^2]',.4,[0 Inf]);
   obj.Jerk=obj.number(g,14,'PF jerk [m/s^3]',.8,[0 Inf]);
   obj.Margin=obj.number(g,15,'Safety margin [m]',.2,[eps Inf]);
   obj.Grid=obj.number(g,16,'A* grid [m]',.1,[eps Inf]);
   obj.Horizon.Tooltip='N time intervals and N+1 state nodes; N jerk vectors. Time steps are optimized, not seconds. The adapter may increase N.';
   obj.Grid.Tooltip='XY resolution of A* initialization. Smaller cells may resolve a narrow passage, with higher search cost. This does not reduce collision margins.';
   obj.Margin.Tooltip='Clearance from the FULL payload / cable / quadrotor envelope, on each side of an obstacle.';
   t=uilabel(g,'Text','Spartan flies to the payload goal. Preview and PolyFly use the selected baseline task.','WordWrap','on');t.Layout.Row=[18 19];t.Layout.Column=[1 2];
   g=uigridlayout(envTab,[15,2]);g.ColumnWidth={160,'1x'};g.RowHeight={28,32,28,28,28,28,28,28,150,28,30,36,24,100,'1x'};
   if isprop(g,'Scrollable'),g.Scrollable='on';end
   obj.Environment=obj.dropdown(g,1,'Environment',{'None','Single obstacle','Forest'},{'none','single','forest'},'single');
   obj.GenerateButton=uibutton(g,'Text','Generate / reset scene','Tag','pf_input','ButtonPushedFcn',@(~,~)obj.generateEnvironment());obj.GenerateButton.Layout.Row=2;obj.GenerateButton.Layout.Column=[1 2];
   obj.Seed=obj.number(g,3,'Forest seed',42,[0 2^32-1]);obj.Count=obj.number(g,4,'Forest count',3,[1 Inf]);
   obj.MinSize=obj.number(g,5,'Min. XY size [m]',.2,[eps Inf]);obj.MaxSize=obj.number(g,6,'Max. XY size [m]',.35,[eps Inf]);
   obj.Spacing=obj.number(g,7,'Obstacle spacing [m]',.15,[0 Inf]);
   label=uilabel(g,'Text','Edit obstacle centers and FULL dimensions [m]');label.Layout.Row=8;label.Layout.Column=[1 2];
   obj.ObstaclesTable=uitable(g,'Data',[3.5 -.48 .6 .35 .75 1.2],'ColumnName',{'cx','cy','cz','sx','sy','sz'},'ColumnEditable',true(1,6),'RowName',[],'Tag','pf_input');
   obj.ObstaclesTable.Layout.Row=9;obj.ObstaclesTable.Layout.Column=[1 2];obj.ObstaclesTable.CellEditCallback=@(~,~)obj.invalidate();
   b=uibutton(g,'Text','Add obstacle','Tag','pf_input','ButtonPushedFcn',@(~,~)obj.addObstacle());b.Layout.Row=10;b.Layout.Column=1;
   b=uibutton(g,'Text','Delete last row','Tag','pf_input','ButtonPushedFcn',@(~,~)obj.removeObstacle());b.Layout.Row=10;b.Layout.Column=2;
   obj.PlaceButton=uibutton(g,'Text','Place obstacle on nominal path','Tag','pf_input','ButtonPushedFcn',@(~,~)obj.placeObstacle());obj.PlaceButton.Layout.Row=11;obj.PlaceButton.Layout.Column=[1 2];
   label=uilabel(g,'Text','Same seed reproduces the scene. Replan after edits.','WordWrap','on');label.Layout.Row=12;label.Layout.Column=[1 2];
   label=uilabel(g,'Text','PolyFly position bounds [m]');label.Layout.Row=13;label.Layout.Column=[1 2];
   obj.WorkspaceTable=uitable(g,'Data',obj.DirectBounds,'ColumnName',{'min [m]','max [m]'},'RowName',{'x','y','z'},'ColumnEditable',[true true],'Tag','pf_input');
   obj.WorkspaceTable.Layout.Row=14;obj.WorkspaceTable.Layout.Column=[1 2];obj.WorkspaceTable.CellEditCallback=@(~,~)obj.invalidate();
   obj.WorkspaceTable.Tooltip='Position bounds used by PolyFly. These values are preserved; reference tasks do not expand them automatically.';
   g=uigridlayout(sysTab,[8,2]);g.ColumnWidth={165,'1x'};g.RowSpacing=4;g.Padding=8;g.RowHeight={30,30,30,30,34,40,42,'1x'};
   obj.Mass=obj.number(g,1,'Payload mass [kg]',.07,[eps Inf]);obj.CableLength=obj.number(g,2,'Cable length [m]',.561,[eps Inf]);
   obj.PublishROS=uicheckbox(g,'Text','Publish ROS / RViz','Value',~isempty(getenv('ROTORTM_MASTER_URI')),'Tag','pf_input');obj.PublishROS.Layout.Row=3;obj.PublishROS.Layout.Column=[1 2];
   obj.RealTime=uicheckbox(g,'Text','Play in real time','Value',true,'Tag','pf_input');obj.RealTime.Layout.Row=4;obj.RealTime.Layout.Column=[1 2];
   profiles=spartan_profiles();
   speeds=[profiles.speed];
   names=erase(string({profiles.bundle}),"_bundle.tar.gz");
   labels=names+" ("+string(speeds)+" m/s)";
   obj.SpartanSpeed=obj.dropdown(g,5,'Spartan model',cellstr(labels),num2cell(speeds),3);
   obj.SpartanSpeed.ValueChangedFcn=[];
   obj.SpartanSpeed.Tooltip='Choose a trained Spartan model. Its listed speed is the horizontal reference limit.';
   obj.TrackingStep=obj.number(g,6,'Spartan tracking step',3,[1 10]);
   obj.TrackingStep.RoundFractionalValues='on';obj.TrackingStep.ValueChangedFcn=[];
   obj.TrackingStep.Tooltip='Select a predicted payload state at step × 0.1 seconds ahead.';
   label=uilabel(g,'Text','One quadrotor, one point-mass payload, initially taut cable.','WordWrap','on');label.Layout.Row=7;label.Layout.Column=[1 2];
   obj.PreviewButton=uibutton(left,'Text','Preview nominal path','ButtonPushedFcn',@(~,~)obj.preview());
   obj.PreviewButton.Tooltip='Check the input path against obstacles and the configured safety margin.';
   obj.PlanButton=uibutton(left,'Text','Plan PolyFly baseline','ButtonPushedFcn',@(~,~)obj.planTrajectory());
   obj.RunButton=uibutton(left,'Text','Run Spartan','ButtonPushedFcn',@(~,~)obj.runFlight());
   uilabel(left,'Text','Guide: gray | PolyFly: purple | Prediction: green | Actual: red');
   b=uibutton(left,'Text','Top / 3D view','ButtonPushedFcn',@(~,~)obj.toggleView());
   right=uigridlayout(main,[2,1]);right.RowHeight={'1x',150};right.BackgroundColor='w';
   obj.Axes=uiaxes(right,'Color','w');view(obj.Axes,40,30);obj.Log=uitextarea(right,'Editable','off','Value',{'Set the payload goal and scene, then run Spartan. Plan a baseline to compare trajectories.'});
   obj.Trajectory.ValueChangedFcn=@(~,~)obj.kindChanged();
   obj.Environment.ValueChangedFcn=@(~,~)obj.generateEnvironment();
   obj.applyKind();obj.plotScene([]);movegui(obj.Window,'center');drawnow;
  end
  function [field,l]=number(obj,g,row,label,value,limits)
   l=uilabel(g,'Text',label);l.Layout.Row=row;l.Layout.Column=1;
   field=uieditfield(g,'numeric','Value',value,'Limits',limits,'Tag','pf_input','ValueChangedFcn',@(~,~)obj.invalidate());
   field.Layout.Row=row;field.Layout.Column=2;
  end
  function field=text(obj,g,row,label,value)
   l=uilabel(g,'Text',label);l.Layout.Row=row;l.Layout.Column=1;
   field=uieditfield(g,'text','Value',value,'Tag','pf_input','ValueChangedFcn',@(~,~)obj.invalidate());field.Layout.Row=row;field.Layout.Column=2;
  end
  function field=dropdown(obj,g,row,label,items,data,value)
   l=uilabel(g,'Text',label);l.Layout.Row=row;l.Layout.Column=1;
   field=uidropdown(g,'Items',items,'ItemsData',data,'Value',value,'Tag','pf_input','ValueChangedFcn',@(~,~)obj.invalidate());field.Layout.Row=row;field.Layout.Column=2;
  end
  function [settings,c]=inputs(obj,spartanOnly)
   if nargin<2,spartanOnly=false;end
   settings=struct('start',[0;0;0],'radius',obj.Radius.Value,'period',obj.Period.Value,'duration',obj.Duration.Value, ...
    'height',obj.Height.Value,'path',obj.PathTable.Data,'mass',obj.Mass.Value,'length',obj.CableLength.Value,'initial_slack',false);
   settings.length=.561;
   c=polyfly_single_obstacle;c.ground_height=settings.start(3)+settings.length-.95;c.margin=obj.Margin.Value;
   data=obj.ObstaclesTable.Data;
   assert(isnumeric(data)&&size(data,2)==6&&all(isfinite(data(:)))&&all(all(data(:,4:6)>0)), ...
    'PolyFly:Obstacles','Obstacles require six finite columns; full dimensions must be positive.');
   c.obstacles=struct('center',{},'size',{});
   for k=1:size(data,1),c.obstacles(k)=struct('center',data(k,1:3)','size',data(k,4:6)');end
   if spartanOnly
    settings.start(3)=obj.TakeoffHeight.Value-settings.length;
    c.start=settings.start;c.ground_height=0;c.goal=obj.payloadGoal();
    assert(c.goal(1)>c.start(1)&&c.goal(3)>c.payload_half(3), ...
     'Spartan:Goal','Enter a payload goal ahead of the camera (+x), with enough clearance above the floor.');
    return
   end
   c.horizon=round(obj.Horizon.Value);c.grid=obj.Grid.Value;
   bounds=obj.WorkspaceTable.Data;
   assert(isnumeric(bounds)&&isequal(size(bounds),[3 2])&&all(isfinite(bounds),'all')&&all(bounds(:,1)<bounds(:,2)),'PolyFly:Workspace','Enter finite min < max for x, y and z.');
   c.lower(1:3)=bounds(:,1);c.upper(1:3)=bounds(:,2);
   c.lower(4:6)=-obj.Speed.Value;c.upper(4:6)=obj.Speed.Value;
   c.lower(7:9)=-obj.Acceleration.Value;c.upper(7:9)=obj.Acceleration.Value;c.jerk_limit=obj.Jerk.Value;
   if strcmp(obj.Trajectory.Value,'circle')
    targetZ=settings.start(3)+settings.height;
    assert(targetZ>=c.lower(3)-1e-12&&targetZ<=c.upper(3)+1e-12,'PolyFly:CircleHeightBounds', ...
     'Circle height %.3f m puts the trajectory at z = %.3f m outside Environment bounds [%.3f, %.3f] m. Increase z max on the Environment tab.', ...
     settings.height,targetZ,c.lower(3),c.upper(3));
   end
   if ~strcmp(obj.Trajectory.Value,'circle')
    settings.start(3)=obj.TakeoffHeight.Value-settings.length;
    c.start=settings.start;c.ground_height=0;
    assert(settings.start(3)>=c.lower(3)&&settings.start(3)<=c.upper(3), ...
     'Spartan:TakeoffHeight','Takeoff height puts the payload outside Environment z bounds. Adjust takeoff height or z bounds.');
   end
   if strcmp(obj.Trajectory.Value,'polyfly')
    c.goal=obj.payloadGoal();
   end
   if strcmp(obj.Trajectory.Value,'polyfly')
    assert(c.goal(1)>0&&c.goal(3)>c.payload_half(3),'Spartan:Goal','Enter a goal ahead of the camera and above the floor.');
    assert(all(c.goal>=c.lower(1:3))&&all(c.goal<=c.upper(1:3)), ...
     'PolyFly:GoalBounds','The goal must be inside the Environment position bounds.');
    assert(obj.Speed.Value>0,'PolyFly:GoalSpeed','Enter a positive PolyFly speed for the baseline.');
    travelSeconds=max(abs(c.goal-c.start)./c.upper(4:6));
    c.horizon=max(c.horizon,ceil((travelSeconds+3)/c.max_dt)+2);
   end
   if strcmp(obj.Trajectory.Value,'minimum_derivative')
    assert(isnumeric(settings.path)&&size(settings.path,2)==3&&size(settings.path,1)>=2&&all(isfinite(settings.path(:))),'PolyFly:Waypoints','Enter at least two finite x y z waypoint rows.');
    assert(norm(settings.path(1,:)')<1e-9&&all(vecnorm(diff(settings.path,1,1),2,2)>1e-6),'PolyFly:Waypoints','The first waypoint must be 0 0 0; consecutive waypoints must differ.');
    settings.path=settings.path+settings.start.';
   end
  end
  function goal=payloadGoal(obj)
   goal=str2double(regexp(strtrim(obj.Goal.Value),'[,;\s]+','split')).';
   assert(numel(goal)==3&&all(isfinite(goal)),'PolyFly:Goal','Enter three finite goal coordinates: x y z.');
  end
  function [settings,c,takeoff]=missionInputs(obj,spartanOnly)
   if nargin<2,spartanOnly=false;end
   [settings,c]=obj.inputs(spartanOnly);
   staging=settings.start;
   if spartanOnly && obj.HandoffTakeoff
    takeoff=struct('start',staging,'height',0,'duration',0,'prescribed',true);
    return
   end
   if ~spartanOnly&&strcmp(obj.Trajectory.Value,'circle')
    settings.start(3)=settings.start(3)+settings.height;
    c.start=settings.start;
    settings.height=0;
   else
    staging(3)=min(settings.start(3),c.ground_height+c.payload_half(3)+.04);
   end
   lift=settings.start(3)-staging(3);
   [~,duration]=rotortm_vertical_climb(0,staging,lift);
   takeoff=struct('start',staging,'height',lift,'duration',duration);
   if duration>0
    setup=pf_pointmass_setup(settings.mass,settings.length);
    setup.start(1:3)=c.start;
    checkConfig=pf_configuration(c,setup);
    check=pf_check_reference(@(t,~)rotortm_vertical_climb(t,staging,lift),duration,checkConfig);
    assert(~check.blocked,'Spartan:TakeoffClearance','The vertical takeoff crosses an obstacle or its safety margin.');
   end
  end
  function preview(obj),obj.guard(@()obj.doPreview());end
  function planTrajectory(obj),obj.guard(@()obj.doPlan());end
  function runFlight(obj),obj.guard(@()obj.doRun());end
  function generateEnvironment(obj),obj.guard(@()obj.doEnvironment());end
  function placeObstacle(obj),obj.guard(@()obj.doPlace());end
  function doPreview(obj)
   obj.invalidate();[settings,c,takeoff]=obj.missionInputs();
   obj.PreviewData=pf_workflow(obj.Trajectory.Value,settings,c,obj.Policy.Value,true,@(message)obj.say(message));
   obj.PreviewData.takeoff=takeoff;obj.PreviewData.sketch=obj.inputSketch();
   obj.plotScene(obj.PreviewData);
   status=obj.previewStatus(obj.PreviewData.workflow.source_check);
   obj.say([status,'.']);
  end
  function message=previewStatus(~,check)
   if check.collides
    message='Input route intersects an obstacle';
   elseif check.blocked
    message='Input route violates the obstacle safety margin';
   else
    message='Input route passes the clearance check';
   end
  end
  function doPlan(obj)
   obj.invalidate();[settings,c,takeoff]=obj.missionInputs();
   if strcmp(obj.Environment.Value,'forest')
    assert(~isempty(obj.ForestMetadata),'PolyFly:ForestNotGenerated','Generate the Forest scene first.');
    expected=[round(obj.Seed.Value),round(obj.Count.Value),obj.MinSize.Value,obj.MaxSize.Value,obj.Spacing.Value];
    old=obj.ForestMetadata.options;previous=[old.seed,old.count,old.min_size,old.max_size,old.spacing];
    assert(isequal(expected,previous),'PolyFly:ForestChanged','Forest settings changed. Click Generate / reset scene first.');
   end
   obj.say('Planning the PolyFly baseline for this task and environment...');
   obj.reportPassages(c);
   prepared=pf_workflow(obj.Trajectory.Value,settings,c,'always',false,@(message)obj.say(message));
   prepared.takeoff=takeoff;prepared.sketch=obj.inputSketch();
   prepared.workflow.environment=obj.Environment.Value;
   if strcmp(obj.Environment.Value,'forest'),prepared.workflow.forest=obj.ForestMetadata;prepared.workflow.forest.edited=~isequal(obj.ObstaclesTable.Data,obj.ForestMetadata.generated_table);end
   obj.Prepared=prepared;obj.PreviewData=prepared;obj.plotScene(prepared);
   if prepared.workflow.used_polyfly,obj.say(sprintf('PolyFly solved: duration %.2f s. Independent collision check passed.',prepared.finish));
    timing=prepared.plan.timing;workflowTiming=prepared.workflow.timing;
    obj.say(sprintf('Elapsed %.2f s: reference/check %.2f s; A* %.2f s; model %.2f s; IPOPT %.2f s (%d iterations); verify %.2f s.', ...
     workflowTiming.total_seconds,workflowTiming.nominal_seconds+workflowTiming.nominal_check_seconds,workflowTiming.route_seconds+timing.preparation_seconds,timing.model_seconds,timing.solve_seconds,prepared.plan.iterations,timing.verification_seconds));
    obj.say(sprintf('Planned endpoint offset from requested goal: %.1f mm (Euclidean distance).',1000*norm(prepared.plan.X(1:3,end)-prepared.config.goal)));
    diagnostic=prepared.plan.verification;
    obj.say(sprintf('Sampled diagnostics: bounds %.3g; minimum clearance %.3f m; configured margin %.3f m.',diagnostic.bound_violation,min(diagnostic.min_verified_distance),prepared.config.margin));
    obj.say(sprintf('N = %d intervals; %d state nodes; optimized dt %.3f to %.3f s.',numel(prepared.plan.h),numel(prepared.plan.h)+1,min(prepared.plan.h),max(prepared.plan.h)));
   else,obj.say('Nominal trajectory verified and retained. Ready to run.');end
   if obj.PublishROS.Value,obj.publishBaseline(prepared,settings);end
   obj.say('PolyFly baseline ready for comparison.');
  end
  function publishBaseline(obj,prepared,settings)
   c=prepared.config;
   sketch=prepared.sketch;
   if exist('rosinit','file')&&exist('rosshutdown','file')
    rotortm_connect_ros;
    pf_clear_visualization;
    obj.ScenePublishers=pf_publish_scene(prepared.plan,prepared.handle,sketch,prepared.takeoff.start);
   else
    if isempty(obj.RVizBridge),obj.RVizBridge=spartan_rviz(obj.Root);end
    setup=pf_pointmass_setup(settings.mass,settings.length);
    obj.RVizBridge.scene(pf_depth_camera(c,true),c,[prepared.takeoff.start,prepared.plan.X(1:3,:)],sketch,setup.quad.mesh_path);
   end
  end
  function doRun(obj)
   [settings,c,takeoff]=obj.missionInputs(true);
   setup=pf_pointmass_setup(settings.mass,settings.length);
   setup.start(1:3)=settings.start;
   config=pf_configuration(c,setup);
   sketch=struct('start',takeoff.start,'goal',config.goal,'waypoints',zeros(3,0), ...
    'guide',[takeoff.start,config.start]);
   mission=struct('config',config,'takeoff',takeoff,'sketch',sketch,'plan',[],'handle',[], ...
    'workflow',struct('preview_only',false,'used_polyfly',false));
   if ~isempty(obj.Prepared)&&obj.Prepared.workflow.used_polyfly
    baseline=obj.Prepared.config;
    if isequal(baseline.start,config.start)&&isequal(baseline.goal,config.goal)&& ...
      isequal(baseline.obstacles,config.obstacles)&&baseline.mass_load==config.mass_load
     mission.plan=obj.Prepared.plan;
     mission.handle=obj.Prepared.handle;
     mission.finish=obj.Prepared.finish;
     mission.workflow=obj.Prepared.workflow;
    end
   end
   obj.runSpartan(mission);
  end
  function runSpartan(obj,prepared)
   obj.LastReport=[];
   obj.plotScene(prepared);
   style=pf_visual_style;
   trace=animatedline(obj.Axes,'Color',style.actual,'LineWidth',1.6,'DisplayName','Actual payload','Tag','pf_actual');
   addpoints(trace,prepared.takeoff.start(1),prepared.takeoff.start(2),prepared.takeoff.start(3));
   horizon=plot3(obj.Axes,nan,nan,nan,'Color',style.spartan,'LineWidth',2.2,'DisplayName','Spartan prediction');
   initial=zeros(19,1);initial(1:3)=prepared.takeoff.start;
   initial(7:9)=initial(1:3)+[0;0;prepared.config.cable_length];
   vehicle=obj.drawVehicle(initial);
   if isfield(prepared.takeoff,'prescribed')
    obj.say('Prescribed two-stage ascent and hover, then Spartan closed-loop flight.');
   elseif prepared.takeoff.duration>0
    obj.say('Climb vertically, then start Spartan at hover.');
   end
   if obj.PublishROS.Value
    obj.say('Starting Spartan and waiting for the first depth image in RViz...');
   else
    obj.say('Starting Spartan with online depth-based planning...');
   end
   report=run_spartan_demo('SceneConfig',prepared.config,'PolyFlyPlan',prepared.plan,'Takeoff',prepared.takeoff,'TaskSketch',prepared.sketch,'MaxSpeed',obj.SpartanSpeed.Value,'TrackingStep',obj.TrackingStep.Value,'RealTime',obj.RealTime.Value, ...
    'PublishROS',obj.PublishROS.Value,'WaitForDepthView',obj.PublishROS.Value,'FrameUpdate',@update,'RVizBridge',obj.RVizBridge);
   obj.LastReport=report;
   d=load(fullfile(report.output_dir,'history.mat'),'data','updates','diagnostics');
   actual=[d.data{1}(1:3,:),d.diagnostics.final_state(1:3)];
   prediction=zeros(3,0);
   if ~isempty(d.updates),prediction=d.updates(end).plan.payload;end
   obj.plotScene(prepared,actual,prediction);
   obj.drawVehicle(d.diagnostics.final_state);
   obj.say(sprintf('Spartan %g m/s. %s. Final payload %.3f m from goal at %.3f m/s. Peak speed %.2f m/s. Clearance %.3f m. Results in %s', ...
    report.spartan_speed_limit_mps,report.status,report.final_goal_error_m,report.final_payload_speed_mps, ...
    report.max_speed_mps,min(report.minimum_clearance_m),report.output_dir));
   assert(report.passed,'Spartan:FlightFailed','Spartan did not pass the goal and clearance checks. See the run results.');
   function update(~,state,path)
    addpoints(trace,state(1),state(2),state(3));
    set(vehicle(1),'XData',state(7),'YData',state(8),'ZData',state(9));
    set(vehicle(2),'XData',state(1),'YData',state(2),'ZData',state(3));
    set(vehicle(3),'XData',state([1,7]),'YData',state([2,8]),'ZData',state([3,9]));
    set(horizon,'XData',path(1,:),'YData',path(2,:),'ZData',path(3,:));
    drawnow limitrate
   end
  end
  function markers=drawVehicle(obj,state)
   markers=gobjects(1,3);
   quad=state(7:9);load=state(1:3);cable=[load,quad];
   markers(3)=plot3(obj.Axes,cable(1,:),cable(2,:),cable(3,:),'-','Color',[.64 .6 .6], ...
    'LineWidth',1.4,'HandleVisibility','off','Tag','pf_cable');
   markers(1)=plot3(obj.Axes,quad(1),quad(2),quad(3),'o','MarkerFaceColor',[.78 .13 .13], ...
    'MarkerEdgeColor',[.46 .04 .04],'MarkerSize',8,'HandleVisibility','off','Tag','pf_quad');
   markers(2)=plot3(obj.Axes,load(1),load(2),load(3),'o','MarkerFaceColor',[.745 .812 .941], ...
    'MarkerEdgeColor',[.30 .42 .58],'MarkerSize',7,'HandleVisibility','off','Tag','pf_payload');
  end
  function doEnvironment(obj)
   obj.invalidate();obj.ForestMetadata=[];
   switch obj.Environment.Value
    case 'none',obj.ObstaclesTable.Data=zeros(0,6);
    case 'single'
     if strcmp(obj.Trajectory.Value,'polyfly'),obj.ObstaclesTable.Data=[3.5 -.48 .6 .35 .75 1.2];
     else,obj.ObstaclesTable.Data=[1 0 0 .2 2 3];end
    case 'forest'
     [settings,c]=obj.inputs();setup=pf_pointmass_setup(settings.mass,settings.length);setup.start(1:3)=c.start;nominal=[];
     if strcmp(obj.Trajectory.Value,'polyfly')
      c.lower(1:2)=min(c.start(1:2),c.goal(1:2))-2.5;
      c.upper(1:2)=max(c.start(1:2),c.goal(1:2))+2.5;
     else
      nominal=pf_nominal(obj.Trajectory.Value,settings);
     end
     c=pf_task_config(c,setup,nominal);
     options=struct('seed',round(obj.Seed.Value),'count',round(obj.Count.Value),'min_size',obj.MinSize.Value,'max_size',obj.MaxSize.Value,'spacing',obj.Spacing.Value);
     if ~isempty(nominal),options.reference_point=obj.referencePoint(nominal);end
     [obstacles,obj.ForestMetadata]=generate_forest_matlab(c,options);
     data=zeros(numel(obstacles),6);for k=1:numel(obstacles),data(k,:)=[obstacles(k).center',obstacles(k).size'];end
     obj.ObstaclesTable.Data=data;obj.ForestMetadata.generated_table=data;
   end
   obj.plotScene([]);obj.say('Scene updated.');
  end
  function doPlace(obj)
   assert(ismember(obj.Trajectory.Value,{'circle','minimum_derivative'}),'PolyFly:ReferenceRequired','This button requires a Circle or Min Derivative reference.');
   [settings,~]=obj.inputs();nominal=pf_nominal(obj.Trajectory.Value,settings);point=obj.referencePoint(nominal);
   obj.Environment.Value='single';obj.ObstaclesTable.Data=[point(1:2)' point(3) .25 .35 3];obj.invalidate();obj.doPreview();
  end
  function point=referencePoint(~,nominal)
   p=nominal.state(1:3,:);score=min(vecnorm(p-p(:,1)),vecnorm(p-p(:,end)));
   [~,k]=max(score);point=p(:,k);
  end
  function addWaypoint(obj)
   data=obj.PathTable.Data;obj.PathTable.Data=[data;data(end,:)+[.5 0 0]];obj.invalidate();
  end
  function removeWaypoint(obj)
   if size(obj.PathTable.Data,1)>2,obj.PathTable.Data(end,:)=[];end;obj.invalidate();
  end
  function addObstacle(obj)
   obj.Environment.Value='single';obj.ObstaclesTable.Data=[obj.ObstaclesTable.Data;1 1 0 .3 .3 3];obj.invalidate();
  end
  function removeObstacle(obj)
   if ~isempty(obj.ObstaclesTable.Data),obj.ObstaclesTable.Data(end,:)=[];end;obj.invalidate();
  end
  function kindChanged(obj)
   kind=obj.Trajectory.Value;
   if ~strcmp(kind,obj.ActiveKind)
    if strcmp(obj.ActiveKind,'polyfly')
     obj.DirectBounds=obj.WorkspaceTable.Data;obj.WorkspaceTable.Data=obj.LegacyBounds;
    elseif strcmp(kind,'polyfly')
     obj.LegacyBounds=obj.WorkspaceTable.Data;obj.WorkspaceTable.Data=obj.DirectBounds;
    end
   end
   obj.ActiveKind=kind;obj.invalidate();obj.applyKind();
  end
  function applyKind(obj)
   forestMode=strcmp(obj.Environment.Value,'forest');
   for control={obj.Seed,obj.Count,obj.MinSize,obj.MaxSize,obj.Spacing},control{1}.Enable=obj.onOff(forestMode);end
   circleMode=strcmp(obj.Trajectory.Value,'circle');minMode=strcmp(obj.Trajectory.Value,'minimum_derivative');
   obj.Radius.Enable=obj.onOff(circleMode);obj.Period.Enable=obj.onOff(circleMode);obj.Duration.Enable=obj.onOff(circleMode);obj.Height.Enable=obj.onOff(circleMode);
   obj.Height.Visible=obj.onOff(circleMode);obj.CircleHeightLabel.Visible=obj.onOff(circleMode);
   obj.PathTable.Enable=obj.onOff(minMode);obj.Goal.Enable='on';
   obj.Policy.Enable='off';obj.CableLength.Enable='off';
   obj.TakeoffHeight.Enable=obj.onOff(~obj.HandoffTakeoff);
   obj.Goal.Tooltip='Fixed world-frame payload goal for Spartan and the Direct goal baseline.';
   obj.PreviewButton.Text='Preview nominal path';
   obj.PlanButton.Text='Plan PolyFly baseline';
   obj.RunButton.Text='Run Spartan';
   obj.PreviewButton.Enable='on';obj.PlanButton.Enable='on';obj.GenerateButton.Enable='on';obj.PlaceButton.Enable=obj.onOff(circleMode||minMode);
   obj.RunButton.Enable='on';
  end
  function invalidate(obj)
   obj.Prepared=[];obj.PreviewData=[];
   if ~isempty(obj.Axes)&&isvalid(obj.Axes),obj.plotScene([]);title(obj.Axes,'Parameters changed');end
  end
  function guard(obj,fn)
   if obj.Busy,return;end
   obj.Busy=true;obj.LastError='';controls=findall(obj.Window,'Tag','pf_input');
   for k=1:numel(controls),controls(k).Enable='off';end
   obj.PreviewButton.Enable='off';obj.PlanButton.Enable='off';obj.RunButton.Enable='off';drawnow;
   try,fn();catch ex
    obj.LastError=ex.message;
    if ~isempty(ex.cause),obj.LastError=sprintf('%s\n\n%s',obj.LastError,ex.cause{1}.message);end
    obj.say(['Failed: ' obj.LastError]);
    if strcmp(obj.Window.Visible,'on'),uialert(obj.Window,obj.LastError,'Simulation or validation error');end
   end
   if isvalid(obj.Window)
    for k=1:numel(controls),controls(k).Enable='on';end
    obj.Busy=false;obj.applyKind();drawnow;
   end
  end
  function say(obj,message)
   values=obj.Log.Value;if ischar(values),values={values};end
   values{end+1}=message;if numel(values)>30,values=values(end-29:end);end;obj.Log.Value=values;drawnow;
  end
  function sketch=inputSketch(obj)
   settings=struct('start',[0;0;0],'radius',obj.Radius.Value,'period',obj.Period.Value, ...
    'duration',obj.Duration.Value,'height',obj.Height.Value,'path',obj.PathTable.Data);
   tokens=regexp(strtrim(obj.Goal.Value),'[,;\s]+','split');goal=str2double(tokens);
   kind=obj.Trajectory.Value;
   if strcmp(kind,'circle')
    sketch=pf_input_sketch(kind,settings,goal);
   else
    settings.start(3)=obj.TakeoffHeight.Value-obj.CableLength.Value;
    if isnumeric(settings.path)&&size(settings.path,2)==3,settings.path=settings.path+settings.start.';end
    sketch=pf_input_sketch(kind,settings,goal);
    c=polyfly_single_obstacle;
    staging=settings.start;staging(3)=min(staging(3),c.payload_half(3)+.04);
    sketch.guide=[staging,sketch.guide];sketch.start=staging;
   end
  end
  function reportPassages(obj,c)
   info=pf_passage_diagnostics(c);
   obj.say(sprintf('Source A*: sampled obstacle edges; occupancy radius %.3f m; grid %.3f m.',info.occupancy_radius,info.grid));
  end
  function plotScene(obj,prepared,actual,prediction)
   if nargin<3,actual=zeros(3,0);end
   if nargin<4,prediction=zeros(3,0);end
   ax=obj.Axes;[az,el]=view(ax);oldView=[az el];style=pf_visual_style;
   % Reset also removes hidden obstacle and endpoint graphics.
   cla(ax,'reset');ax.Color='w';hold(ax,'on');
   data=obj.ObstaclesTable.Data;sketch=obj.inputSketch();
   if ~isempty(prepared)
    obstacles=prepared.config.obstacles;data=zeros(numel(obstacles),6);
    for k=1:numel(obstacles),data(k,:)=[obstacles(k).center',obstacles(k).size'];end
    if isfield(prepared,'sketch'),sketch=prepared.sketch;end
   end
   faces=[1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
   corners=[-1 -1 -1;1 -1 -1;1 1 -1;-1 1 -1;-1 -1 1;1 -1 1;1 1 1;-1 1 1];
   if isempty(data),data=zeros(0,6);end
   boxes=data(all(isfinite(data),2)&all(data(:,4:6)>0,2),:);
   halfSize=boxes(:,4:6)/2;
   for k=1:size(boxes,1)
    patch(ax,'Vertices',corners.*halfSize(k,:)+boxes(k,1:3),'Faces',faces,'FaceColor',style.obstacle,'FaceAlpha',.3,'EdgeColor',[.2 .4 .5],'HandleVisibility','off');
   end
   altitude=[0;0;obj.CableLength.Value];
   scenePoints=[sketch.guide,sketch.start,sketch.goal,sketch.waypoints,actual, ...
    sketch.guide+altitude,actual+altitude, ...
    (boxes(:,1:3)-halfSize)',(boxes(:,1:3)+halfSize)'];
   heading='Input guide / reference / actual payload';
   guideColor=style.guide;guideWidth=1.1;
   if ~isempty(prepared)&&prepared.workflow.preview_only
    check=prepared.workflow.source_check;
    heading=['Preview | ' obj.previewStatus(check)];
    if check.blocked,guideColor=[.83 .43 .09];guideWidth=1.8;end
   end
   p=sketch.guide;
   if isempty(prepared)||~isfield(prepared,'plan')||~isempty(prepared.plan)||prepared.workflow.preview_only
    plot3(ax,p(1,:),p(2,:),p(3,:),'--','Color',guideColor,'LineWidth',guideWidth,'DisplayName','Input guide','Tag','pf_guide');
   end
   if ~isempty(prepared)&&~isempty(prepared.handle)
    t=unique([0:.04:prepared.finish,prepared.finish]);p=zeros(3,numel(t));
    for k=1:numel(t),s=prepared.handle(t(k),[]);p(:,k)=s.pos_des;end
    if isfield(prepared,'takeoff'),p=[prepared.takeoff.start,p];end
    name='Reference trajectory';if prepared.workflow.used_polyfly,name='PolyFly baseline';end
    plot3(ax,p(1,:),p(2,:),p(3,:),'Color',style.reference,'LineWidth',2.2,'DisplayName',name,'Tag','pf_reference');
    scenePoints=[scenePoints,p];
   end
   if ~isempty(actual)
    p=prediction;
    if isempty(p),p=nan(3,1);end
    plot3(ax,p(1,:),p(2,:),p(3,:),'Color',style.spartan,'LineWidth',2.2,'DisplayName','Spartan prediction','Tag','spartan_reference');
    scenePoints=[scenePoints,p(:,all(isfinite(p),1))];
   end
   p=sketch.waypoints;
   if ~isempty(p),scatter3(ax,p(1,:),p(2,:),p(3,:),52,style.waypoint,'o','LineWidth',1.5,'DisplayName','Waypoints','Tag','pf_waypoints');end
   p=sketch.start;scatter3(ax,p(1),p(2),p(3),75,style.start,'o','LineWidth',1.8,'DisplayName','Start','Tag','pf_start');
   p=sketch.goal;scatter3(ax,p(1),p(2),p(3),120,style.goal,'pentagram','filled','DisplayName','Goal','Tag','pf_goal');
   if ~isempty(actual)
    plot3(ax,actual(1,:),actual(2,:),actual(3,:),'Color',style.actual,'LineWidth',1.3,'DisplayName','Actual payload','Tag','pf_actual');
   end
   % Fit the plotted geometry once. Rotation must not expand the data limits.
   scenePoints=scenePoints(:,all(isfinite(scenePoints),1));
   lower=min(scenePoints,[],2);upper=max(scenePoints,[],2);
   span=upper-lower;sceneSpan=max(span);
   if sceneSpan==0,sceneSpan=1;end
   center=lower+span/2;
   extent=max(1.12*span,0.10*sceneSpan);
   limits=[center-extent/2,center+extent/2];
   axis(ax,reshape(limits.',1,[]));
   ax.DataAspectRatio=[1,1,1];
   ax.PlotBoxAspectRatio=extent.'/max(extent);
   grid(ax,'on');xlabel(ax,'x (m)');ylabel(ax,'y (m)');zlabel(ax,'z (m)');
   view(ax,oldView);
   % Keep framing automatic as the view direction or preview size changes.
   ax.CameraViewAngleMode='auto';
   title(ax,heading);legend(ax,'show','Location','best');
   ax.XColor='k';ax.YColor='k';ax.ZColor='k';drawnow;
  end
  function toggleView(obj)
   [~,el]=view(obj.Axes);if abs(el-90)<1,view(obj.Axes,40,30);else,view(obj.Axes,2);end
  end
  function close(obj)
   if obj.Busy,uialert(obj.Window,'Wait for the current calculation or simulation to finish.','Busy');return;end
   obj.RVizBridge=[];obj.ScenePublishers=[];
   delete(obj.Window);
  end
  function value=onOff(~,condition),if condition,value='on';else,value='off';end,end
 end
end
