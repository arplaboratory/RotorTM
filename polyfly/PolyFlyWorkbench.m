classdef PolyFlyWorkbench < handle
 properties
  OutputMode;ReplayButton;ReplayFile=''
  Window;Axes;Log;Trajectory;Policy;Environment;Radius;Period;Duration;Height;Goal
  PathTable;ObstaclesTable;WorkspaceTable;Seed;Count;MinSize;MaxSize;Spacing
  Horizon;Speed;Acceleration;Jerk;Margin;Grid;Mass;CableLength;PublishROS;RealTime
  PreviewButton;PlanButton;RunButton;GenerateButton;PlaceButton
  Prepared=[];PreviewData=[];LastError='';LastReport=[];ForestMetadata=[];Root;Busy=false
 end
 methods
  function obj=PolyFlyWorkbench(visible,online)
   if nargin<1,visible='on';end
   if nargin<2,online=false;end
   obj.Root=fileparts(fileparts(mfilename('fullpath')));
   rotortm_add_paths;
   screen=get(groot,'ScreenSize');width=min(1360,screen(3)-80);height=min(830,screen(4)-130);
   obj.Window=uifigure('Name','RotorTM + PolyFly | Single quadrotor and payload','Position',[80 60 width height],'Visible',visible,'Color','w');
   if isprop(obj.Window,'Theme'),obj.Window.Theme='light';end
   obj.Window.CloseRequestFcn=@(~,~)obj.close();
   main=uigridlayout(obj.Window,[1,2]);main.ColumnWidth={430,'1x'};main.BackgroundColor='w';
   left=uigridlayout(main,[7,1]);left.RowHeight={30,'1x',34,34,34,24,35};left.BackgroundColor='w';left.RowSpacing=6;left.Padding=8;
   if online,left.RowHeight={30,'1x',34,34,34,34,24,35};end
   uilabel(left,'Text','1 quadrotor + 1 point-mass payload','FontWeight','bold');
   tabs=uitabgroup(left);
   trajTab=uitab(tabs,'Title','Trajectory');envTab=uitab(tabs,'Title','Environment');sysTab=uitab(tabs,'Title','System');
   g=uigridlayout(trajTab,[18,2]);g.ColumnWidth={160,'1x'};g.RowSpacing=4;g.Padding=8;g.RowHeight={25,25,25,25,25,25,25,80,24,25,25,25,25,25,25,25,25,'1x'};
   obj.Trajectory=obj.dropdown(g,1,'Trajectory type',{'Circle','Min Derivative','PolyFly (direct)'},{'circle','minimum_derivative','polyfly'},'polyfly');
   obj.Goal=obj.text(g,2,'Goal [x y z] m','2.5 0 0');
   obj.Goal.Tooltip='Requested target. PolyFly allows +/-0.05 m per position coordinate at its terminal node.';
   obj.Radius=obj.number(g,3,'Circle radius [m]',.6,[eps Inf]);
   obj.Period=obj.number(g,4,'Circle period [s]',20,[eps Inf]);
   obj.Duration=obj.number(g,5,'Circle cruise time [s]',16,[eps Inf]);
   obj.Height=obj.number(g,6,'Circle height [m]',0,[0 Inf]);
   obj.Height.Tooltip='Vertical takeoff height from (0, 0, 0) before cruising the circle at constant z.';
   label=uilabel(g,'Text','Min Derivative waypoints [x y z] m');label.Layout.Row=7;label.Layout.Column=[1 2];
   obj.PathTable=uitable(g,'Data',[0 0 0;.5 0 .15;2.5 0 0],'ColumnName',{'x','y','z'},'ColumnEditable',true(1,3),'RowName',[],'Tag','pf_input');
   obj.PathTable.Tooltip='Nominal waypoints. PolyFly replanning allows deviation from intermediate points; they are soft path guidance.';
   obj.PathTable.Layout.Row=8;obj.PathTable.Layout.Column=[1 2];obj.PathTable.CellEditCallback=@(~,~)obj.invalidate();
   b=uibutton(g,'Text','Add waypoint','ButtonPushedFcn',@(~,~)obj.addWaypoint(),'Tag','pf_input');b.Layout.Row=9;b.Layout.Column=1;
   b=uibutton(g,'Text','Delete last row','ButtonPushedFcn',@(~,~)obj.removeWaypoint(),'Tag','pf_input');b.Layout.Row=9;b.Layout.Column=2;
   obj.Policy=obj.dropdown(g,10,'Replanning policy',{'PolyFly if blocked','Always PolyFly'},{'if_blocked','always'},'if_blocked');
   obj.Horizon=obj.number(g,11,'Min. intervals (N)',80,[1 Inf]);
   obj.Speed=obj.number(g,12,'PF speed [m/s]',.6,[0 Inf]);
   obj.Acceleration=obj.number(g,13,'PF acceleration [m/s^2]',.4,[0 Inf]);
   obj.Jerk=obj.number(g,14,'PF jerk [m/s^3]',.8,[0 Inf]);
   obj.Margin=obj.number(g,15,'Safety margin [m]',.2,[eps Inf]);
   obj.Grid=obj.number(g,16,'A* grid [m]',.1,[eps Inf]);
   obj.Horizon.Tooltip='N time intervals and N+1 state nodes; N jerk vectors. Time steps are optimized, not seconds. The adapter may increase N.';
   obj.Grid.Tooltip='XY resolution of A* initialization. Smaller cells may resolve a narrow passage, with higher search cost. This does not reduce collision margins.';
   obj.Margin.Tooltip='Clearance from the FULL payload / cable / quadrotor envelope, on each side of an obstacle.';
   t=uilabel(g,'Text','Input guides update immediately. Preview, plan, then run.','WordWrap','on');t.Layout.Row=[17 18];t.Layout.Column=[1 2];
   g=uigridlayout(envTab,[15,2]);g.ColumnWidth={160,'1x'};g.RowHeight={28,32,28,28,28,28,28,28,150,28,30,36,24,100,'1x'};
   if isprop(g,'Scrollable'),g.Scrollable='on';end
   obj.Environment=obj.dropdown(g,1,'Environment',{'None','Single obstacle','Forest'},{'none','single','forest'},'single');
   obj.GenerateButton=uibutton(g,'Text','Generate / reset scene','Tag','pf_input','ButtonPushedFcn',@(~,~)obj.generateEnvironment());obj.GenerateButton.Layout.Row=2;obj.GenerateButton.Layout.Column=[1 2];
   obj.Seed=obj.number(g,3,'Forest seed',42,[0 2^32-1]);obj.Count=obj.number(g,4,'Forest count',3,[1 Inf]);
   obj.MinSize=obj.number(g,5,'Min. XY size [m]',.2,[eps Inf]);obj.MaxSize=obj.number(g,6,'Max. XY size [m]',.35,[eps Inf]);
   obj.Spacing=obj.number(g,7,'Obstacle spacing [m]',.15,[0 Inf]);
   label=uilabel(g,'Text','Edit obstacle centers and FULL dimensions [m]');label.Layout.Row=8;label.Layout.Column=[1 2];
   obj.ObstaclesTable=uitable(g,'Data',[1 0 0 .2 2 3],'ColumnName',{'cx','cy','cz','sx','sy','sz'},'ColumnEditable',true(1,6),'RowName',[],'Tag','pf_input');
   obj.ObstaclesTable.Layout.Row=9;obj.ObstaclesTable.Layout.Column=[1 2];obj.ObstaclesTable.CellEditCallback=@(~,~)obj.invalidate();
   b=uibutton(g,'Text','Add obstacle','Tag','pf_input','ButtonPushedFcn',@(~,~)obj.addObstacle());b.Layout.Row=10;b.Layout.Column=1;
   b=uibutton(g,'Text','Delete last row','Tag','pf_input','ButtonPushedFcn',@(~,~)obj.removeObstacle());b.Layout.Row=10;b.Layout.Column=2;
   obj.PlaceButton=uibutton(g,'Text','Place obstacle on nominal path','Tag','pf_input','ButtonPushedFcn',@(~,~)obj.placeObstacle());obj.PlaceButton.Layout.Row=11;obj.PlaceButton.Layout.Column=[1 2];
   label=uilabel(g,'Text','Same seed reproduces the scene. Replan after edits.','WordWrap','on');label.Layout.Row=12;label.Layout.Column=[1 2];
   label=uilabel(g,'Text','PolyFly position bounds [m]');label.Layout.Row=13;label.Layout.Column=[1 2];
   base=polyfly_single_obstacle;
   obj.WorkspaceTable=uitable(g,'Data',[-5 5;-5 5;base.lower(3) base.upper(3)],'ColumnName',{'min [m]','max [m]'},'RowName',{'x','y','z'},'ColumnEditable',[true true],'Tag','pf_input');
   obj.WorkspaceTable.Layout.Row=14;obj.WorkspaceTable.Layout.Column=[1 2];obj.WorkspaceTable.CellEditCallback=@(~,~)obj.invalidate();
   obj.WorkspaceTable.Tooltip='Position bounds used by PolyFly. These values are preserved; reference tasks do not expand them automatically.';
   g=uigridlayout(sysTab,[8,2]);g.ColumnWidth={140,'1x'};g.RowSpacing=4;g.Padding=8;g.RowHeight={30,30,30,30,40,60,35,'1x'};
   obj.Mass=obj.number(g,1,'Payload mass [kg]',.07,[eps Inf]);obj.CableLength=obj.number(g,2,'Cable length [m]',.5,[eps Inf]);
   obj.PublishROS=uicheckbox(g,'Text','Publish ROS / RViz','Value',~isempty(getenv('ROTORTM_MASTER_URI')),'Tag','pf_input');obj.PublishROS.Layout.Row=3;obj.PublishROS.Layout.Column=[1 2];
   obj.RealTime=uicheckbox(g,'Text','Play in real time','Value',true,'Tag','pf_input');obj.RealTime.Layout.Row=4;obj.RealTime.Layout.Column=[1 2];
   label=uilabel(g,'Text','Quadrotor: 0.25 kg. Payload mass is configurable.','WordWrap','on');label.Layout.Row=5;label.Layout.Column=[1 2];
   label=uilabel(g,'Text','Offline replanning before takeoff. One quadrotor, one point mass, initially taut cable.','WordWrap','on');label.Layout.Row=6;label.Layout.Column=[1 2];
   obj.PreviewButton=uibutton(left,'Text','1  Preview nominal trajectory','ButtonPushedFcn',@(~,~)obj.preview());
   obj.PlanButton=uibutton(left,'Text','2  Check / plan with PolyFly','ButtonPushedFcn',@(~,~)obj.planTrajectory());
   if online
    obj.PublishROS.Value=false;obj.PublishROS.Enable='off';obj.PublishROS.Tag='pf_online_ros';
    obj.RealTime.Text='Pace live 3D at simulation speed';
    bar=uigridlayout(left,[1 2],'ColumnWidth',{'1x',155},'Padding',[0 0 0 0],'BackgroundColor','w');
    obj.OutputMode=uidropdown(bar,'Items',{'Watch live 3D','Export RViz replay'}, ...
     'ItemsData',{'live','rviz'},'Tag','pf_input','Tooltip','Select how to view the next flight.');
    obj.ReplayButton=uibutton(bar,'Text','Show RViz ZIP','Enable','off','Tag','pf_input', ...
     'Tooltip','Open the last flight ZIP folder in Files. Right-click the ZIP and choose Download.', ...
     'ButtonPushedFcn',@(~,~)obj.guard(@()obj.showReplay()));
   end
   obj.RunButton=uibutton(left,'Text','3  Run verified trajectory','Enable','off','ButtonPushedFcn',@(~,~)obj.runFlight());
   uilabel(left,'Text','Guide: gray | Reference: purple | Actual: red');
   b=uibutton(left,'Text','Top / 3D view','ButtonPushedFcn',@(~,~)obj.toggleView());
   right=uigridlayout(main,[2,1]);right.RowHeight={'1x',150};right.BackgroundColor='w';
   obj.Axes=uiaxes(right,'Color','w');obj.Log=uitextarea(right,'Editable','off','Value',{'Edit inputs to see guides immediately. Preview, plan, then run.'});
   obj.Trajectory.ValueChangedFcn=@(~,~)obj.kindChanged();
   obj.Environment.ValueChangedFcn=@(~,~)obj.generateEnvironment();
   obj.applyKind();obj.plotScene([]);movegui(obj.Window,'center');drawnow;
  end
  function field=number(obj,g,row,label,value,limits)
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
  function [settings,c]=inputs(obj)
   settings=struct('start',[0;0;0],'radius',obj.Radius.Value,'period',obj.Period.Value,'duration',obj.Duration.Value, ...
    'height',obj.Height.Value,'path',obj.PathTable.Data,'mass',obj.Mass.Value,'length',obj.CableLength.Value,'initial_slack',false);
   c=polyfly_single_obstacle;c.horizon=round(obj.Horizon.Value);c.margin=obj.Margin.Value;c.grid=obj.Grid.Value;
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
   if strcmp(obj.Trajectory.Value,'polyfly')
    tokens=regexp(strtrim(obj.Goal.Value),'[,;\s]+','split');v=str2double(tokens);
    assert(numel(v)==3&&all(isfinite(v)),'PolyFly:Goal','Enter three finite goal coordinates: x y z.');c.goal=v(:);
   end
   data=obj.ObstaclesTable.Data;
   assert(isnumeric(data)&&size(data,2)==6&&all(isfinite(data(:)))&&all(all(data(:,4:6)>0)),'PolyFly:Obstacles','Obstacles require six finite columns; full dimensions must be positive.');
   c.obstacles=struct('center',{},'size',{});
   for k=1:size(data,1),c.obstacles(k)=struct('center',data(k,1:3)','size',data(k,4:6)');end
   if strcmp(obj.Trajectory.Value,'minimum_derivative')
    assert(isnumeric(settings.path)&&size(settings.path,2)==3&&size(settings.path,1)>=2&&all(isfinite(settings.path(:))),'PolyFly:Waypoints','Enter at least two finite x y z waypoint rows.');
    assert(norm(settings.path(1,:)')<1e-9&&all(vecnorm(diff(settings.path,1,1),2,2)>1e-6),'PolyFly:Waypoints','The first waypoint must be 0 0 0; consecutive waypoints must differ.');
   end
  end
  function preview(obj),obj.guard(@()obj.doPreview());end
  function planTrajectory(obj),obj.guard(@()obj.doPlan());end
  function runFlight(obj),obj.guard(@()obj.doRun());end
  function generateEnvironment(obj),obj.guard(@()obj.doEnvironment());end
  function placeObstacle(obj),obj.guard(@()obj.doPlace());end
  function doPreview(obj)
   obj.invalidate();[settings,c]=obj.inputs();obj.say('Checking obstacle clearance of the complete nominal system...');
   obj.PreviewData=pf_workflow(obj.Trajectory.Value,settings,c,obj.Policy.Value,true);obj.plotScene(obj.PreviewData);
   if isempty(obj.PreviewData.nominal),obj.say('Direct PolyFly: set the goal and obstacles, then click Plan.');
   elseif obj.PreviewData.workflow.source_check.blocked,obj.say('The nominal trajectory violates obstacle clearance. Click Plan to replan.');
   elseif strcmp(obj.Policy.Value,'always'),obj.say('The nominal trajectory is clear. Always PolyFly will still plan a route.');
   else,obj.say('The nominal trajectory is clear. PolyFly if blocked will keep it.');end
  end
  function doPlan(obj)
   obj.invalidate();[settings,c]=obj.inputs();obj.say('Checking and planning. Circle retains traversal order; intermediate Min Derivative waypoints are soft guidance.');obj.reportPassages(c);
   if strcmp(obj.Environment.Value,'forest')
    assert(~isempty(obj.ForestMetadata),'PolyFly:ForestNotGenerated','Generate the Forest scene first.');
    expected=[round(obj.Seed.Value),round(obj.Count.Value),obj.MinSize.Value,obj.MaxSize.Value,obj.Spacing.Value];
    old=obj.ForestMetadata.options;previous=[old.seed,old.count,old.min_size,old.max_size,old.spacing];
    assert(isequal(expected,previous),'PolyFly:ForestChanged','Forest settings changed. Click Generate / reset scene first.');
   end
   prepared=pf_workflow(obj.Trajectory.Value,settings,c,obj.Policy.Value,false,@(message)obj.say(message));prepared.workflow.environment=obj.Environment.Value;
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
  end
  function doRun(obj)
   assert(~isempty(obj.Prepared),'PolyFly:NotPrepared','Plan first; parameter changes require replanning.');
   obj.LastReport=[];obj.ReplayFile='';
   online=~isempty(obj.OutputMode);
   live=online && strcmp(obj.OutputMode.Value,'live');
   prepared=obj.Prepared;
   if obj.PublishROS.Value
    obj.say('Waiting for the first RViz depth image before starting the flight...');
   else
    obj.say('Running the single-quadrotor point-mass simulation...');
   end
   out=fullfile(obj.Root,'results','polyfly_interactive','gui_runs',char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
   report=run_rotortm_demo('Scenario','pointmass','Trajectory',prepared.workflow.source_kind,'PreparedTrajectory',prepared, ...
    'PayloadMass',prepared.config.mass_load,'CableLength',prepared.config.cable_length, ...
    'PublishROS',obj.PublishROS.Value,'ConnectROS',obj.PublishROS.Value,'WaitForDepthView',obj.PublishROS.Value, ...
    'RealTime',obj.RealTime.Value && (~online || live),'Visualize',false,'NativeViewer',live,'OutputDir',out);
   obj.LastReport=report;d=load(fullfile(out,'history.mat'),'data');
   obj.plotScene(prepared,d.data{1}(1:3,:));
   assert(report.passed,'PolyFly:FlightFailed','Simulation finished but validation failed. See the results directory.');
   obj.say(sprintf('Passed: RMSE %.3f m; endpoint tracking %.3f mm; requested-goal error %.1f mm. Results: %s',report.rmse,report.endpoint_error*1000,report.requested_goal_error*1000,out));
   if online
    if ~live,obj.exportReplay();end
    obj.say('Click Show RViz ZIP to download this flight without running it again.');
   end
  end
  function exportReplay(obj)
   obj.ReplayFile=pf_export_rviz(fullfile(obj.LastReport.output_dir,'history.mat'));
  end
  function showReplay(obj)
   if ~isfile(obj.ReplayFile),obj.exportReplay();end
   cd(fileparts(obj.ReplayFile));
   msg='In the MATLAB Online Files panel, right-click the ZIP and choose Download. Extract it locally and open Replay.cmd (WSL) or run bash replay.sh (Linux).';
   obj.say(msg);
   if strcmp(obj.Window.Visible,'on'),uialert(obj.Window,msg,'RViz replay ready','Icon','info');end
  end
  function doEnvironment(obj)
   obj.invalidate();obj.ForestMetadata=[];
   switch obj.Environment.Value
    case 'none',obj.ObstaclesTable.Data=zeros(0,6);
    case 'single',obj.ObstaclesTable.Data=[1 0 0 .2 2 3];
    case 'forest'
     [settings,c]=obj.inputs();setup=pf_pointmass_setup(settings.mass,settings.length);nominal=[];
     if ~strcmp(obj.Trajectory.Value,'polyfly'),nominal=pf_nominal(obj.Trajectory.Value,settings);end
     c=pf_task_config(c,setup,nominal);
     options=struct('seed',round(obj.Seed.Value),'count',round(obj.Count.Value),'min_size',obj.MinSize.Value,'max_size',obj.MaxSize.Value,'spacing',obj.Spacing.Value);
     if ~isempty(nominal),options.reference_point=obj.referencePoint(nominal);end
     [obstacles,obj.ForestMetadata]=generate_forest_matlab(c,options);
     data=zeros(numel(obstacles),6);for k=1:numel(obstacles),data(k,:)=[obstacles(k).center',obstacles(k).size'];end
     obj.ObstaclesTable.Data=data;obj.ForestMetadata.generated_table=data;
   end
   obj.plotScene([]);obj.say('Scene updated. Preview the nominal trajectory, then plan.');
  end
  function doPlace(obj)
   assert(~strcmp(obj.Trajectory.Value,'polyfly'),'PolyFly:ReferenceRequired','This button requires a Circle or Min Derivative reference.');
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
  function kindChanged(obj),obj.invalidate();obj.applyKind();end
  function applyKind(obj)
   forestMode=strcmp(obj.Environment.Value,'forest');
   for control={obj.Seed,obj.Count,obj.MinSize,obj.MaxSize,obj.Spacing},control{1}.Enable=obj.onOff(forestMode);end
   circleMode=strcmp(obj.Trajectory.Value,'circle');minMode=strcmp(obj.Trajectory.Value,'minimum_derivative');
   obj.Radius.Enable=obj.onOff(circleMode);obj.Period.Enable=obj.onOff(circleMode);obj.Duration.Enable=obj.onOff(circleMode);obj.Height.Enable=obj.onOff(circleMode);
   obj.PathTable.Enable=obj.onOff(minMode);obj.Goal.Enable=obj.onOff(strcmp(obj.Trajectory.Value,'polyfly'));obj.Policy.Enable=obj.onOff(~strcmp(obj.Trajectory.Value,'polyfly'));
   obj.PreviewButton.Enable='on';obj.PlanButton.Enable='on';obj.GenerateButton.Enable='on';obj.PlaceButton.Enable=obj.onOff(~strcmp(obj.Trajectory.Value,'polyfly'));
   obj.RunButton.Enable=obj.onOff(~isempty(obj.Prepared));
   if ~isempty(obj.ReplayButton)
    obj.ReplayButton.Enable=obj.onOff(~isempty(obj.LastReport) && obj.LastReport.passed);
   end
  end
  function invalidate(obj)
   obj.Prepared=[];obj.PreviewData=[];
   if ~isempty(obj.ReplayButton)
    obj.LastReport=[];obj.ReplayFile='';obj.ReplayButton.Enable='off';
   end
   if ~isempty(obj.Axes)&&isvalid(obj.Axes),obj.plotScene([]);title(obj.Axes,'Parameters changed. Preview or plan again.');end
   if ~isempty(obj.RunButton)&&isvalid(obj.RunButton),obj.RunButton.Enable='off';end
  end
  function guard(obj,fn)
   if obj.Busy,return;end
   obj.Busy=true;obj.LastError='';controls=findall(obj.Window,'Tag','pf_input');
   for k=1:numel(controls),controls(k).Enable='off';end
   obj.PreviewButton.Enable='off';obj.PlanButton.Enable='off';obj.RunButton.Enable='off';drawnow;
   try,fn();catch ex
    obj.LastError=ex.message;obj.say(['Failed: ' ex.message]);
    if strcmp(obj.Window.Visible,'on'),uialert(obj.Window,ex.message,'Not started or validation failed');end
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
   sketch=pf_input_sketch(obj.Trajectory.Value,settings,goal);
  end
  function reportPassages(obj,c)
   info=pf_passage_diagnostics(c);
   obj.say(sprintf('Source A*: sampled obstacle edges; occupancy radius %.3f m; grid %.3f m.',info.occupancy_radius,info.grid));
  end
  function plotScene(obj,prepared,actual)
   if nargin<3,actual=zeros(3,0);end
   ax=obj.Axes;[az,el]=view(ax);oldView=[az el];style=pf_visual_style;
   % Reset also removes hidden obstacle and endpoint graphics.
   cla(ax,'reset');ax.Color='w';hold(ax,'on');
   data=obj.ObstaclesTable.Data;sketch=obj.inputSketch();
   if ~isempty(prepared)
    obstacles=prepared.config.obstacles;data=zeros(numel(obstacles),6);
    for k=1:numel(obstacles),data(k,:)=[obstacles(k).center',obstacles(k).size'];end
    settings=[];if ~isempty(prepared.nominal),settings=prepared.nominal.settings;end
    if ~isempty(settings),sketch=pf_input_sketch(prepared.workflow.source_kind,settings,prepared.stop);
    else,sketch=struct('start',prepared.start,'goal',prepared.config.goal,'waypoints',zeros(3,0),'guide',[prepared.start,prepared.stop]);end
   end
   faces=[1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
   corners=[-1 -1 -1;1 -1 -1;1 1 -1;-1 1 -1;-1 -1 1;1 -1 1;1 1 1;-1 1 1];
   if isempty(data),data=zeros(0,6);end
   boxes=data(all(isfinite(data),2)&all(data(:,4:6)>0,2),:);
   halfSize=boxes(:,4:6)/2;
   for k=1:size(boxes,1)
    patch(ax,'Vertices',corners.*halfSize(k,:)+boxes(k,1:3),'Faces',faces,'FaceColor',style.obstacle,'FaceAlpha',.3,'EdgeColor',[.2 .4 .5],'HandleVisibility','off');
   end
   scenePoints=[sketch.guide,sketch.start,sketch.goal,sketch.waypoints,actual, ...
    (boxes(:,1:3)-halfSize)',(boxes(:,1:3)+halfSize)'];
   p=sketch.guide;plot3(ax,p(1,:),p(2,:),p(3,:),'--','Color',style.guide,'LineWidth',1.1,'DisplayName','Input guide','Tag','pf_guide');
   if ~isempty(prepared)&&~isempty(prepared.handle)
    t=unique([0:.04:prepared.finish,prepared.finish]);p=zeros(3,numel(t));
    for k=1:numel(t),s=prepared.handle(t(k),[]);p(:,k)=s.pos_des;end
    plot3(ax,p(1,:),p(2,:),p(3,:),'Color',style.reference,'LineWidth',2.2,'DisplayName','Reference trajectory','Tag','pf_reference');
    scenePoints=[scenePoints,p];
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
   title(ax,'Input guide / reference / actual payload');legend(ax,'show','Location','best');
   ax.XColor='k';ax.YColor='k';ax.ZColor='k';drawnow;
  end
  function toggleView(obj)
   [~,el]=view(obj.Axes);if abs(el-90)<1,view(obj.Axes,40,30);else,view(obj.Axes,2);end
  end
  function close(obj)
   if obj.Busy,uialert(obj.Window,'Wait for the current calculation or simulation to finish.','Busy');return;end
   delete(obj.Window);
  end
  function value=onOff(~,condition),if condition,value='on';else,value='off';end,end
 end
end
