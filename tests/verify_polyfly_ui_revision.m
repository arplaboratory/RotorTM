function verify_polyfly_ui_revision
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);rotortm_add_paths;
out=fullfile(root,'results','polyfly_ui_revision');if ~isfolder(out),mkdir(out);end
style=pf_visual_style;app=PolyFlyWorkbench('off');cleanup=onCleanup(@()delete(app.Window));
app.ObstaclesTable.Data=[4 0 .6 .30 .60 1.2];
app.preview();assert(isempty(app.LastError),app.LastError);
assert(app.PreviewData.workflow.source_check.collides&&contains(app.Axes.Title.String,'intersects'));
guide=findall(app.Axes,'Tag','pf_guide');
assert(~isequal(guide.Color,style.guide)&&isempty(app.Prepared));
app.Environment.Value='none';app.generateEnvironment();app.preview();
assert(isempty(app.LastError)&&~app.PreviewData.workflow.source_check.blocked);
assert(contains(app.Axes.Title.String,'passes the clearance check'));
assert(strcmp(app.RunButton.Enable,'on'));
app.Trajectory.Value='minimum_derivative';app.PathTable.Data=[0 0 0;1 0 .1;1 1 .2;2 1 0];app.kindChanged();
assert(isempty(app.Prepared)&&isempty(findall(app.Axes,'Tag','pf_reference')));
w=findall(app.Axes,'Tag','pf_waypoints');assert(isequal(w.XData,[1 1])&&isequal(w.YData,[0 1]));
assert(strcmp(findall(app.Axes,'Tag','pf_start').Marker,'o'));
assert(strcmp(findall(app.Axes,'Tag','pf_goal').Marker,'pentagram'));
guide=findall(app.Axes,'Tag','pf_guide');assert(strcmp(guide.LineStyle,'--')&&isequal(guide.XData,[0 0 1 1 2]));
assert(guide.ZData(2)>guide.ZData(1)&&abs(guide.ZData(2)+.561-app.TakeoffHeight.Value)<1e-9);
assert(isequal(findall(app.Axes,'Tag','pf_start').CData,style.start));
assert(isequal(w.CData,style.waypoint));assert(isequal(findall(app.Axes,'Tag','pf_goal').CData,style.goal));
app.PathTable.Data(2,2)=.3;app.PathTable.CellEditCallback(app.PathTable,[]);assert(findall(app.Axes,'Tag','pf_waypoints').YData(1)==.3);
app.addWaypoint();assert(findall(app.Axes,'Tag','pf_goal').XData==2.5);app.removeWaypoint();
exportapp(app.Window,fullfile(out,'live_waypoints.png'));
app.Trajectory.Value='circle';app.Radius.Value=.7;app.kindChanged();
assert(isequal(app.WorkspaceTable.Data(1:2,:),[-5 5;-5 5]));
assert(app.Height.Value==0&&strcmp(app.Height.Enable,'on'));
guide=findall(app.Axes,'Tag','pf_guide');
assert(max(abs(hypot(guide.XData+.7,guide.YData)-.7))<1e-12);
assert(isempty(findall(app.Axes,'Tag','pf_reference')));
sketch=app.inputSketch();[settings,~]=app.inputs();nominal=pf_nominal('circle',settings);assert(norm(sketch.goal-nominal.stop)<1e-10);
app.Height.Value=.5;app.Height.ValueChangedFcn(app.Height,[]);
guide=findall(app.Axes,'Tag','pf_guide');
assert(abs(guide.ZData(1))<1e-12&&max(abs(guide.ZData(2:end)-.5))<1e-12);
sketch=app.inputSketch();[settings,~]=app.inputs();nominal=pf_nominal('circle',settings);assert(norm(sketch.goal-nominal.stop)<1e-10&&abs(nominal.stop(3)-.5)<1e-10);
app.Height.Value=1.0;app.Height.ValueChangedFcn(app.Height,[]);
app.preview();
assert(contains(app.LastError,'Environment')&&contains(app.LastError,'z max'));
app.Height.Value=0;app.Height.ValueChangedFcn(app.Height,[]);
exportapp(app.Window,fullfile(out,'live_circle.png'));
app.Trajectory.Value='minimum_derivative';app.kindChanged();app.Environment.Value='none';app.generateEnvironment();
app.preview();assert(isempty(app.LastError),app.LastError);
assert(contains(app.Log.Value{end},'passes the clearance check'));
assert(strcmp(app.Policy.Value,'always')&&strcmp(app.Policy.Enable,'off'));
reference=findall(app.Axes,'Tag','pf_reference');assert(numel(reference)==1&&isequal(reference.Color,style.reference));
exportapp(app.Window,fullfile(out,'preview_overlay.png'));
% Every user-visible label, item, status and tooltip is English.
objects=findall(app.Window);
for i=1:numel(objects)
 for property={'Text','Title','Items','Value','Tooltip'}
  if ~isprop(objects(i),property{1}),continue;end
  value=objects(i).(property{1});if ischar(value)||isstring(value)||iscellstr(value)
   assert(isempty(regexp(strjoin(string(value(:)),' '),'[\x{4e00}-\x{9fff}]','once')),'Non-English UI text');
  end
 end
end
% Verify the current source occupancy and the GUI's plan invalidation.
c=polyfly_single_obstacle;c.grid=.025;c.global_planner_robot_radius=.07;
info=pf_passage_diagnostics(c);
assert(info.grid==.025&&info.occupancy_radius==.14&&info.boundary_sample_step==.1);
app.planTrajectory();
assert(isempty(app.LastError)&&~isempty(app.Prepared)&&strcmp(app.RunButton.Enable,'on'));
app.PathTable.Data(1,1)=.1;
app.PathTable.CellEditCallback(app.PathTable,[]);
assert(isempty(app.Prepared)&&strcmp(app.RunButton.Enable,'on'));
app.planTrajectory();
assert(contains(app.LastError,'The first waypoint must be 0 0 0'));
assert(isempty(app.Prepared)&&strcmp(app.RunButton.Enable,'on'));
% A long, shallow scene must keep its data limits while being rotated.
app.PathTable.Data=[0 0 0;2.5 0 0.2;5.5 0 0.8;8.5 0 1];
app.Environment.Value='forest';app.generateEnvironment();
assert(isempty(app.LastError),app.LastError);assert(size(app.ObstaclesTable.Data,1)==app.Count.Value);
app.Environment.Value='single';
app.ObstaclesTable.Data=[1.5 0 .6 .25 .35 1.2;4 0 1 .3 .3 2;7 0 .6 .22 .35 1.2];
view(app.Axes,2);app.kindChanged();
windowSize=app.Window.Position(3:4);
assert(strcmp(app.Window.Resize,'on'));
limits=[app.Axes.XLim;app.Axes.YLim;app.Axes.ZLim];
assert(limits(1,1)<0&&limits(1,2)>8.5);
assert(limits(3,1)<0&&limits(3,2)>2&&diff(limits(3,:))<3);
app.toggleView();view(app.Axes,135,18);drawnow;
wideAngle=app.Axes.CameraViewAngle;
view(app.Axes,90,0);drawnow;
assert(app.Axes.CameraViewAngle<wideAngle);
assert(isequal(limits,[app.Axes.XLim;app.Axes.YLim;app.Axes.ZLim]));
assert(isequal(app.Axes.DataAspectRatio,[1 1 1]));
assert(strcmp(app.Axes.CameraViewAngleMode,'auto'));
assert(isequal(app.Window.Position(3:4),windowSize));
view(app.Axes,135,18);drawnow;
exportapp(app.Window,fullfile(out,'fitted_3d_preview.png'));
app.ObstaclesTable.Data(2,6)=6;
app.ObstaclesTable.CellEditCallback(app.ObstaclesTable,[]);
assert(app.Axes.ZLim(1)<-2&&app.Axes.ZLim(2)>4);
[az,el]=view(app.Axes);
assert(norm([az,el]-[135,18])<1e-8);
app.plotScene([],[0,8.8;0,1;0,5]);
assert(app.Axes.XLim(2)>8.8&&app.Axes.ZLim(2)>5);
assert(~isempty(findall(app.Axes,'Tag','pf_actual')));
app.PathTable.Data=[0 0 0];
app.Environment.Value='none';app.generateEnvironment();
assert(all(isfinite(app.Axes.ZLim))&&diff(app.Axes.ZLim)>0&&diff(app.Axes.ZLim)<1);
rotortm_write_json(fullfile(out,'validation.json'),struct('passed',true,'live_waypoints',true, ...
 'live_ideal_circle',true,'preview_overlay',true,'english_ui',true,'shared_palette',style, ...
 'source_occupancy_settings',true,'invalid_baseline_input_invalidates_plan',true,'fitted_scene_view',true));
end
