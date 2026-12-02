function verify_polyfly_ui_revision
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);rotortm_add_paths;
out=fullfile(root,'results','polyfly_ui_revision');if ~isfolder(out),mkdir(out);end
style=pf_visual_style;app=PolyFlyWorkbench('off');cleanup=onCleanup(@()delete(app.Window));
app.Trajectory.Value='minimum_derivative';app.PathTable.Data=[0 0 0;1 0 .1;1 1 .2;2 1 0];app.kindChanged();
assert(isempty(app.Prepared)&&isempty(findall(app.Axes,'Tag','pf_reference')));
w=findall(app.Axes,'Tag','pf_waypoints');assert(isequal(w.XData,[1 1])&&isequal(w.YData,[0 1]));
assert(strcmp(findall(app.Axes,'Tag','pf_start').Marker,'o'));
assert(strcmp(findall(app.Axes,'Tag','pf_goal').Marker,'pentagram'));
guide=findall(app.Axes,'Tag','pf_guide');assert(strcmp(guide.LineStyle,'--')&&isequal(guide.XData,[0 1 1 2]));
assert(isequal(findall(app.Axes,'Tag','pf_start').CData,style.start));
assert(isequal(w.CData,style.waypoint));assert(isequal(findall(app.Axes,'Tag','pf_goal').CData,style.goal));
app.PathTable.Data(2,2)=.3;app.PathTable.CellEditCallback(app.PathTable,[]);assert(findall(app.Axes,'Tag','pf_waypoints').YData(1)==.3);
app.addWaypoint();assert(findall(app.Axes,'Tag','pf_goal').XData==2.5);app.removeWaypoint();
exportapp(app.Window,fullfile(out,'live_waypoints.png'));
app.Trajectory.Value='circle';app.Radius.Value=.7;app.kindChanged();
guide=findall(app.Axes,'Tag','pf_guide');
assert(max(abs(hypot(guide.XData+.7,guide.YData)-.7))<1e-12);
assert(isempty(findall(app.Axes,'Tag','pf_reference')));
sketch=app.inputSketch();[settings,~]=app.inputs();nominal=pf_nominal('circle',settings);assert(norm(sketch.goal-nominal.stop)<1e-10);
exportapp(app.Window,fullfile(out,'live_circle.png'));
app.Trajectory.Value='minimum_derivative';app.kindChanged();app.Environment.Value='none';app.generateEnvironment();
app.preview();assert(isempty(app.LastError),app.LastError);
assert(contains(app.Log.Value{end},'PolyFly if blocked will keep it.'));
app.Policy.Value='always';app.preview();
assert(isempty(app.LastError)&&contains(app.Log.Value{end},'Always PolyFly will still plan a route.'));
app.Policy.Value='if_blocked';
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
assert(isempty(app.Prepared)&&strcmp(app.RunButton.Enable,'off'));
app.planTrajectory();
assert(contains(app.LastError,'The first waypoint must be 0 0 0'));
assert(isempty(app.Prepared)&&strcmp(app.RunButton.Enable,'off'));
rotortm_write_json(fullfile(out,'validation.json'),struct('passed',true,'live_waypoints',true, ...
 'live_ideal_circle',true,'preview_overlay',true,'english_ui',true,'shared_palette',style, ...
 'source_occupancy_settings',true,'invalid_input_blocks_run',true));
end
