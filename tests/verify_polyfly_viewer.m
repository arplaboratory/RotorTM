function verify_polyfly_viewer
% Exercise streaming, review and standalone replay without CasADi or ROS.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);rotortm_add_paths;
r=pf_online_example("single",Mode="saved",Plot=true);
assert(r.passed && ~isempty(r.output_dir));
windows=findall(groot,'Tag','pf_flight_viewer');
assert(~isempty(windows));
live=getappdata(windows(1),'PolyFlyViewer');
cleanup=onCleanup(@()closeViewer(live));
assert(~live.Live && live.Times(1)==0 && all(diff(live.Times)>0));
assert(live.Index==numel(live.Times) && strcmp(live.Play.Enable,'on'));
file=fullfile(r.output_dir,'history.mat');
d=load(file,'diagnostics','prepared','args');
assert(d.args.NativeViewer && ~d.args.PublishROS && ~d.args.ConnectROS);
assert(norm(live.States(:,end)-d.diagnostics.final_state)<1e-10);
replay=PolyFlyViewer.fromHistory(file,'off');
cleanup2=onCleanup(@()closeViewer(replay));
assert(replay.Index==1 && isequal(size(replay.Depth.CData),[240 320]));
assert(any(replay.Depth.CData>0,'all'));
% The RViz ruler and depth image share the same five color stops. A missing
% return is dark, while a finite return beyond 3 m keeps the far color.
scale=findobj(replay.Window,'Tag','pf_depth_scale');
bar=findobj(scale,'Type','image');
assert(isequal(bar.XData,[.1 3]));
map=colormap(replay.Depth.Parent);
assert(isequal(squeeze(bar.CData(1,:,:)),map(2:end,:)));
limits=clim(replay.Depth.Parent);
meters=[0 .1 .825 1.55 2.275 3 4.2];
idx=1+floor((meters-limits(1))/diff(limits)*size(map,1));
rgb=round(255*map(max(1,min(idx,size(map,1))),:));
assert(isequal(rgb,[15 20 29;250 69 30;255 192 47;59 206 145;45 125 226;67 61 157;67 61 157]));
for label={'0.10','1','2','3+ m'}
 assert(isscalar(findobj(scale,'Type','text','String',label{1})));
end
replay.seek(.19);
s=replay.States(:,replay.Index);
assert(norm(replay.Body.Matrix(1:3,4)-s(7:9))<1e-10);
assert(norm(replay.Body.Matrix(1:3,1:3)-QuatToRot(s(13:16)).')<1e-10);
assert(norm(replay.Payload.Matrix(1:3,4)-s(1:3))<1e-10);
assert(isequal(replay.Cable.ZData,[s(3) s(9)]));
depth=pf_render_depth(replay.Camera,s(7:9),s(13:16));
depth(~isfinite(depth))=0;
assert(isequal(depth,replay.Depth.CData));
replay.follow();replay.seek(.87);
assert(abs(mean(replay.Axes.XLim)-mean(replay.States([1 7],replay.Index)))<1e-8);
replay.resetView(true);replay.resetView(false);
replay.Speed.Value=4;replay.seek(.97);replay.toggle();
assert(replay.Index==numel(replay.Times));
assert(norm(live.States(:,end)-replay.States(:,end))<1e-10);
v=PolyFlyViewer(d.prepared,'off');
v.toggle();assert(v.Paused);v.toggle();assert(~v.Paused);
delete(v.Window);
v.record(0,s);v.finish(false);
disp('PolyFly 3D viewer checks passed.');
end

function closeViewer(v)
if isgraphics(v.Window),delete(v.Window);end
end
