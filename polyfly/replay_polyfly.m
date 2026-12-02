function replay_polyfly(historyFile)
% Play a RotorTM point-mass flight from the saved state and reference samples.
arguments
 historyFile (1,1) string
end
assert(isfile(historyFile),'PolyFly:ReplayFile','The simulation history file does not exist.');
fields={'setup','times','data','desired','plan','prepared'};
fileFields=who('-file',historyFile);
assert(all(ismember(fields(1:4),fileFields)),'PolyFly:ReplayFormat', ...
 'Use a history.mat file produced by a RotorTM run.');
flight=load(historyFile,fields{ismember(fields,fileFields)});
assert(strcmp(flight.setup.name,'pointmass'),'PolyFly:ReplayScenario', ...
 'RViz replay supports the single-quadrotor point-mass scenario.');
time=flight.times{1}(:)';
state=flight.data{1};
reference=flight.desired{1};
assert(numel(time)>=2&&numel(time)==size(state,2)&&numel(time)==size(reference,2)&& ...
 size(state,1)>=16&&size(reference,1)>=3&&all(isfinite(time))&&all(diff(time)>=0)&& ...
 all(isfinite(state),'all')&&all(isfinite(reference),'all'), ...
 'PolyFly:ReplayFormat','History has missing or invalid flight samples.');
[time,uniqueSamples]=unique(time,'stable');
assert(numel(time)>=2,'PolyFly:ReplayFormat','History needs at least two distinct simulation times.');
time=time-time(1);
state=state(:,uniqueSamples);
reference=reference(1:3,uniqueSamples);
scene=struct('start',state(1:3,1),'goal',reference(:,end),'obstacles',struct('center',{},'size',{}));
sketch=struct('start',scene.start,'goal',scene.goal,'waypoints',zeros(3,0),'guide',[scene.start,scene.goal]);
if isfield(flight,'prepared')&&~isempty(flight.prepared)
 scene=flight.prepared.config;
 sketch.start=scene.start;
 sketch.goal=scene.goal;
 sketch.guide=[scene.start,scene.goal];
 if ~isempty(flight.prepared.nominal)
  nominal=flight.prepared.nominal;
  sketch=pf_input_sketch(nominal.kind,nominal.settings,scene.goal);
 end
elseif isfield(flight,'plan')&&~isempty(flight.plan)
 scene=flight.plan.config;
 sketch.start=scene.start;
 sketch.goal=scene.goal;
 sketch.guide=[scene.start,scene.goal];
end

rotortm_connect_ros;
pf_clear_visualization;
[scenePubs,sceneMessages]=pf_publish_scene(struct('config',scene,'time',time),@sampleReference,sketch);
systemPub=rospublisher('/system/marker','visualization_msgs/MarkerArray','DataFormat','struct','IsLatching',true);
actualPub=rospublisher('/payload/path','visualization_msgs/Marker','DataFormat','struct','IsLatching',true);
desiredPub=rospublisher('/payload/des_path','visualization_msgs/Marker','DataFormat','struct','IsLatching',true);
quad=init_marker_msg(actualPub,10,0,'simulator',.5*ones(3),[1 .9 .2 .2],flight.setup.quad.mesh_path);
payload=init_marker_msg(actualPub,2,0,'simulator',.1*ones(3),[1 .9 .7 .2]);
cable=init_marker_msg(actualPub,5,0,'simulator',.01*ones(3),[1 .9 .5 .4]);
style=pf_visual_style;
actualPath=init_marker_msg(actualPub,4,0,'simulator',.015*ones(3),[1 style.actual]);
desiredPath=init_marker_msg(desiredPub,4,0,'simulator',.015*ones(3),[1 style.reference]);
indices=unique([find(diff([-1 floor(time*20)])>0) numel(time)],'stable');
actualPoints=makePoints(state(1:3,indices));
desiredPoints=makePoints(reference(:,indices));
actualPath.Header.Stamp.Sec=uint32(actualPath.Header.Stamp.Sec);
actualPath.Header.Stamp.Nsec=uint32(actualPath.Header.Stamp.Nsec);
desiredPath.Header.Stamp.Sec=uint32(desiredPath.Header.Stamp.Sec);
desiredPath.Header.Stamp.Nsec=uint32(desiredPath.Header.Stamp.Nsec);

fprintf('Playing %.2f seconds of saved flight.\n',time(end));
pause(1);
playback=tic;
for n=1:numel(indices)
 k=indices(n);
 pause(max(0,time(k)-toc(playback)));
 sample=state(:,k);
 actualPath.Points=actualPoints(1:n);
 desiredPath.Points=desiredPoints(1:n);
 send(actualPub,actualPath);
 send(desiredPub,desiredPath);
 markers=rosmessage(systemPub);
 markers.Markers(1)=update_marker_msg(quad,sample(7:9),sample(13:16),1);
 markers.Markers(2)=update_line_list_msg(cable,[sample(1:3),sample(7:9)],2);
 markers.Markers(3)=update_marker_msg(payload,sample(1:3),[1;0;0;0],3);
 send(systemPub,markers);
 if mod(n,20)==1
  send(scenePubs{1},sceneMessages{1});
  send(scenePubs{2},sceneMessages{2});
 end
end
pause(2);
fprintf('Replay complete.\n');

 function sample=sampleReference(t,~)
  sample=struct('pos_des',interp1(time,reference',t,'linear')');
 end
end

function points=makePoints(position)
point=rosmessage('geometry_msgs/Point','DataFormat','struct');
points=repmat(point,size(position,2),1);
for k=1:size(position,2)
 points(k).X=position(1,k);
 points(k).Y=position(2,k);
 points(k).Z=position(3,k);
end
end
