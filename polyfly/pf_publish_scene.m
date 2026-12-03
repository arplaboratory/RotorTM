function [pubs,messages]=pf_publish_scene(plan,reference,sketch)
if nargin<2,reference=@(t,s)pf_reference(t,s,plan);end
if nargin<3,sketch=struct('start',plan.config.start,'goal',plan.config.goal,'waypoints',zeros(3,0),'guide',[plan.config.start,plan.config.goal]);end
style=pf_visual_style;
% A latched MarkerArray shares the existing RViz system display.
pub=rospublisher('/system/marker','visualization_msgs/MarkerArray','DataFormat','struct','IsLatching',true);
array=rosmessage(pub);
for k=1:numel(plan.config.obstacles)
 array.Markers(k)=boxMarker(plan.config.obstacles(k),'polyfly_obstacle',k,[0.3,0.65,0.8,0.5]);
end
array.Markers(end+1)=groundMarker(pf_ground_geometry);
primitives=pf_sketch_primitives(sketch);
for k=1:numel(primitives)
 item=primitives(k);marker=rosmessage('visualization_msgs/Marker','DataFormat','struct');
 marker.Header.FrameId='simulator';marker.Ns=item.name;marker.Id=int32(0);marker.Type=int32(item.type);marker.Action=int32(0);marker.Pose.Orientation.W=1;
 marker.Scale.X=.012;marker.Scale.Y=.012;marker.Scale.Z=.012;
 if item.type==11,marker.Scale.X=1;marker.Scale.Y=1;marker.Scale.Z=1;end
 marker.Color.R=single(item.color(1));marker.Color.G=single(item.color(2));marker.Color.B=single(item.color(3));marker.Color.A=single(1);
 point=rosmessage('geometry_msgs/Point','DataFormat','struct');marker.Points=repmat(point,size(item.points,2),1);
 for j=1:size(item.points,2),marker.Points(j).X=item.points(1,j);marker.Points(j).Y=item.points(2,j);marker.Points(j).Z=item.points(3,j);end
 array.Markers(end+1)=marker;
end
send(pub,array);
% Publish the complete planned path, so it is visible before flight starts.
pathPub=rospublisher('/polyfly/reference','visualization_msgs/Marker','DataFormat','struct','IsLatching',true);
m=init_marker_msg(pathPub,4,0,'simulator',[0.015,0.015,0.015],[1,style.reference]);m.Ns='polyfly_reference';
t=unique([0:0.02:plan.time(end),plan.time(end)]);point=rosmessage('geometry_msgs/Point','DataFormat','struct');m.Points=repmat(point,numel(t),1);
for k=1:numel(t)
 s=reference(t(k),[]);m.Points(k).X=s.pos_des(1);m.Points(k).Y=s.pos_des(2);m.Points(k).Z=s.pos_des(3);
end
m.Header.Stamp.Sec=uint32(m.Header.Stamp.Sec);m.Header.Stamp.Nsec=uint32(m.Header.Stamp.Nsec);
send(pathPub,m);pubs={pub,pathPub};messages={array,m};
end

function marker=groundMarker(ground)
marker=boxMarker(ground,'polyfly_ground',0,[0.4,0.4,0.4,1]);
marker.Type=int32(11);
% This unit quad is scaled and translated onto the top surface of the ground slab.
corners=[-0.5,-0.5;0.5,-0.5;0.5,0.5;-0.5,-0.5;0.5,0.5;-0.5,0.5];
point=rosmessage('geometry_msgs/Point','DataFormat','struct');
point.Z=0.5;
marker.Points=repmat(point,size(corners,1),1);
for k=1:size(corners,1)
 marker.Points(k).X=corners(k,1);
 marker.Points(k).Y=corners(k,2);
end
% Per-face colors select RViz's unlit triangle material.
marker.Colors=repmat(marker.Color,2,1);
end

function marker=boxMarker(box,namespace,id,color)
marker=rosmessage('visualization_msgs/Marker','DataFormat','struct');
marker.Header.FrameId='simulator';marker.Ns=namespace;marker.Id=int32(id);
marker.Type=int32(1);marker.Action=int32(0);marker.Pose.Orientation.W=1;
marker.Pose.Position.X=box.center(1);marker.Pose.Position.Y=box.center(2);marker.Pose.Position.Z=box.center(3);
marker.Scale.X=box.size(1);marker.Scale.Y=box.size(2);marker.Scale.Z=box.size(3);
marker.Color.R=single(color(1));marker.Color.G=single(color(2));marker.Color.B=single(color(3));marker.Color.A=single(color(4));
end
