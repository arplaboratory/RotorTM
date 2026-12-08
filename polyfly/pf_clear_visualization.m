function pf_clear_visualization
% Clear only visualization topics before publishing a new prepared scene.
topics={'/system/marker','/polyfly/reference','/payload/path','/payload/des_path','/spartan/reference','/spartan/quad_reference'};
count=numel(topics);pubs=cell(1,count);messages=pubs;
for k=1:count
 if k==1
  pubs{k}=rospublisher(topics{k},'visualization_msgs/MarkerArray','DataFormat','struct','IsLatching',true);
  messages{k}=rosmessage(pubs{k});m=rosmessage('visualization_msgs/Marker','DataFormat','struct');
  m.Header.FrameId='simulator';m.Action=int32(3);messages{k}.Markers=m;
 else
  pubs{k}=rospublisher(topics{k},'visualization_msgs/Marker','DataFormat','struct','IsLatching',true);
  messages{k}=rosmessage(pubs{k});messages{k}.Header.FrameId='simulator';messages{k}.Action=int32(3);
 end
end
pause(0.3);for k=1:count,send(pubs{k},messages{k});end;pause(0.1);
end
