function marker_msg = init_marker_msg(pubhandle,type, action, frame_id, scale, color, mesh_resource)
% init_marker_msg initialize the visualization_msgs marker with frame_id,
% type, action, scale, color, mesh_resource
%
% INPUTS:
% pubhandle - The handle of ROS publisher
% worldframe  - The name string of worldframe
% scale(optional)   - The scale of model. By default they are (1,1,1)
% color(optional)  - The color of model. By default they are (1,0,0,0)
% mesh_resource(optional) - user can customize the mesh of marker
%
% OUTPUTS:
% marker_msg  - The marker message

marker_msg = rosmessage(pubhandle);
% ROS markers require a valid identity orientation even for line/path types.
marker_msg.Pose.Orientation.W=1;
time = rostime("now");
marker_msg.Header.Stamp.Sec = uint32(time.Sec);
marker_msg.Header.Stamp.Nsec = uint32(time.Nsec);

switch nargin
    
    case 4 
        
        scale = [1,1,1];
        color = [1,0,0,0];    
        
    case 5

        color = [1,0,0,0];
    
    case 6 
        
    case 7
        
        marker_msg.MeshResource = mesh_resource;
        
    otherwise
        error("There is not enough inputs. At least 4 arguments are required.")
        
end

marker_msg.Header.FrameId = frame_id;
marker_msg.Type = int32(type);
marker_msg.Action = int32(action);
marker_msg.Scale.X = scale(1);
marker_msg.Scale.Y = scale(2);
marker_msg.Scale.Z = scale(3);
marker_msg.Color.A = single(color(1)); % Don't forget to set the alpha!
marker_msg.Color.R = single(color(2));
marker_msg.Color.G = single(color(3));
marker_msg.Color.B = single(color(4));

% Render original STL triangles directly; avoids WSLg mesh-resource invisibility.
% Set ROTORTM_STL_TRIANGLES=0 to restore the upstream resource renderer.
if type==10 && nargin==7 && endsWith(lower(char(mesh_resource)),'.stl') && ~strcmp(getenv('ROTORTM_STL_TRIANGLES'),'0')
    root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
    relative=erase(char(mesh_resource),'package://RotorTM/');
    geometry=stlread(fullfile(root,relative));
    vertices=geometry.Points(reshape(geometry.ConnectivityList',[],1),:);
    point=rosmessage('geometry_msgs/Point','DataFormat','struct');
    marker_msg.Points=repmat(point,size(vertices,1),1);
    for k=1:size(vertices,1)
        marker_msg.Points(k).X=vertices(k,1);
        marker_msg.Points(k).Y=vertices(k,2);
        marker_msg.Points(k).Z=vertices(k,3);
    end
    marker_msg.Type=int32(11);
    marker_msg.MeshResource='';
end

end