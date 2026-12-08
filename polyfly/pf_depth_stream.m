function [publish, prime] = pf_depth_stream(camera)
% One ROS stream per flight. Raw depth, CameraInfo and TF share a stamp.
depthPub = rospublisher('/polyfly/depth/image', 'sensor_msgs/Image', 'DataFormat', 'struct');
infoPub = rospublisher('/polyfly/depth/camera_info', 'sensor_msgs/CameraInfo', 'DataFormat', 'struct');
tfPub = rospublisher('/tf', 'tf2_msgs/TFMessage', 'DataFormat', 'struct');
raw = rosmessage(depthPub);
info = rosmessage(infoPub);
tf = rosmessage(tfPub);
transform = rosmessage('geometry_msgs/TransformStamped', 'DataFormat', 'struct');
transform.Header.FrameId = 'simulator';
transform.ChildFrameId = camera.frameId;
raw.Header.FrameId = camera.frameId;
info.Width = uint32(camera.width);
info.Height = uint32(camera.height);
info.DistortionModel = 'plumb_bob';
info.D = zeros(5, 1);
f = camera.focalLength;
cx = camera.principalPoint(1);
cy = camera.principalPoint(2);
info.K = [f; 0; cx; 0; f; cy; 0; 0; 1];
info.R = [1; 0; 0; 0; 1; 0; 0; 0; 1];
info.P = [f; 0; cx; 0; 0; f; cy; 0; 0; 0; 1; 0];
nextFrame = 0;
publish = @publishFrame;
prime = @publishInitialFrame;

    function publishInitialFrame(bodyPosition, attitude, waitForViewer, varargin)
        prepareFrame(bodyPosition, attitude, varargin{:});
        nextFrame = 1 / camera.frameRate;
        if ~waitForViewer
            sendFrame();
            return
        end

        % Republish the stationary view while ROS connections negotiate.
        % The viewer echoes a timestamp only after drawing that image.
        display = rossubscriber('/polyfly/depth/rendered', 'std_msgs/Header', 'DataFormat', 'struct');
        sent = zeros(24, 2, 'uint32');
        for attempt = 1:size(sent, 1)
            sent(attempt, :) = sendFrame();
            pause(0.5);
            drawn = display.LatestMessage;
            if ~isempty(drawn) && strcmp(drawn.FrameId, camera.frameId) && ...
                    ismember([drawn.Stamp.Sec drawn.Stamp.Nsec], sent(1:attempt, :), 'rows')
                fprintf('Initial depth image displayed in RViz. Holding for 2.5 seconds before flight.\n');
                pause(2.5);
                return
            end
        end
        error('PolyFly:DepthViewTimeout', ...
            'RViz did not display the initial depth image. Open the PolyFly RViz window and try Run again.');
    end

    function publishFrame(simTime, bodyPosition, attitude, varargin)
        if simTime + 1e-9 < nextFrame
            return
        end
        nextFrame = simTime + 1 / camera.frameRate;
        prepareFrame(bodyPosition, attitude, varargin{:});
        sendFrame();
    end

    function prepareFrame(bodyPosition, attitude, captured)
        if nargin<3
            [depth,position,orientation]=pf_render_depth(camera,bodyPosition,attitude);
        else
            depth=captured.image;position=captured.position;orientation=captured.orientation;
        end
        raw = rosWriteImage(raw, depth, 'Encoding', '32FC1');
        transform.Transform.Translation.X = position(1);
        transform.Transform.Translation.Y = position(2);
        transform.Transform.Translation.Z = position(3);
        transform.Transform.Rotation.W = orientation(1);
        transform.Transform.Rotation.X = orientation(2);
        transform.Transform.Rotation.Y = orientation(3);
        transform.Transform.Rotation.Z = orientation(4);
    end

    function timestamp = sendFrame()
        stamp = rostime('now');
        raw.Header.Stamp.Sec = uint32(stamp.Sec);
        raw.Header.Stamp.Nsec = uint32(stamp.Nsec);
        info.Header = raw.Header;
        transform.Header.Stamp = raw.Header.Stamp;
        tf.Transforms = transform;

        send(tfPub, tf);
        send(infoPub, info);
        send(depthPub, raw);
        timestamp = [raw.Header.Stamp.Sec raw.Header.Stamp.Nsec];
    end
end
