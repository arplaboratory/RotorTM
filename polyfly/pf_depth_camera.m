function camera = pf_depth_camera(scene, spartan)
% Calibrate the body-mounted pinhole camera and cache the scene geometry.
if nargin >= 2 && spartan
    % Match the handoff's D455 depth stream and nominal horizontal field of view.
    camera.width = 480;
    camera.height = 270;
    horizontalFov = 87;
else
    camera.width = 320;
    camera.height = 240;
    horizontalFov = 110;
end
camera.focalLength = camera.width / (2 * tand(horizontalFov / 2));
camera.principalPoint = ([camera.width camera.height] - 1) / 2;
camera.minDepth = 0.10;
camera.maxDepth = 6.0;
camera.frameRate = 10;
camera.frameId = 'polyfly_depth_optical_frame';
camera.mountPosition = [0.10; 0; -0.05];

% Optical right, down and forward expressed in the quadrotor body frame.
bodyFromOptical = [0 0 1; -1 0 0; 0 -1 0];
camera.mountQuaternion = RotToQuat(bodyFromOptical);

[u, v] = meshgrid(0:camera.width-1, 0:camera.height-1);
x = (u(:)' - camera.principalPoint(1)) / camera.focalLength;
y = (v(:)' - camera.principalPoint(2)) / camera.focalLength;
% Unit optical Z makes the intersection parameter equal to optical depth.
camera.rays = [x; y; ones(1, numel(u))];

ground = pf_ground_geometry(scene);
obstacles = scene.obstacles;
centers = [ground.center, obstacles.center];
halfSizes = [ground.size, obstacles.size] / 2;
camera.lower = centers - halfSizes;
camera.upper = centers + halfSizes;
end
