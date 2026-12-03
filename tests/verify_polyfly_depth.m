function verify_polyfly_depth
% Check the pinhole geometry, metric depth, occlusion, and body-fixed mount.
rotortm_add_paths;
identity = [1; 0; 0; 0];
body = [0; 0; 0.5];
scene.obstacles = struct('center', {}, 'size', {});
camera = pf_depth_camera(scene);
[depth, position, orientation] = pf_render_depth(camera, body, identity);
assert(isa(depth, 'single') && isequal(size(depth), [240 320]));
assert(norm(position - [0.10; 0; 0.45]) < 1e-12);
assert(norm(QuatToRot(orientation) * [0; 0; 1] - [1; 0; 0]) < 1e-12);
assert(isinf(depth(1, 160)) && depth(1, 160) > 0);
row = 210;
slope = (row - 1 - camera.principalPoint(2)) / camera.focalLength;
assert(abs(double(depth(row, 160)) - position(3) / slope) < 1e-6);

% The stock wall has visible side edges in the first stationary frame.
defaultCamera = pf_depth_camera(polyfly_single_obstacle);
firstDepth = pf_render_depth(defaultCamera, body, identity);
assert(abs(double(firstDepth(120, 160)) - 0.80) < 1e-6);
assert(all(firstDepth(30, [1 320]) == Inf));
assert(firstDepth(240, 160) < firstDepth(120, 160));

scene.obstacles(1) = struct('center', [3.6; 0; 1], 'size', [1; 8; 4]);
camera = pf_depth_camera(scene);
depth = pf_render_depth(camera, body, identity);
assert(abs(double(depth(30, 30)) - 3) < 1e-6);
scene.obstacles(2) = struct('center', [2.6; 0; 1], 'size', [1; 8; 4]);
camera = pf_depth_camera(scene);
depth = pf_render_depth(camera, body, identity);
assert(abs(double(depth(30, 30)) - 2) < 1e-6);
assert(abs(double(depth(row, 160)) - position(3) / slope) < 1e-6);

scene.obstacles = struct('center', [0.20; 0; 1], 'size', [0.10; 8; 4]);
depth = pf_render_depth(pf_depth_camera(scene), body, identity);
assert(isinf(depth(30, 30)) && depth(30, 30) < 0);
scene.obstacles = struct('center', [7; 0; 1], 'size', [1; 8; 4]);
depth = pf_render_depth(pf_depth_camera(scene), body, identity);
assert(isinf(depth(30, 30)) && depth(30, 30) > 0);

scene.obstacles = struct('center', [0; 2.6; 1], 'size', [8; 1; 4]);
camera = pf_depth_camera(scene);
yaw = [1; 0; 0; -1] / sqrt(2);
[depth, position, orientation] = pf_render_depth(camera, body, yaw);
assert(norm(position - [0; 0.10; 0.45]) < 1e-12);
assert(norm(QuatToRot(orientation) * [0; 0; 1] - [0; 1; 0]) < 1e-12);
assert(abs(double(depth(30, 30)) - 2) < 1e-6);

pitch = [1; 0; 1; 0] / sqrt(2);
[~, position, orientation] = pf_render_depth(camera, body, pitch);
assert(norm(position - [0.05; 0; 0.60]) < 1e-12);
assert(norm(QuatToRot(orientation) * [0; 0; 1] - [0; 0; 1]) < 1e-12);
fprintf('PolyFly depth geometry checks passed.\n');
end
