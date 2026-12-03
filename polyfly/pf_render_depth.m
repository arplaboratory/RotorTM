function [depth, position, orientation] = pf_render_depth(camera, bodyPosition, attitude)
% Render the nearest external surface along each optical ray, in metres.
% RotorTM stores the simulator-to-body quaternion in scalar-first order.
worldFromBody = attitude(:) / norm(attitude);
worldFromBody(2:4) = -worldFromBody(2:4);
position = bodyPosition(:) + QuatToRot(worldFromBody) * camera.mountPosition;

% Compose simulator-from-body and body-from-optical quaternions for ROS TF.
left = worldFromBody;
right = camera.mountQuaternion;
orientation = [left(1)*right(1) - dot(left(2:4), right(2:4)); ...
    left(1)*right(2:4) + right(1)*left(2:4) + cross(left(2:4), right(2:4))];
directions = QuatToRot(orientation) * camera.rays;
nearest = inf(1, size(directions, 2));
parallel = abs(directions) < 1e-12;
divisor = directions;
divisor(parallel) = 1;

for box = 1:size(camera.lower, 2)
    lower = camera.lower(:, box);
    upper = camera.upper(:, box);
    first = (lower - position) ./ divisor;
    last = (upper - position) ./ divisor;
    entry = min(first, last);
    exit = max(first, last);

    % Parallel rays can hit only if their origin is inside that axis slab.
    entry(parallel) = -Inf;
    exit(parallel) = Inf;
    outside = parallel & (position < lower | position > upper);
    entry(outside) = Inf;
    exit(outside) = -Inf;

    start = max(0, max(entry, [], 1));
    hit = min(exit, [], 1) >= start;
    nearest(hit) = min(nearest(hit), start(hit));
end

nearest(nearest > camera.maxDepth) = Inf;
nearest(nearest < camera.minDepth) = -Inf;
depth = reshape(single(nearest), camera.height, camera.width);
end
