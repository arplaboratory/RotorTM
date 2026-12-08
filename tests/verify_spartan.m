function verify_spartan
% Check the MATLAB interface against directional depth and pose fixtures.
root = rotortm_add_paths;
artifacts = fullfile(root, 'runtime', 'spartan');
model = spartan_model(fullfile(artifacts, 'model'), ...
    fullfile(artifacts, 'venv', 'Scripts', 'python.exe'));

pose = zeros(19, 1);
pose(1:3) = [2; 3; 0.389];
pose(4:6) = [1; 2; 3];
pose(7:9) = [2; 3; 0.95];
pose(10:12) = [4; 5; 6];
pose([13 16]) = [1; -1] / sqrt(2);
goal = [14; 8; 0.389];
[raw, base] = spartan_state(pose, goal, 0.561);
expected = [0; 0; -0.561; 1; 2; 0; 4; 5; 0; 96/13; 40/13; ...
    -0.561; 0; 0; 1/sqrt(2); 1/sqrt(2)];
assert(max(abs(double(raw) - expected)) < 1e-6, 'Wrong state, frame or quaternion order');

state = (raw - model.stateMean) ./ model.stateScale;
image = 2 * ones(64, 96, 'single');
image(1:32, 49:96) = 5;
[trajectory, depth, probability] = model.infer(state, image);
[~, near] = model.infer(state, 2 * ones(64, 96, 'single'));
[~, far] = model.infer(state, 5 * ones(64, 96, 'single'));
[~, nearInvalid] = model.infer(state, zeros(64, 96, 'single'));
[~, nearLimit] = model.infer(state, .2 * ones(64, 96, 'single'));
[~, farInvalid] = model.infer(state, inf(64, 96, 'single'));
[~, farLimit] = model.infer(state, 6 * ones(64, 96, 'single'));
assert(max(abs(nearInvalid-nearLimit),[],'all')<1e-6 && ...
    max(abs(farInvalid-farLimit),[],'all')<1e-6, 'Wrong depth clipping or sentinel handling');
assert(abs(depth(8, 56) - far(8, 56)) < 1e-6 && ...
       abs(depth(56, 8) - near(56, 8)) < 1e-6 && ...
       abs(depth(8, 56) - depth(56, 8)) > 0.1, 'Depth image was transposed');

[transposedTrajectory, ~] = model.infer(state, image.');
assert(max(abs(trajectory - transposedTrajectory), [], 'all') > 1e-4, ...
    'Policy should distinguish the directional depth fixture');
plan = spartan_decode(trajectory, model, base, goal, 0.561);
assert(abs(probability - 1) < 1e-6 && isequal(size(plan.payload), [3 11]));
assert(max(abs(vecnorm(plan.payload - plan.quad) - 0.561)) < 1e-9, ...
    'Cable projection must hold at every horizon step');
assert(max(abs(vecnorm(plan.quaternion) - 1)) < 1e-9, 'Quaternions must be unit length');
q = plan.quaternion(:, 6);
rotation = QuatToRot([q(4); q(1:3)]);
assert(abs(plan.yaw - atan2(rotation(2, 1), rotation(1, 1))) < 1e-9, ...
    'Yaw must use the handoff quaternion at t = 0.5 s');
assert(dot(plan.quaternion(:, 1), plan.quaternion(:, 2)) >= 0, ...
    'The initial quaternion must share a hemisphere with the first prediction');
raisedGoal = goal + [0; 0; .4];
quickRamp = spartan_decode(trajectory, model, base, raisedGoal, .561);
slowRamp = spartan_decode(trajectory, model, base, raisedGoal, .561, 2);
assert(abs(quickRamp.quad(3, end) - 1.35) < 1e-9 && quickRamp.quadVelocity(3, end) == 0);
assert(abs(slowRamp.quad(3, end) - 1.15) < 1e-9 && abs(slowRamp.quadVelocity(3, end) - .2) < 1e-9);
fast = plan;
fast.payloadVelocity(1:2, :) = repmat([9; 0], 1, 11);
fast.payloadVelocity(1:2, 1) = [2.95; 0];
bounded = spartan_tracking_reference(fast, goal + [20; 0; 0]);
assert(max(vecnorm(bounded.trackingVelocity(1:2, :))) <= 3 + 1e-9);
assert(max(vecnorm(diff(bounded.trackingVelocity(1:2, :), 1, 2))) <= 0.15 + 1e-9);
closing = spartan_tracking_reference(fast, fast.payload(:, 1));
assert(norm(closing.trackingVelocity(1:2, 2)) < norm(fast.payloadVelocity(1:2, 1)));

fprintf('Spartan state, depth, inference and decoding checks passed.\n');
end
