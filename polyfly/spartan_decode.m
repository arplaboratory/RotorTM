function plan = spartan_decode(prediction, model, base, goal, cableLength, rampTime)
% Decode deltas in the handoff's time-major 10-step horizon.
if nargin < 6, rampTime = 1; end
values = double(prediction .* model.futureScale + model.futureMean);
steps = (1:10) * 0.1;
plan.quad = base.quad + values(1:3, :);
plan.payload = base.payload + values(4:6, :);
plan.quaternion = base.quaternion + values(7:10, :);
quaternionNorm = vecnorm(plan.quaternion);
assert(all(quaternionNorm > 1e-8), 'Spartan:Quaternion', 'Policy predicted a zero quaternion');
plan.quaternion = plan.quaternion ./ quaternionNorm;
plan.quadVelocity = base.quadVelocity + values(11:13, :);
plan.payloadVelocity = base.payloadVelocity + values(14:16, :);

% Apply the handoff altitude ramp before projecting the cable.
quadSlope = (goal(3) + cableLength - base.quad(3)) / rampTime;
payloadSlope = (goal(3) - base.payload(3)) / rampTime;
rampSteps = min(steps, rampTime);
plan.quad(3, :) = base.quad(3) + quadSlope * rampSteps;
plan.payload(3, :) = base.payload(3) + payloadSlope * rampSteps;
plan.quadVelocity(3, :) = quadSlope * (steps < rampTime);
plan.payloadVelocity(3, :) = payloadSlope * (steps < rampTime);

cable = plan.payload - plan.quad;
lengths = vecnorm(cable);
assert(all(lengths > 1e-6), 'Spartan:CableProjection', 'Policy predicted a zero-length cable');
plan.payload = plan.quad + cableLength * cable ./ lengths;

% The handoff takes yaw from future index 4 (zero-based), at t = 0.5 s.
q = plan.quaternion(:, 5);
if q(4) < 0, q = -q; end
plan.yaw = atan2(2 * (q(4)*q(3) + q(1)*q(2)), 1 - 2 * (q(2)^2 + q(3)^2));
plan.payload = [base.payload, plan.payload];
plan.payloadVelocity = [base.payloadVelocity, plan.payloadVelocity];
plan.quad = [base.quad, plan.quad];
plan.quadVelocity = [base.quadVelocity, plan.quadVelocity];
if dot(base.quaternion, plan.quaternion(:, 1)) < 0
    base.quaternion = -base.quaternion;
end
plan.quaternion = [base.quaternion, plan.quaternion];
end
