function plan = spartan_tracking_reference(plan, goal, profile)
% The geometric controller has no velocity-constrained NMPC stage.
% Build its horizontal reference from forecast velocities with bounded slew.
dt = 0.1;
if nargin < 3, profile = spartan_profiles(3); end
cruiseSpeed=profile.speed;
accelerationLimit=profile.acceleration;
responseTime = 0.25;
brakingAcceleration = 0.75 * accelerationLimit;
brakingDelay = 0.75;
delayedSpeed = brakingAcceleration * brakingDelay;
terminalFeedbackRange = 3 + (cruiseSpeed > 3);
plan.trackingPosition = plan.payload;
plan.trackingVelocity = plan.payloadVelocity;
initialVelocity=plan.trackingVelocity(1:2,1);
initialLimit = brakingSpeed(norm(goal(1:2) - plan.payload(1:2, 1)));
plan.trackingVelocity(1:2, 1) = initialVelocity * min(1, initialLimit / max(norm(initialVelocity), eps));
for step = 1:10
    position = plan.trackingPosition(1:2, step);
    velocity = plan.trackingVelocity(1:2, step);
    target = plan.payloadVelocity(1:2, step + 1);
    target = target * min(1, cruiseSpeed / max(norm(target), eps));

    % Use position feedback to the same fixed goal during terminal braking.
    error = goal(1:2) - position;
    distance = norm(error);
    goalWeight = min(1, max(0, (terminalFeedbackRange - distance) / (terminalFeedbackRange - 0.85)));
    target = (1 - goalWeight) * target + goalWeight * (0.70 * error);
    brakingLimit = brakingSpeed(distance);
    target = target * min(1, brakingLimit / max(norm(target), eps));

    velocityChange = (target - velocity) * (dt / responseTime);
    maxChange = accelerationLimit * dt;
    velocityChange = velocityChange * (maxChange / max(maxChange, norm(velocityChange)));

    nextVelocity = velocity + velocityChange;
    plan.trackingVelocity(1:2, step + 1) = nextVelocity;
    plan.trackingPosition(1:2, step + 1) = position + 0.5 * dt * (velocity + nextVelocity);
end

    function limit = brakingSpeed(distance)
        % Reserve travel during the controller response before braking to zero.
        limit = min(cruiseSpeed, sqrt(delayedSpeed^2 + 2 * brakingAcceleration * distance) - delayedSpeed);
    end
end
