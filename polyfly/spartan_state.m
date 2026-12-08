function [raw, base] = spartan_state(state, goal, cableLength)
% Translate the RotorTM point-mass state into the handoff's world-frame state.
base.quad = state(7:9);
base.quadVelocity = state(10:12);
base.payloadVelocity = state(4:6);
offset = state(1:3) - base.quad;
assert(norm(offset) > 1e-6, 'Spartan:CableDirection', 'Quad and payload are coincident');
offset = cableLength * offset / norm(offset);
base.payload = base.quad + offset;

% RotorTM stores body-from-world with scalar first. Spartan uses world-from-body XYZW.
q = state(13:16) / norm(state(13:16));
base.quaternion = [-q(2:4); q(1)];
relativeGoal = goal - base.quad;
horizontalDistance = norm(relativeGoal(1:2));
relativeGoal(1:2) = relativeGoal(1:2) * (8 / max(8, horizontalDistance));
relativeGoal(3) = -cableLength;
raw = single([offset; base.payloadVelocity(1:2); 0; base.quadVelocity(1:2); 0; ...
    relativeGoal; base.quaternion]);
end
