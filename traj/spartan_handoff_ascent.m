function ascent = spartan_handoff_ascent(hoverPayload, cableLength, floorHeight, payloadHalfHeight)
% Prescribe vertical motion before the taut-cable dynamics start at hover.
% Keep the payload on the floor until the rising aircraft takes up the cable.
stageHeights = [.50, .95];
stageDurations = [2.5, 2];
hoverSeconds = .5;
dt = .05;
time = 0:dt:sum(stageDurations) + hoverSeconds;
u1 = min(time / stageDurations(1), 1);
u2 = max(0, min((time - stageDurations(1)) / stageDurations(2), 1));
ease = @(u) u.^3 .* (10 + u .* (-15 + 6 * u));
slope = @(u) 30 * u.^2 .* (1-u).^2;
z = floorHeight + stageHeights(1) * ease(u1) + diff(stageHeights) * ease(u2);
vz = stageHeights(1)/stageDurations(1) * slope(u1) + ...
    diff(stageHeights)/stageDurations(2) * slope(u2);

states = zeros(19, numel(time));
states([1:2,7:8], :) = repmat(hoverPayload([1:2,1:2]), 1, numel(time));
states(3, :) = max(floorHeight + payloadHalfHeight, z - cableLength);
states(6, :) = vz .* (z - cableLength > floorHeight + payloadHalfHeight);
states(9, :) = z;
states(12, :) = vz;
states(13, :) = 1; % The camera faces world +X.
ascent = struct('time', time, 'states', states, 'stage_heights_m', stageHeights, ...
    'stage_durations_s', stageDurations, 'hover_seconds', hoverSeconds);
end
