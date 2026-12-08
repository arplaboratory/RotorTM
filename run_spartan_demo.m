function report = run_spartan_demo(varargin)
% RUN_SPARTAN_DEMO Run a Spartan policy in RotorTM's point-mass simulator.
root = rotortm_add_paths;
previous = cd(root);
restore = onCleanup(@() cd(previous));
artifacts = fullfile(root, 'runtime', 'spartan');
parser = inputParser;
addParameter(parser, 'ModelDir', '');
addParameter(parser, 'MaxSpeed', 3);
addParameter(parser, 'TrackingStep', 3, @(step) isnumeric(step) && isscalar(step) && ...
    isfinite(step) && step == fix(step) && step >= 1 && step <= 10);
addParameter(parser, 'PythonExe', fullfile(artifacts, 'venv', 'Scripts', 'python.exe'));
addParameter(parser, 'Scene', 'empty');
addParameter(parser, 'OutputDir', '');
addParameter(parser, 'TimeLimit', []);
addParameter(parser, 'SceneConfig', []);
addParameter(parser, 'PolyFlyPlan', []);
addParameter(parser, 'NominalTask', []); % Accepted for callers of the former routed mode.
addParameter(parser, 'Takeoff', []);
addParameter(parser, 'TaskSketch', []);
addParameter(parser, 'RealTime', false);
addParameter(parser, 'PublishROS', false);
addParameter(parser, 'WaitForDepthView', false);
addParameter(parser, 'FrameUpdate', []);
addParameter(parser, 'RVizBridge', []);
parse(parser, varargin{:});
args = parser.Results;
profile = spartan_profiles(args.MaxSpeed);
policyPeriod = 0.1;
altitudeRampTime = 1 + (profile.speed > 3);
trackingPair = args.TrackingStep + [0, 1]; % Column 1 is the measured state at t = 0.
if isempty(args.ModelDir),args.ModelDir=fullfile(artifacts,profile.model_dir);end
nativeROS=args.PublishROS && exist('rosinit','file')~=0 && exist('rosshutdown','file')~=0;
wslROS=args.PublishROS && ~nativeROS;
assert(~wslROS || ispc,'Spartan:MissingROSToolbox', ...
    'Use MATLAB ROS Toolbox to publish the flight on this operating system.');
scene = validatestring(args.Scene, {'empty', 'obstacle'});
if ~isempty(args.SceneConfig), scene = 'workbench'; end
if isempty(args.OutputDir)
    args.OutputDir = fullfile(artifacts, 'runs', [char(datetime('now', ...
        'Format', 'yyyyMMdd_HHmmss_SSS')) '_' scene]);
end
if ~isfolder(args.OutputDir), mkdir(args.OutputDir); end
args.OutputDir = char(java.io.File(args.OutputDir).getCanonicalPath());

cableLength = 0.561;
sceneInput = args.SceneConfig;
start = [0;0;.95-cableLength];
if ~isempty(sceneInput),start=sceneInput.start;end

polyflyPlan = args.PolyFlyPlan;
mass = [];
if isstruct(sceneInput) && isfield(sceneInput, 'mass_load'), mass = sceneInput.mass_load; end
setup = pf_pointmass_setup(mass, cableLength);
setup.start(1:3) = start;

if isempty(sceneInput)
    goal = setup.start(1:3) + [16; 0; 0];
    config = pf_configuration(struct('start', setup.start(1:3), 'goal', goal), setup);
    config.obstacles = config.obstacles([]);
    if strcmp(scene, 'obstacle')
        config.obstacles = struct('center', [5; 0.28; 0.6], 'size', [0.35; 0.75; 1.2]);
    end
else
    config = pf_configuration(sceneInput, setup);
    goal = config.goal;
end
takeoff=args.Takeoff;
if isempty(takeoff),takeoff=struct('start',start,'height',0,'duration',0);end
assert(norm(takeoff.start+[0;0;takeoff.height]-start)<1e-8, ...
    'Spartan:TakeoffTarget','Vertical takeoff must finish at the Spartan start.');
setup.robots={takeoff.start+[0;0;cableLength]};
handoffAscent = [];
if isfield(takeoff, 'prescribed') && takeoff.prescribed
    handoffAscent = spartan_handoff_ascent(start, cableLength, config.ground_height, config.payload_half(3));
end
earliestPolicy=takeoff.duration;
if ~isempty(handoffAscent)
    earliestPolicy=handoffAscent.time(end);
elseif earliestPolicy>0
    earliestPolicy=earliestPolicy+.50;
end
policyStart=Inf;
takeoffError=NaN;
terminalHoldStart=NaN;
nextInference = -Inf;
terminalCaptureRadius = 0.5;
terminalCaptureSpeed = 0.60;
goalRadius = 0.10;
stopSpeed = 0.10;
requiredSettleTime = 0.50;
settleStart = NaN;
settledSeconds = 0;
if isempty(args.TimeLimit)
    args.TimeLimit = max(25, 2 * norm(goal(1:2) - start(1:2)) + 10);
end
args.TimeLimit = args.TimeLimit + earliestPolicy;
camera = pf_depth_camera(config, true);
camera.frameRate=20;
model = spartan_model(args.ModelDir, args.PythonExe);
updates = struct('time', {}, 'state', {}, 'depth', {}, 'prediction', {}, ...
    'probability', {}, 'seconds', {}, 'plan', {}, 'goal', {});
initialFrame = [];
captured=[];
capturedTime=-Inf;
rvizInfo=struct('frames',0,'painted',0,'depth_changes',0);
liveFrames=0;
lastVisualTime = -Inf;
lastSceneTime = -Inf;
actualTrace = takeoff.start;
if ~isempty(handoffAscent), actualTrace = handoffAscent.states(1:3,1); end
sketch = args.TaskSketch;
if isempty(sketch)
    sketch = struct('start', takeoff.start, 'goal', goal, 'waypoints', zeros(3, 0), ...
        'guide', [takeoff.start, start]);
end
if nativeROS
    rotortm_connect_ros;
    pf_clear_visualization;
    [publishDepth, primeDepth] = pf_depth_stream(camera);
    if isempty(polyflyPlan)
        [publishers, messages] = pf_publish_scene(struct('config', config), [], sketch);
    else
        displayPlan = polyflyPlan;
        displayPlan.config = config;
        [publishers, messages] = pf_publish_scene(displayPlan, ...
            @(t, state) pf_reference(t, state, polyflyPlan), sketch, takeoff.start);
    end
    style = pf_visual_style;
    spartanPub = rospublisher('/spartan/reference','visualization_msgs/Marker', ...
        'DataFormat','struct','IsLatching',true);
    spartanMarker = init_marker_msg(spartanPub,5,0,'simulator',[.018 .018 .018],[1,style.spartan]);
    spartanMarker.Ns = 'spartan_reference';
    point = rosmessage('geometry_msgs/Point','DataFormat','struct');
    initialFrame = @primeCamera;
elseif wslROS
    baseline=zeros(3,0);
    if ~isempty(polyflyPlan),baseline=[takeoff.start,polyflyPlan.X(1:3,:)];end
    bridge=args.RVizBridge;
    if isempty(bridge),bridge=spartan_rviz(root);end
    bridge.scene(camera,config,baseline,sketch,setup.quad.mesh_path);
    initialFrame=@primeCamera;
end
options = struct('TimeLimit', args.TimeLimit, 'RealTime', args.RealTime, 'PublishROS', nativeROS, ...
    'PublishDesiredPath', false, 'InitialFrameHook', initialFrame, ...
    'ReferenceUpdate', @update, 'FrameHook', @showFrame, 'GoalRadius', goalRadius, ...
    'GoalAllowed', @goalReady, 'InitialMotion', handoffAscent);

clear single_payload_geometric_controller
[data, desired, times, ~, diagnostics] = hybrid_test_trajectory(setup.robots, ...
    takeoff.start, goal, false, @reference, setup.payload_params, setup.quad, options);
if args.PublishROS
    finalActual=[data{1}(1:3,:),diagnostics.final_state(1:3)];
    [~, segments] = predictionPath();
    if nativeROS
        publishSpartanPath(segments);
        rvizInfo.frames=liveFrames;
    else
        bridge.paths(finalActual,segments);
        rvizInfo=bridge.finish();
    end
end
config.obstacles = [config.obstacles(:); pf_ground_geometry(config)];
audit = pf_audit_flight(data, times, diagnostics, struct('config', config), setup, @reference);
states = [data{1}, diagnostics.final_state];
goalError = vecnorm(states(1:3, :) - goal);
updateTimes = [updates.time];
timing = [updates.seconds];
report = struct('scene', scene, 'status', diagnostics.status, 'simulation_seconds', ...
    diagnostics.final_time, 'minimum_goal_error_m', min(goalError), 'final_goal_error_m', ...
    goalError(end), 'minimum_clearance_m', audit.min_clearance_lower_bound, ...
    'max_speed_mps', max(vecnorm(states(4:6, :))), 'spartan_speed_limit_mps', profile.speed, ...
    'spartan_checkpoint', sprintf('ep%04d',profile.epoch), ...
    'max_reference_speed_mps', max([0, arrayfun(@(frame) max(vecnorm(frame.plan.trackingVelocity(1:2,:))), updates)]), ...
    'inference_updates', numel(timing), ...
    'max_update_interval_error_s', max([0, abs(diff(updateTimes) - policyPeriod)]), ...
    'median_inference_ms', 1000*median(timing), 'max_inference_ms', 1000*max(timing), ...
    'output_dir', args.OutputDir);
report.controls_finite = all(isfinite([audit.thrust(:); audit.moments(:)]));
report.camera_rate_hz = camera.frameRate;
report.policy_rate_hz = 1 / policyPeriod;
report.tracking_step = args.TrackingStep;
report.yaw_prediction_time_s = 0.5;
report.altitude_ramp_time_s = altitudeRampTime;
report.policy_start_s=policyStart;
report.takeoff_vertical_m=takeoff.height;
if ~isempty(handoffAscent)
    report.takeoff_vertical_m = diff(handoffAscent.states(9,[1,end]));
    report.takeoff_mode = 'prescribed_two_stage';
    report.takeoff_stage_heights_m = handoffAscent.stage_heights_m;
    report.takeoff_stage_durations_s = handoffAscent.stage_durations_s;
    report.takeoff_hover_seconds = handoffAscent.hover_seconds;
end
report.takeoff_hover_quad_z_m=start(3)+cableLength;
report.takeoff_height_error_m=takeoffError;
report.final_payload_speed_mps=norm(diagnostics.final_state(4:6));
report.goal_tolerance_m = goalRadius;
report.goal_speed_tolerance_mps = stopSpeed;
report.goal_settle_time_s = requiredSettleTime;
report.final_goal_settled_s = settledSeconds;
report.terminal_hold_start_s=terminalHoldStart;
beforeCruise=[times{1},diagnostics.final_time]<=policyStart+1e-9;
report.takeoff_max_horizontal_excursion_m=max(vecnorm(states(1:2,beforeCruise)-takeoff.start(1:2)));
report.guides_from_polyfly = false;
report.rviz=rvizInfo;
report.passed = strcmp(diagnostics.status,'goal_reached') && report.controls_finite && audit.collision_free;
save(fullfile(args.OutputDir, 'history.mat'), 'data', 'desired', 'times', ...
    'diagnostics', 'updates', 'audit', 'goal', 'config', 'report', 'polyflyPlan', 'takeoff', 'handoffAscent', '-v7.3');
rotortm_write_json(fullfile(args.OutputDir, 'summary.json'), report);

    function done = goalReady
        done = settledSeconds >= requiredSettleTime - 1e-9;
    end

    function readCamera(time,state)
        if time==capturedTime,return;end
        [image,position,orientation]=pf_render_depth(camera,state(7:9),state(13:16));
        captured=struct('image',image,'position',position,'orientation',orientation);
        capturedTime=time;
    end

    function primeCamera(state)
        readCamera(0,state);
        if nativeROS
            primeDepth(state(7:9),state(13:16),args.WaitForDepthView,captured);
        else
            bridge.frame(state,captured,args.WaitForDepthView);
        end
        liveFrames=liveFrames+1;
    end

    function update(time, state)
        readCamera(time,state);
        if nativeROS && time>0
            publishDepth(time,state(7:9),state(13:16),captured);
            liveFrames=liveFrames+1;
        elseif wslROS
            bridge.frame(state,captured,false);
        end
        if isinf(policyStart)
            heightError=abs(state(9)-start(3)-cableLength);
            if time<earliestPolicy || (earliestPolicy>0 && (heightError>.025 || abs(state(12))>.08))
                return;
            end
            policyStart=time;
            takeoffError=heightError;
        end
        if time < nextInference - 1e-9
            return;
        end
        nextInference = time + policyPeriod;

        [raw, base] = spartan_state(state, goal, cableLength);
        stateInput = (raw - model.stateMean) ./ model.stateScale;
        clock = tic;
        [prediction, depthInput, probability] = model.infer(stateInput, captured.image);
        elapsed = toc(clock);
        plan = spartan_decode(prediction, model, base, goal, cableLength, altitudeRampTime);
        plan = spartan_tracking_reference(plan, goal, profile);
        if isnan(terminalHoldStart) && norm(goal - state(1:3)) <= terminalCaptureRadius && ...
                norm(state(4:6)) <= terminalCaptureSpeed
            terminalHoldStart = time;
        end
        updates(end + 1) = struct('time', time, 'state', stateInput, ...
            'depth', depthInput, 'prediction', prediction, 'probability', probability, ...
            'seconds', elapsed, 'plan', plan, 'goal', goal);
    end

    function showFrame(time, state, ~, ~)
        % Require the measured payload to stay within both arrival tolerances.
        if ~isempty(updates) && norm(state(1:3) - goal) <= goalRadius && norm(state(4:6)) <= stopSpeed
            if isnan(settleStart)
                settleStart = time;
            end
            settledSeconds = time - settleStart;
        else
            settleStart = NaN;
            settledSeconds = 0;
        end
        if nativeROS && time - lastSceneTime >= 1 - 1e-9
            send(publishers{1}, messages{1});
            lastSceneTime = time;
        end
        if (~args.PublishROS && isempty(args.FrameUpdate)) || time - lastVisualTime < 0.1 - 1e-9
            return;
        end
        lastVisualTime = time;
        actualTrace(:,end+1)=state(1:3);
        [path, segments] = predictionPath();
        if nativeROS
            publishSpartanPath(segments);
        elseif wslROS
            bridge.paths(actualTrace,segments);
        end
        if ~isempty(args.FrameUpdate),args.FrameUpdate(time,state,path);end
    end

    function [path, segments] = predictionPath()
        path = zeros(3, 0);
        if ~isempty(updates)
            path = updates(end).plan.payload;
        end
        segments = reshape([path(:, 1:end-1); path(:, 2:end)], 3, []);
    end

    function publishSpartanPath(path)
        marker=spartanMarker;
        if isempty(path),marker.Action=int32(2);end
        marker.Points = repmat(point, size(path, 2), 1);
        for k = 1:size(path, 2)
            marker.Points(k).X = path(1,k);marker.Points(k).Y = path(2,k);marker.Points(k).Z = path(3,k);
        end
        send(spartanPub, marker);
    end

    function desiredState = reference(time, desiredState)
        if isempty(desiredState),desiredState=struct;end
        index=find([updates.time]<=time+1e-9,1,'last');
        if isempty(index)
            climb=rotortm_vertical_climb(time,takeoff.start,takeoff.height);
            names=fieldnames(climb);
            for k=1:numel(names),desiredState.(names{k})=climb.(names{k});end
            return;
        end
        frame = updates(index);
        desiredState.qd_yaw_des = frame.plan.yaw;
        desiredState.qd_yawdot_des = 0;
        if frame.time >= terminalHoldStart
            desiredState.pos_des = goal;
            desiredState.vel_des = zeros(3, 1);
            desiredState.acc_des = zeros(3, 1);
            return;
        end
        fraction = min(1, max(0, (time - frame.time) / policyPeriod));
        weights = [1 - fraction; fraction];
        velocity = frame.plan.trackingVelocity(:, trackingPair);
        desiredState.pos_des = frame.plan.trackingPosition(:, trackingPair) * weights;
        desiredState.vel_des = velocity * weights;
        desiredState.acc_des = diff(velocity, 1, 2) / policyPeriod;
    end
end
