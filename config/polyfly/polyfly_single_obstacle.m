function c=polyfly_single_obstacle
% Scene from PolyFly experiments/base.yaml, commit fd89bf9.
% Obstacle dimensions are FULL sizes in metres. z=0 is the baseline origin.
c.source_commit='fd89bf90c542a38a5673a8da722c5d0c7bb511ab';
c.start=[0;0;0]; c.goal=[2.5;0;0];
c.obstacles=struct('center',[1;0;0],'size',[0.2;2;3]);
c.lower=[-1;-3;0;-0.6;-0.6;-0.6;-0.4;-0.4;-0.4];
c.upper=[5;3;0.75;0.6;0.6;0.6;0.4;0.4;0.4];
c.jerk_limit=0.8; c.margin=0.2; c.horizon=80;
c.min_dt=0.01; c.max_dt=0.3; c.grid=0.1;
c.Qi=5; c.Qu=5; c.Qtime=600;
% Declared collision envelopes, independent of display mesh and point-mass inertia.
c.robot_half=[0.18;0.18;0.05]; c.payload_half=[0.05;0.05;0.05]; c.cable_radius=0.005;
c.verify_dt=0.01; c.minimum_actual_clearance=0;
c.global_planner_robot_radius=max(c.robot_half(1:2));c.constraint_min_dist=6;c.tube_distance=Inf;c.solver_max_iterations=10000;
end
