function [state_struct,stop] = circle(t, state_struct, init_pos, r, period, circle_duration, height)

% CIRCLE trajectory generator for a circle

% =================== Your code goes here ===================
% You have to set the pos, vel, acc, yaw and yawdot variables
persistent Radius;
persistent ramp_theta_coeff;
persistent zcoeff;
persistent tf;
persistent last_pos;
persistent final_pos;
persistent offset_pos;
persistent T;
persistent omega_des;
persistent ramp_t;
persistent ramp_dist;
persistent circle_dist;
persistent start
persistent duration;
persistent climb_t;
persistent climb_h;
persistent climb_z;

if nargin~=2
    if nargin<7 || isempty(height), height = 0; end
    validateattributes(height,{'numeric'},{'scalar','real','finite','nonnegative'});
    disp('Generating Circular Trajectory ...');
    Radius = r;
    start = init_pos(:);
    climb_h = double(height);
    climb_z = start(3) + climb_h;
    offset_pos = [start(1)-Radius;start(2);0];
    T = period;
    omega_des = 2*pi/T;
    
    alpha_des = pi/40;
    ramp_t = omega_des/alpha_des;
    duration = circle_duration;

    if climb_h > 0
        % Quintic vertical takeoff staying within conservative vel/acc/jerk limits.
        climb_t = max([0.5, 1.875*climb_h/0.4, sqrt((10/sqrt(3))*climb_h/0.3), (60*climb_h/0.6)^(1/3)]);
    else
        climb_t = 0;
    end
    
    %zinitial = [0 Radius/2 0 0 0 0]';
    %zinitial = [init_pos(3) 0 0 end_pos(3) 0 0]';
    %thetainitial = [0 2*pi 0 0 0 0]';
    thetainitial = [0 0 0 ramp_t*omega_des 0 0]';
    A = [generate_poly(5,2,0);
        generate_poly(5,2,1)];
    
    %A = [1  t0 t0^2 t0^3   t0^4   t0^5;
    %     1  tf tf^2 tf^3   tf^4   tf^5;
    %     0  1  2*t0 3*t0^2 4*t0^3 5*t0^4;
    %     0  1  2*tf 3*tf^2 4*tf^3 5*tf^4;
    %     0  0  2    6*t0   12*t0^2 20*t0^3;
    %     0  0  2    6*tf   12*tf^2 20*tf^3;];
    
    %zcoeff = inv(A)*zinitial;
    ramp_theta_coeff = inv(A)*thetainitial;
    ramp_dist = sum(ramp_theta_coeff.*[1,1/2,1/3,1/4,1/5,1/6]');
    circle_dist = omega_des*duration;
    tf = climb_t + ramp_t * 2 + duration;
    final_theta = 2*ramp_dist + circle_dist;
    x_pos = Radius * cos(final_theta);
    y_pos = Radius * sin(final_theta);
    stop = offset_pos + [x_pos ; y_pos; climb_z];
    final_pos=stop;
    rotortm_trajectory_info(struct('finish',tf,'stop',stop,'climb_t',climb_t));
    
else
    
    %polynominalmat = [1 t  (t)^2   (t)^3   (t)^4   (t)^5;
    %                  0 1  2*(t)   3*(t)^2 4*(t)^3 5*(t)^4;
    %                  0 0  2       6*(t)   12*(t)^2 20*(t)^3];
    if t < climb_t
        u = max(0, t) / climb_t;
        z_pos = start(3) + climb_h * (10*u^3 - 15*u^4 + 6*u^5);
        z_vel = climb_h * (30*u^2 - 60*u^3 + 30*u^4) / climb_t;
        z_acc = climb_h * (60*u - 180*u^2 + 120*u^3) / climb_t^2;
        z_jrk = climb_h * (60 - 360*u + 360*u^2) / climb_t^3;
        pos = [start(1); start(2); z_pos];
        last_pos = pos;
        vel = [0; 0; z_vel];
        acc = [0; 0; z_acc];
        jrk = [0; 0; z_jrk];
        yaw = 0;
        yawdot = 0;
    elseif t < tf
        tc = t - climb_t;
        if tc<=ramp_t % ramping up the circle
            dt = tc/ramp_t;
            integral_poly = generate_poly(6,0,dt);
            integral_poly = integral_poly(2:7).*[1,1/2,1/3,1/4,1/5,1/6];
            polynominalmat = [integral_poly;generate_poly(5,2,dt)];
            
            theta_d = polynominalmat*ramp_theta_coeff;
            theta_d = theta_d.*[1;1/ramp_t;1/ramp_t^2;1/ramp_t^3];
            %z_d = polynominalmat*zcoeff;
            
        elseif (tc <= ramp_t + duration) % constant velocity cruising
            dt = tc - ramp_t;
            theta_d = zeros(4,1);
            theta_d(1) = omega_des * dt + ramp_dist;
            theta_d(2) = omega_des;
            
        else  % ramping down the circle
            dt = 1 - (tc - duration - ramp_t)/ramp_t;
            integral_poly = generate_poly(6,0,dt);
            integral_poly = integral_poly(2:7).*[1,1/2,1/3,1/4,1/5,1/6];
            polynominalmat = [integral_poly;generate_poly(5,2,dt)];
            
            theta_d = polynominalmat*ramp_theta_coeff;
            theta_d = theta_d.*[1;1/ramp_t;1/ramp_t^2;1/ramp_t^3];
            theta_d(1) = circle_dist + 2*ramp_dist - theta_d(1);
            % Reversed ramp time changes angular acceleration sign.
            theta_d(3) = -theta_d(3);
        end
        
        x_pos = Radius * cos(theta_d(1));
        y_pos = Radius * sin(theta_d(1));
        x_vel = -Radius * sin(theta_d(1)) * theta_d(2);
        y_vel =  Radius * cos(theta_d(1)) * theta_d(2);
        x_acc = -Radius * cos(theta_d(1)) * theta_d(2)^2 - Radius * sin(theta_d(1)) * theta_d(3);
        y_acc = -Radius * sin(theta_d(1)) * theta_d(2)^2 + Radius * cos(theta_d(1)) * theta_d(3);
        x_jrk = Radius * sin(theta_d(1)) * theta_d(2)^3 - 3 * Radius * cos(theta_d(1)) * theta_d(2) * theta_d(3) - Radius * sin(theta_d(1)) * theta_d(4);
        y_jrk = -Radius * cos(theta_d(1)) * theta_d(2)^3 - 3 * Radius * sin(theta_d(1)) * theta_d(2) * theta_d(3) + Radius * cos(theta_d(1)) * theta_d(4);
        
        pos = offset_pos + [x_pos ; y_pos; climb_z];
        last_pos = pos;
        vel = [x_vel ; y_vel; 0];
        acc = [x_acc ; y_acc; 0];
        jrk = [x_jrk ; y_jrk; 0];
        yaw = 0;
        yawdot = 0;
        
    else
        
        pos = final_pos;
        vel = [0 ; 0; 0];
        acc = [0 ; 0; 0];
        jrk = [0 ; 0; 0];
        yaw = 0;
        yawdot = 0;
    
    end
    
    
    state_struct.pos_des = pos(:);
    state_struct.vel_des = vel(:);
    state_struct.acc_des = acc(:);
    state_struct.jrk_des = jrk(:);
    state_struct.qd_yaw_des = yaw;
    state_struct.qd_yawdot_des = yawdot;
    state_struct.quat_des = [1,0,0,0];
    state_struct.omega_des = [0,0,0];
    
end
