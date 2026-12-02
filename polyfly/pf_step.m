function xn=pf_step(x,u,h)
% Exact constant-jerk integration; identical to RK4 for the triple integrator.
xn=[x(1:3)+h*x(4:6)+h^2/2*x(7:9)+h^3/6*u; ...
    x(4:6)+h*x(7:9)+h^2/2*u; x(7:9)+h*u];
end
