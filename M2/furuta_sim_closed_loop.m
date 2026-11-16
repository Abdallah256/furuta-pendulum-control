function r = furuta_sim_closed_loop(p, ctrl, x0, tEnd, dist)
%FURUTA_SIM_CLOSED_LOOP  Nonlinear closed-loop simulation of the Furuta pendulum.
%
%   r = furuta_sim_closed_loop(p, ctrl, x0, tEnd, dist)
%
%   p     parameter struct (furuta_params)
%   ctrl  controller struct:
%           ctrl.type = 'statefb' : u = -K*x            (fields: K)
%           ctrl.type = 'pid'     : cascade PID          (fields: Kp1 Ki1 Kd1
%                                   Kp0 Kd0 N Tt), see M2_controller_design.m
%   x0    initial state [theta0; theta0_dot; theta1; theta1_dot]
%   tEnd  simulation time [s]
%   dist  (optional) torque pulse on the pendulum joint:
%           dist.t0 [s], dist.dur [s], dist.amp [N.m]
%
%   The plant is the full nonlinear model (furuta_nonlinear.m) and the motor
%   torque is saturated at +/- p.tau_max.
%
%   r.t, r.x (N-by-4), r.u (applied torque), r.u_raw (before saturation)

if nargin < 5 || isempty(dist), dist = struct('t0', inf, 'dur', 0, 'amp', 0); end
x0 = x0(:);

switch ctrl.type
    case 'statefb'
        z0 = x0;
    case 'pid'
        % extra controller states: [integral of e; filter state th1; filter state th0]
        z0 = [x0; 0; x0(3); x0(1)];
    otherwise
        error('Unknown controller type "%s".', ctrl.type);
end

% Integrate piecewise so the disturbance edges are hit exactly.
edges = unique([0, min(dist.t0, tEnd), min(dist.t0 + dist.dur, tEnd), tEnd]);
opts  = odeset('RelTol', 1e-8, 'AbsTol', 1e-10, 'MaxStep', 1e-3);
t = []; z = [];
for k = 1:numel(edges)-1
    [tk, zk] = ode45(@(t, z) rhs(t, z, p, ctrl, dist), edges(k:k+1), z0, opts);
    if k > 1, tk = tk(2:end); zk = zk(2:end, :); end
    t = [t; tk]; z = [z; zk]; %#ok<AGROW>
    z0 = zk(end, :).';
end

u = zeros(size(t)); u_raw = u;
for k = 1:numel(t)
    [u(k), u_raw(k)] = control_law(z(k, :).', p, ctrl);
end
r.t = t; r.x = z(:, 1:4); r.u = u; r.u_raw = u_raw;
end

% -------------------------------------------------------------------------
function dz = rhs(t, z, p, ctrl, dist)
[u, u_raw, e, dfilt] = control_law(z, p, ctrl);
tau_d = dist.amp*(t >= dist.t0 && t < dist.t0 + dist.dur);
dx = furuta_nonlinear(z(1:4), u, p, tau_d);
switch ctrl.type
    case 'statefb'
        dz = dx;
    case 'pid'
        % back-calculation anti-windup (inactive while u is not saturated)
        de_int = e + (u - u_raw)/(ctrl.Ki1*ctrl.Tt);
        dz = [dx; de_int; dfilt];
end
end

% -------------------------------------------------------------------------
function [u, u_raw, e, dfilt] = control_law(z, p, ctrl)
e = 0; dfilt = [];
switch ctrl.type
    case 'statefb'
        u_raw = -ctrl.K*z(1:4);
    case 'pid'
        th0 = z(1); th1 = z(3); xi = z(5); xf1 = z(6); xf0 = z(7);
        % filtered derivatives of the two MEASURED angles: N*s/(s+N)
        th1d_f = ctrl.N*(th1 - xf1);
        th0d_f = ctrl.N*(th0 - xf0);
        dfilt  = [th1d_f; th0d_f];          % xf' = N*(theta - xf)
        % outer loop (arm PD) -> pendulum angle reference
        th1_ref = ctrl.Kp0*(0 - th0) - ctrl.Kd0*th0d_f;
        % inner loop (pendulum PID, derivative on measurement)
        e     = th1_ref - th1;
        u_raw = ctrl.Kp1*e + ctrl.Ki1*xi - ctrl.Kd1*th1d_f;
end
u = min(max(u_raw, -p.tau_max), p.tau_max);
end
