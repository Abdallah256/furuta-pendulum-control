function c = furuta_controllers(p)
%FURUTA_CONTROLLERS  The three stabilising controllers of Milestone 2.
%
%   c = furuta_controllers(p) returns
%       c.pp   pole-placement state feedback   u = -K*x
%       c.lqr  LQR state feedback              u = -K*x
%       c.pid  cascade PID (pendulum PID inside, arm PD outside)
%   Each sub-struct can be passed directly to furuta_sim_closed_loop.
%   The design reasoning is documented in M2_controller_design.m.
%
%   State x = [theta0; theta0_dot; theta1; theta1_dot], u = tau.

[A, B] = furuta_linear(p, 'up');

%% 1. Pole placement --------------------------------------------------------
% Specification on the dominant pair: damping ratio zeta = 0.707 and 2 %
% settling time Ts = 4/(zeta*wn) = 0.8 s  ->  sigma = zeta*wn = 5 rad/s
%   s_1,2 = -5 +/- 5j
% The two remaining poles are placed 3x and 3.6x further left so they do
% not affect the dominant response (and are distinct, as place() needs).
zeta  = 1/sqrt(2);
Ts    = 0.8;
sigma = 4/Ts;
wd    = sigma*sqrt(1 - zeta^2)/zeta;
c.pp.type  = 'statefb';
c.pp.poles = [-sigma + 1j*wd, -sigma - 1j*wd, -3*sigma, -3.6*sigma];
c.pp.K     = place(A, B, c.pp.poles);

%% 2. LQR -------------------------------------------------------------------
% Bryson's rule: Q_ii = 1/(max acceptable x_i)^2, R = 1/(max u)^2
%   arm angle      allowed to move 15 deg while recovering
%   pendulum angle kept inside 10 deg (validity of the linear model)
%   arm rate       not penalised
%   pendulum rate  150 deg/s. Without this weight the fast closed-loop mode
%                  relies on the near-cancellation b2*k2 + b4*k4 and becomes
%                  very lightly damped (zeta ~ 0.1) if m1 and l1 are 20 %
%                  off; with it that mode keeps zeta ~ 0.5. A heavier
%                  weight (e.g. 80 deg/s) is even more robust but pushes a
%                  pole to -150 rad/s, too fast for the sensors/sample time.
%   torque         actuator limit tau_max
c.lqr.type = 'statefb';
c.lqr.Q    = diag([1/deg2rad(15)^2, 0, 1/deg2rad(10)^2, 1/deg2rad(150)^2]);
c.lqr.R    = 1/p.tau_max^2;
[c.lqr.K, c.lqr.S, c.lqr.poles] = lqr(A, B, c.lqr.Q, c.lqr.R);
c.lqr.poles = c.lqr.poles.';

%% 3. Cascade PID -----------------------------------------------------------
% Inner loop: PID on the pendulum angle  (stabilises theta1)
%     e   = theta1_ref - theta1
%     tau = Kp1*e + Ki1*int(e) - Kd1*d(theta1)/dt
% Outer loop: PD on the arm angle (brings the arm back to theta0 = 0)
%     theta1_ref = Kp0*(0 - theta0) - Kd0*d(theta0)/dt
% Derivatives are taken from the measured angles through N*s/(s+N).
% The inner gains are negative because the plant gain from tau to theta1
% (b4) is negative: a positive torque makes the pendulum fall backwards.
c.pid.type = 'pid';
c.pid.Kp1  = -1.5;      % [N.m/rad]
c.pid.Ki1  = -3.0;      % [N.m/(rad.s)]
c.pid.Kd1  = -0.15;     % [N.m.s/rad]
c.pid.Kp0  =  0.22;     % [rad/rad]
c.pid.Kd0  =  0.065;    % [rad.s/rad]
c.pid.N    =  150;      % derivative filter corner [rad/s]
c.pid.Tt   =  0.05;     % anti-windup (back-calculation) time constant [s]

% Equivalent LTI controller  tau = Ky(s)*[theta0; theta1]  (for analysis)
s  = tf('s');
Dn = c.pid.N*s/(s + c.pid.N);
PI = c.pid.Kp1 + c.pid.Ki1/s;
c.pid.Ky = [-PI*(c.pid.Kp0 + c.pid.Kd0*Dn), -PI - c.pid.Kd1*Dn];

% Exact closed-loop state matrix with the linear plant. States:
%   z = [x(4); xi = int(e); xf1; xf0],   xf' = N*(theta - xf)  (filter states)
q = c.pid;  N = q.N;
e_row = [-q.Kp0 - q.Kd0*N, 0, -1, 0, 0, 0, q.Kd0*N];
u_row = q.Kp1*e_row + [0 0 0 0 q.Ki1 0 0] + [0 0 -q.Kd1*N 0 0 q.Kd1*N 0];
Acl = [A, zeros(4, 3); zeros(3, 7)] + [B; 0; 0; 0]*u_row;
Acl(5, :) = e_row;
Acl(6, :) = [0 0 N 0 0 -N 0];
Acl(7, :) = [N 0 0 0 0 0 -N];
c.pid.Acl = Acl;
end
