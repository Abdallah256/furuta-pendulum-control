function c = controllers(p)
%CONTROLLERS  Design the three Milestone 2 controllers.
%
%   c.pid  : PID on the pendulum angle     tau = Kp*th1 + Ki*int(th1) + Kd*th1'
%   c.pp   : pole placement                tau = -K*x
%   c.lqr  : LQR                           tau = -K*x

[A, B] = linear_model(p);

%% 1) PID (tuned by pole placement on the pendulum loop)
% The pendulum row of the TA model is   th1'' = a43*th1 + b4*tau
% With tau = Kp*th1 + Ki*int(th1) + Kd*th1' the closed-loop polynomial is
%   s^3 + (-b4*Kd) s^2 + (-b4*Kp - a43) s + (-b4*Ki)
% We pick 3 poles and solve for Kp, Ki, Kd (b4 < 0, so all gains come out positive).
a43 = A(4,3);  b4 = B(4);
c.pid.poles = [-8+8j, -8-8j, -10];         % zeta = 0.707, faster than the 11.4 rad/s instability
cp = real(poly(c.pid.poles));              % [1 c2 c1 c0]
c.pid.Kd = cp(2) / (-b4);
c.pid.Kp = (cp(3) + a43) / (-b4);
c.pid.Ki = cp(4) / (-b4);

%% 2) Pole placement (full state feedback)
% Dominant pair: zeta = 0.707, wn = 7.07 rad/s  ->  settling time ~ 4/(zeta*wn) = 0.8 s
% Two fast real poles so the dominant pair really dominates.
c.pp.poles = [-5+5j, -5-5j, -15, -18];
c.pp.K = place(A, B, c.pp.poles);

%% 3) LQR (Bryson's rule: weight = 1 / (largest acceptable value)^2)
th0_max = deg2rad(15);                     % arm may move up to 15 deg
th1_max = deg2rad(10);                     % pendulum may lean up to 10 deg
c.lqr.Q = diag([1/th0_max^2, 0, 1/th1_max^2, 0]);
c.lqr.R = 1/p.tau_max^2;                   % torque up to tau_max
c.lqr.K = lqr(A, B, c.lqr.Q, c.lqr.R);
c.lqr.poles = eig(A - B*c.lqr.K).';
end
