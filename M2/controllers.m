function c = controllers(p)
%CONTROLLERS  Design the three Milestone 2 controllers.
%
%   c.pid  : PID on the pendulum angle     tau = Kp*th1 + Ki*int(th1) + Kd*th1'
%   c.pp   : pole placement                tau = -K*x
%   c.lqr  : LQR                           tau = -K*x
%   tau is the torque command sent to the motor driver (see params.m, section 3).
%   All designs use the linear model WITH the motor's back-EMF.

[A, B] = linear_model(p, 'up', true);    % upright, with the GA25-370 motor
p_motor = min(real(eig(A)));             % -73.5 rad/s: the arm speed, braked by the motor's back-EMF.
% Both pole-placement designs below keep this fast pole where it is: moving it
% would mean fighting the motor (bigger gains, much smaller phase margin).

%% 0) Control requirements (step 2 of the standard design procedure)
% Test: pendulum released 10 deg from upright, and a tap on the pendulum.
c.req.Ts_max   = 1.0;       % R1: theta1 settles (2% band) in less than 1 s
c.req.zeta_min = 0.7;       % R2: dominant closed-loop poles damped, zeta >= 0.7
c.req.PM_min   = 45;        % R3: phase margin >= 45 deg (loop broken at the motor input)
c.req.tau_max  = p.tau_max; % R4: |tau| <= 0.2 N.m (brief saturation allowed)
c.req.arm_max  = 30;        % R5: arm stays within +-30 deg and returns to 0
                            %     (state feedback only: the PID cannot see the arm)

%% 1) PID (tuned by pole placement on the pendulum loop)
% With the motor, the pendulum angle responds to the torque command as
%   theta1/tau = b4*s / (s^3 + a2*s^2 + a1*s + a0)
%   a2 = b_m*b2,  a1 = -a43,  a0 = -b_m*m1*g*l1/Delta      (b_m = 0 gives the TA model)
% With tau = Kp*th1 + Ki*int(th1) + Kd*th1' the closed-loop polynomial is
%   s^3 + (a2 - b4*Kd) s^2 + (a1 - b4*Kp) s + (a0 - b4*Ki)
% We pick 3 poles and solve for Kp, Ki, Kd (b4 < 0, so all gains come out positive).
a43 = A(4,3);  b4 = B(4);  b2 = B(2);
a2 = p.motor.b*b2;
a1 = -a43;
a0 = -p.motor.b*p.m1*p.g*p.l1/(p.I0*p.Jp - p.h^2);
c.pid.poles = [-10+10j, -10-10j, p_motor]; % zeta = 0.707, wn = 14 rad/s: faster than the 10.9 rad/s instability,
                                            % + the motor's own fast pole, left in place
cp = real(poly(c.pid.poles));              % [1 c2 c1 c0]
c.pid.Kd = (cp(2) - a2) / (-b4);
c.pid.Kp = (cp(3) - a1) / (-b4);
c.pid.Ki = (cp(4) - a0) / (-b4);

%% 2) Pole placement (full state feedback)
% Dominant pair: zeta = 0.707, wn = 7.07 rad/s  ->  settling time ~ 4/(zeta*wn) = 0.8 s
% Two fast real poles so the dominant pair really dominates: -15, and the motor pole.
c.pp.poles = [-5+5j, -5-5j, -15, p_motor];
c.pp.K = place(A, B, c.pp.poles);

%% 3) LQR (Bryson's rule: weight = 1 / (largest acceptable value)^2)
th0_max = deg2rad(15);                     % arm may move up to 15 deg
th1_max = deg2rad(10);                     % pendulum may lean up to 10 deg
w1_max  = deg2rad(200);                    % pendulum may turn at up to 200 deg/s
% Without the speed weight the LQR is faster but goes unstable if l1 is 20 % longer
% than in the CAD (M2_control.m section 9); this weight makes it robust.
c.lqr.Q = diag([1/th0_max^2, 0, 1/th1_max^2, 1/w1_max^2]);
c.lqr.R = 1/p.tau_max^2;                   % torque up to tau_max
c.lqr.K = lqr(A, B, c.lqr.Q, c.lqr.R);
c.lqr.poles = eig(A - B*c.lqr.K).';

%% 4) Swing-up + catch (used by Furuta_SwingUp.slx, see swingup_controller.m)
c.swing.K = c.lqr.K;                       % catch with the LQR above
c.swing.Jp = p.Jp;  c.swing.mgl = p.m1*p.g*p.l1;    % for the pendulum energy E
c.swing.kE = 10;                           % energy-pumping gain
c.swing.kd = 0.01;                         % arm damping while swinging
c.swing.b_m = p.motor.b;                   % motor back-EMF, cancelled while swinging
c.swing.tau_swing = 0.015;                 % gentle torque while swinging -> ~5 swings [N.m]
c.swing.catch_angle   = deg2rad(20);       % switch to LQR within 20 deg of upright
c.swing.release_angle = deg2rad(45);       % back to swinging if it falls past 45 deg
end
