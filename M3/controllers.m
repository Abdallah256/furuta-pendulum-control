function c = controllers(p)
%CONTROLLERS  Design the three Milestone 2 controllers.
%
%   c.pid  : PID on the pendulum angle + outer arm loop (cascade)
%            e = th1 - (Ka*th0 + Kb*th0'),  tau = Kp*e + Ki*int(e) + Kd*th1'
%   c.pp   : pole placement                tau = -K*x
%   c.lqr  : LQR                           tau = -K*x
%   tau is the torque command sent to the motor driver (see params.m, section 3).
%   All designs use the linear model WITH the motor's back-EMF.

[A, B] = linear_model(p, 'up', true);    % upright, with the GA25-370 motor
p_motor = min(real(eig(A)));             % -12 rad/s: the arm speed, braked by the motor's back-EMF.
% Both pole-placement designs below keep this fast pole where it is: moving it
% would mean fighting the motor (bigger gains, much smaller phase margin).

%% 0) Control requirements (step 2 of the standard design procedure)
% Test: pendulum released 10 deg from upright, and a tap on the pendulum.
c.req.Ts_max   = 1.3;       % R1: theta1 settles (2% band) in less than 1.3 s (was 1 s; relaxed 2026-12-18 so the
                            %     LQR can use smaller gains: on the rig its vibration, not speed, was the problem)
c.req.zeta_min = 0.7;       % R2: dominant closed-loop poles damped, zeta >= 0.7
c.req.PM_min   = 45;        % R3: phase margin >= 45 deg (loop broken at the motor input)
c.req.tau_max  = p.tau_max; % R4: |tau| <= 2.0 N.m (brief saturation allowed)
c.req.arm_max  = 35;        % R5: arm stays within +-35 deg and returns to 0 (30 until the rotor fit: with the
                            %     measured heavy rotor and the 12 V limit every design needs 29-31 deg)
                            %     (the PID meets it through its outer arm loop, section 1b)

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
c.pid.poles_inner = [-10+10j, -10-10j, p_motor]; % zeta = 0.707, wn = 14 rad/s: faster than the 11.1 rad/s
                                            % instability, + the motor's own fast pole, left in place
cp = real(poly(c.pid.poles_inner));        % [1 c2 c1 c0]
Kd0 = (cp(2) - a2) / (-b4);
Kp0 = (cp(3) - a1) / (-b4);
Ki0 = (cp(4) - a0) / (-b4);

% 1b) Outer arm loop (cascade). The PID alone cannot see the arm, so the arm drifts away
% (R5 fails). The outer loop leans the pendulum reference to bring the arm home:
%   theta1_ref = Ka*theta0 + Kb*theta0'
%   tau = Kp*(theta1 - theta1_ref) + Ki*integral(theta1 - theta1_ref) + Kd*theta1'
% Closed loop = 5 poles (4 states + the integral). Adding the outer loop moves the inner
% poles, so all 5 gains are solved together: inner pair -10 +- 10j and the motor pole as
% above, plus a slow arm pair -2.5 +- 2.5j (zeta 0.707, arm settles in ~1.6 s). Start: the
% inner-loop gains above. (Matching 5 polynomial coefficients needs a numerical solve.)
c.pid.poles = [c.pid.poles_inner, -2.5+2.5j, -2.5-2.5j];
tgt  = real(poly(c.pid.poles));
Acl  = @(k) [A + B*[-k(1)*k(4), -k(1)*k(5), k(1), k(3)], B*k(2); -k(4), -k(5), 1, 0, 0];
opts = optimoptions('fsolve', 'Algorithm', 'levenberg-marquardt', 'Display', 'off', ...
                    'FunctionTolerance', 1e-14, 'StepTolerance', 1e-14);
[k, ~, flag] = fsolve(@(k) (real(poly(Acl(k))) - tgt)./tgt, [Kp0 Ki0 Kd0 -0.1 -0.02], opts);
assert(flag > 0 && max(abs(sort(eig(Acl(k))) - sort(c.pid.poles(:)))) < 1e-3, 'PID pole solve failed');
[c.pid.Kp, c.pid.Ki, c.pid.Kd, c.pid.Ka, c.pid.Kb] = deal(k(1), k(2), k(3), k(4), k(5));
% the same law written as state feedback, for the analysis in M2_control.m:
%   tau = Kx*x + Ki*z,   z' = Cz*x   (z = integral of theta1 - theta1_ref)
c.pid.Kx = [-c.pid.Kp*c.pid.Ka, -c.pid.Kp*c.pid.Kb, c.pid.Kp, c.pid.Kd];
c.pid.Cz = [-c.pid.Ka, -c.pid.Kb, 1, 0];

%% 2) Pole placement (full state feedback)
% Dominant pair: zeta = 0.707, wn = 7.07 rad/s  ->  settling time ~ 4/(zeta*wn) = 0.8 s
% Two fast real poles so the dominant pair really dominates: -15, and the motor pole.
c.pp.poles = [-5+5j, -5-5j, -15, p_motor];
c.pp.K = place(A, B, c.pp.poles);

%% 3) LQR (Bryson's rule: weight = 1 / (largest acceptable value)^2)
th0_max = deg2rad(40);                     % arm may move up to 40 deg (was 20: a loose arm weight lowers every gain)
th1_max = deg2rad(10);                     % pendulum may lean up to 10 deg
w1_max  = deg2rad(100);                    % pendulum may turn at up to 100 deg/s
% Without the speed weight the LQR is faster but goes unstable if l1 is 20 % longer
% than in the CAD (M2_control.m section 9); this weight makes it robust.
% (With the measured motor, 15 deg / 200 deg/s left only 27 of the 36 plants stable.)
c.lqr.Q = diag([1/th0_max^2, 0, 1/th1_max^2, 1/w1_max^2]);
c.lqr.R = 8/p.tau_max^2;                   % torque is 8x more "expensive" than Bryson's rule (tau_max).
                                           % 2026-12-18: on the rig the LQR vibrated most (theta1 3.6 deg rms vs PID 1.5);
                                           % vibration ranks with the theta1' gain (PID 1.08, PP 1.56, LQR 2.33), because
                                           % the speed is a noisy encoder difference. R x8 + arm 40 deg: theta1' gain 1.64,
                                           % torque chatter -34 % in Furuta_M3_Sim, catch and push unchanged; costs settling
                                           % ~1.27 s (hence R1 = 1.3 s).
c.lqr.K = lqr(A, B, c.lqr.Q, c.lqr.R);
c.lqr.poles = eig(A - B*c.lqr.K).';

%% 4) Swing-up + catch (from V2; section 5 builds the Stateflow supervisor on these numbers)
c.swing.K = c.lqr.K;                       % catch with the LQR above
c.swing.Jp = p.Jp;  c.swing.mgl = p.m1*p.g*p.l1;    % for the pendulum energy E
c.swing.kE = 10;                           % energy-pumping gain
c.swing.kd = 0.01;                         % arm damping while swinging
c.swing.b_m = p.motor.b;                   % motor back-EMF, cancelled while swinging
c.swing.tau_swing = 0.015;                 % gentle torque while swinging -> ~5 swings [N.m]
c.swing.catch_angle   = deg2rad(20);       % switch to LQR within 20 deg of upright
c.swing.release_angle = deg2rad(45);       % back to swinging if it falls past 45 deg

%% 5) Stateflow supervisor (Milestone 3: Furuta_M3_Sim.slx and the ESP32 model)
% Same swing-up law and angles as section 4, plus the extra guards of the hybrid supervisor.
c.sup = rmfield(c.swing, 'K');             % the balance controller is picked by ctrl (1 PID, 2 PP, 3 LQR)
% Retuned 2026-12-07 for the MEASURED motor (params.m section 3): its rotor makes the arm ~70x
% heavier than the datasheet model, so the old torques (0.065 N.m) only swung the pendulum
% to ~35 deg in simulation - and on the rig it got stuck at 85-100 deg.
c.sup.kE         = 30;                     % energy-pumping gain (10 in M2: too weak for the heavy arm)
c.sup.b_m        = 0.5*p.motor.b;          % cancel only HALF the back-EMF while swinging. Full cancelling is
                                           % positive feedback on the arm speed if the real b_m is smaller: rig run
                                           % 2026-12-07 reached 163 deg and caught, but the arm ran to -180 deg -> SAFE.
                                           % Simulation with Ke x0.8 showed the same run-away for every kd/kp0.
c.sup.E_ref      = 0.03*c.sup.mgl;         % RIG run18 (0.30): the pendulum spun over the top 47 times at 8-9.5 rad/s
                                           % (0.30 = 8.9 rad/s at upright), never under catch_rate. 0.03 = 2.8 rad/s.
                                           % pump to a bit MORE than the upright energy (0), so the arm terms
                                           % and the pendulum friction cannot stop it just short of the catch zone
% With these (Jm = 0.025): caught for Jm x0.4/0.7/1/1.3 and Ke x0.8 (5 of 5 cases in Furuta_M3_Sim), arm within 76 deg.
c.sup.tau_swing  = 1.5;                    % pump torque limit [N.m] (1.0: no catch in simulation once Jm = 0.025)
c.sup.kp0        = 0.3;                    % pulls the arm back to 0 while swinging (soft limit is +-180 deg)
                                           % (0.1: arm passed 180 deg -> SAFE in some runs)
c.sup.kd         = 0.03;                   % arm damping while swinging (0.1-0.3: ate the pump, swing stuck at ~100 deg)
c.sup.T_return   = 2;                      % after the catch the held arm angle goes back to 0 with this time constant [s]
c.sup.catch_rate = 4;                      % catch only if |theta1'| < 4 rad/s (6 until the rig run of 2026-12-07: caught at
                                           % ~6 rad/s, the arm hit the motor's top speed (~8 rad/s at 12 V) and lost it)
c.sup.arm_limit  = deg2rad(180);           % soft limit: arm beyond +-180 deg -> SAFE (motor off)
c.sup.kick_tau   = 0.5;                    % a hanging pendulum at rest has no swing to pump:
c.sup.kick_time  = 0.2;                    % push the arm with 0.5 N.m for 0.2 s to start it
% The values above were tuned on the 130 rpm motor (I0 = 0.0251).
if p.motor.rpm == 250
    % 250 rpm motor (2026-12-18): the rotor (I0, b_m) scales with N^2, so the arm torques are scaled by
    % s = I0/0.0251 = 0.28. The pump was then retuned in Furuta_M3_Sim (s*kE stalled 26 deg short of upright):
    % kE 40 + E_ref 0.10 caught 4 of 5 plants (Jm x0.6/1/1.5, Ke x0.8/1.2), arm within 142 deg.
    s = p.I0/0.0251;
    c.sup.kp0 = s*c.sup.kp0;  c.sup.kd = s*c.sup.kd;
    % the kick must beat the start voltage, which does not scale: keep the old kick VOLTAGE (0.5 N.m = 2.4 V + V0).
    % (s*0.5 = 0.14 N.m = 1.3 V + V0: rig 2026-12-18 14:07, the motor beeped and did not move.)
    c.sup.kick_tau = 0.5*p.motor.Kt/1.39;
    c.sup.tau_swing = 0.41;   c.sup.kE = 40;           c.sup.E_ref = 0.10*c.sup.mgl;
end
% (0.015 N.m / 0.1 s on the rig was 0.12 V + V0 = 2.9 V, below the motor's breakaway: nothing moved.
%  0.5 N.m = 2.4 V, + V0 on the rig.)
end
