function tau = swingup_controller(x, sw)
%SWINGUP_CONTROLLER  Swing the pendulum up from hanging, then balance it with LQR.
%
%   x  = [theta0; theta0_dot; theta1; theta1_dot]   (theta1 = 0 upright, pi hanging)
%   sw = settings from setup_workspace.m (gains, limits, LQR gain K)
%
%   1) SWING-UP (energy pumping)
%      Pendulum energy, zero when it is at rest upright:
%          E = 1/2*Jp*theta1_dot^2 + m1*g*l1*(cos(theta1) - 1)
%      Hanging at rest E = -2*m1*g*l1 (negative). From the equations of motion,
%          dE/dt ~ -h*cos(theta1)*theta1_dot * theta0_ddot
%      so pushing the arm with  tau = kE*E*theta1_dot*cos(theta1)  gives
%      dE/dt ~ -kE*E*(...)^2 > 0 while E < 0: every swing adds energy until
%      E = 0, i.e. until the pendulum just reaches the top.  A small arm
%      damping term -kd*theta0_dot keeps the arm from spinning up.
%      The motor's back-EMF brakes the arm (tau = tau_cmd - b_m*theta0'), which
%      would kill the pumping, so while swinging we add +b_m*theta0' to cancel it.
%
%   2) CATCH (LQR)
%      When the pendulum is within sw.catch_angle of upright, switch to the
%      Milestone 2 LQR  tau = -K*(x - x_ref). x_ref holds the arm at the angle
%      where the catch happened. If the pendulum ever falls past
%      sw.release_angle, go back to swinging (it will try again).

persistent balancing th0_ref
if isempty(balancing), balancing = false; th0_ref = 0; end

th0 = x(1);        th0d = x(2);
th1 = wrap(x(3));  th1d = x(4);              % theta1 in [-pi, pi): one full turn = 0

if ~balancing && abs(th1) < sw.catch_angle
    balancing = true;   th0_ref = th0;       % close to the top: catch it here
elseif balancing && abs(th1) > sw.release_angle
    balancing = false;                       % lost it: swing up again
end

if balancing
    tau = -sw.K * [th0 - th0_ref; th0d; th1; th1d];      % LQR from Milestone 2
else
    E   = 0.5*sw.Jp*th1d^2 + sw.mgl*(cos(th1) - 1);
    tau = sw.kE*E*th1d*cos(th1) - sw.kd*th0d;
    tau = min(max(tau, -sw.tau_swing), sw.tau_swing);   % gentle torque while swinging
    tau = tau + sw.b_m*th0d;                             % cancel the motor's back-EMF
end
end

function a = wrap(a)
a = mod(a + pi, 2*pi) - pi;
end
