function [A, B, C, D] = linear_model(p, eq, motor)
%LINEAR_MODEL  TA state-space model of the Furuta pendulum.
%
%   [A,B,C,D] = linear_model(p)          about the UPRIGHT equilibrium (theta1 = 0)
%   [A,B,C,D] = linear_model(p, 'down')  about the HANGING equilibrium (theta1 = pi)
%   [A,B,C,D] = linear_model(p, eq, true) with the GA25-370 motor in front (Milestone 2)
%
%   x = [theta0; theta0_dot; theta1; theta1_dot],  u = tau,  y = [theta0; theta1]
%   (with the motor, u = tau_cmd: the torque the controller asks the driver for)
%   (for 'down' the third state is the deviation theta1 - pi)
%
%   TA equations of motion (linearised about theta1 = 0):
%       I0*theta0'' + h*theta1''             = tau
%       h *theta0'' + Jp*theta1'' - m1*g*l1*theta1 = 0
%
%   In matrix form  [I0 h; h Jp] * [theta0''; theta1''] = [tau; m1*g*l1*theta1]
%   so we just multiply by the inverse of the 2x2 matrix (determinant Delta).
%
%   Hanging: theta1 = pi + d, so sin(theta1) = -d and cos(theta1) = -1.
%   Then h -> -h and gravity pulls back:  [I0 -h; -h Jp] * [theta0''; d''] = [tau; -m1*g*l1*d]
%
%   Motor: the shaft torque is  tau = tau_cmd - b_m*theta0'  (back-EMF, params.m section 3),
%   so A gets the extra term  -B*b_m  in the theta0' column. B stays the same.
%
%   Bearing friction (params.m section 4): -b0*theta0' on the first row, -b1*theta1' on
%   the second. Through the inverse 2x2 matrix this adds to the theta0' and theta1' columns of A.

if nargin < 2, eq = 'up'; end
if nargin < 3, motor = false; end
Delta = p.I0*p.Jp - p.h^2;
mgl   = p.m1*p.g*p.l1;

switch eq
    case 'up'
        a23 = -p.h*mgl / Delta;      % = -m1^2*g*L0*l1^2 / Delta
        a43 =  p.I0*mgl / Delta;     % > 0  -> poles +-sqrt(a43): unstable
        b2  =  p.Jp / Delta;
        b4  = -p.h  / Delta;
    case 'down'
        a23 = -p.h*mgl / Delta;
        a43 = -p.I0*mgl / Delta;     % < 0  -> poles +-j*sqrt(-a43): oscillates
        b2  =  p.Jp / Delta;
        b4  =  p.h  / Delta;
    otherwise
        error('eq must be ''up'' or ''down''');
end

A = [0 1  0  0;
     0 0 a23 0;
     0 0  0  1;
     0 0 a43 0];
B = [0; b2; 0; b4];
A(:, 2) = A(:, 2) - B*p.b0;                          % arm bearing: first column of inv(M) = B
A(:, 4) = A(:, 4) - [0; b4; 0; p.I0/Delta]*p.b1;     % pendulum bearing: second column of inv(M)
if motor
    A(:, 2) = A(:, 2) - B*p.motor.b;     % back-EMF: tau = tau_cmd - b_m*theta0'
end
C = [1 0 0 0;
     0 0 1 0];
D = [0; 0];
end
