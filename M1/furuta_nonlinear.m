function dx = furuta_nonlinear(x, tau, p, tau_d)
%FURUTA_NONLINEAR  Nonlinear equations of motion of the Furuta pendulum.
%
%   dx = furuta_nonlinear(x, tau, p)
%   dx = furuta_nonlinear(x, tau, p, tau_d)
%
%   State (same ordering as the TA's state-space model):
%       x = [theta0; theta0_dot; theta1; theta1_dot],   theta1 = 0 upright
%   Inputs:
%       tau   = motor torque on the arm [N.m]
%       tau_d = (optional) disturbance torque applied directly at the
%               pendulum joint [N.m], default 0
%
%   Euler-Lagrange equations (derived and checked in M1_derive_model.m):
%
%   (I0 + Jp*sin^2(th1))*th0dd + h*cos(th1)*th1dd
%        - h*sin(th1)*th1d^2 + 2*Jp*sin(th1)*cos(th1)*th0d*th1d = tau - b0*th0d
%
%   h*cos(th1)*th0dd + Jp*th1dd
%        - Jp*sin(th1)*cos(th1)*th0d^2 - m1*g*l1*sin(th1)     = tau_d - b1*th1d
%
%   with I0 = J0 + m1*L0^2,  Jp = J1 + m1*l1^2,  h = m1*L0*l1.
%   Linearising about th1 = 0 gives exactly the TA model:
%       I0*th0dd + h*th1dd = tau
%       h*th0dd + Jp*th1dd - m1*g*l1*th1 = 0

if nargin < 4, tau_d = 0; end

th0d = x(2);  th1 = x(3);  th1d = x(4);
s = sin(th1); c = cos(th1);

M = [p.I0 + p.Jp*s^2,  p.h*c;
     p.h*c,            p.Jp ];

rhs = [tau   - p.b0*th0d + p.h*s*th1d^2 - 2*p.Jp*s*c*th0d*th1d;
       tau_d - p.b1*th1d + p.Jp*s*c*th0d^2 + p.m1*p.g*p.l1*s];

qdd = M\rhs;

dx = [th0d; qdd(1); th1d; qdd(2)];
end
