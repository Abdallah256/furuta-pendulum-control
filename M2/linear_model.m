function [A, B, C, D] = linear_model(p)
%LINEAR_MODEL  TA state-space model of the Furuta pendulum (upright position).
%
%   x = [theta0; theta0_dot; theta1; theta1_dot],  u = tau,  y = [theta0; theta1]
%
%   TA equations of motion (linearised about theta1 = 0):
%       I0*theta0'' + h*theta1''             = tau
%       h *theta0'' + Jp*theta1'' - m1*g*l1*theta1 = 0
%
%   In matrix form  [I0 h; h Jp] * [theta0''; theta1''] = [tau; m1*g*l1*theta1]
%   so we just multiply by the inverse of the 2x2 matrix (determinant Delta):

Delta = p.I0*p.Jp - p.h^2;

a23 = -p.h*p.m1*p.g*p.l1 / Delta;   % = -m1^2*g*L0*l1^2 / Delta
a43 =  p.I0*p.m1*p.g*p.l1 / Delta;
b2  =  p.Jp / Delta;
b4  = -p.h  / Delta;

A = [0 1  0  0;
     0 0 a23 0;
     0 0  0  1;
     0 0 a43 0];
B = [0; b2; 0; b4];
C = [1 0 0 0;
     0 0 1 0];
D = [0; 0];
end
