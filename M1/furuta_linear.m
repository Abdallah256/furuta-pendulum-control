function [A, B, C, D] = furuta_linear(p, equilibrium)
%FURUTA_LINEAR  Linearised state-space model of the Furuta pendulum.
%
%   [A,B,C,D] = furuta_linear(p)          upright equilibrium (TA model)
%   [A,B,C,D] = furuta_linear(p,'down')   hanging equilibrium
%
%   State  x = [theta0; theta0_dot; theta1; theta1_dot]
%   Input  u = tau
%   Output y = [theta0; theta1]
%
%   For 'up',   theta1 is measured from the upright position.
%   For 'down', theta1 is the deviation from the hanging position
%               (i.e. theta1_down = theta1 - pi).
%
%   Linearised equations ( c = +1 upright, c = -1 hanging ):
%       I0*th0dd + c*h*th1dd + b0*th0d                 = tau
%       c*h*th0dd + Jp*th1dd + b1*th1d - c*m1*g*l1*th1 = 0
%   With b0 = b1 = 0 and c = +1 this is the TA's Sheet 2 - Q4 model.

if nargin < 2, equilibrium = 'up'; end
switch lower(equilibrium)
    case 'up',   c = +1;
    case 'down', c = -1;
    otherwise,   error('equilibrium must be ''up'' or ''down''.');
end

M  = [p.I0, c*p.h; c*p.h, p.Jp];          % mass matrix
Dm = diag([p.b0, p.b1]);                  % damping matrix
K  = [0 0; 0, -c*p.m1*p.g*p.l1];          % stiffness matrix

MK = M\K;  MD = M\Dm;  MB = M\[1; 0];

A = [0         1         0         0;
    -MK(1,1)  -MD(1,1)  -MK(1,2)  -MD(1,2);
     0         0         0         1;
    -MK(2,1)  -MD(2,1)  -MK(2,2)  -MD(2,2)];
B = [0; MB(1); 0; MB(2)];
C = [1 0 0 0; 0 0 1 0];
D = [0; 0];
end
