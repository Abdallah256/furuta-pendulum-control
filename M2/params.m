function p = params()
%PARAMS  Physical parameters of the Furuta pendulum.
%   PLACEHOLDER VALUES - replace them with the measured values of our rig.
%
%   theta0 = arm angle, theta1 = pendulum angle (0 = upright), tau = motor torque

p.L0 = 0.15;               % arm length (motor axis -> pendulum pivot)   [m]
p.J0 = 8.0e-4;             % arm inertia about the motor axis            [kg.m^2]
p.m1 = 0.050;              % pendulum mass                               [kg]
p.l1 = 0.10;               % pivot -> pendulum centre of mass            [m]
p.J1 = p.m1*(2*p.l1)^2/12; % pendulum inertia about its centre of mass   [kg.m^2]
p.g  = 9.81;               % gravity                                     [m/s^2]
p.tau_max = 0.20;          % maximum motor torque                        [N.m]

% short names used in the TA model
p.I0 = p.J0 + p.m1*p.L0^2;   % total inertia about the motor axis
p.Jp = p.J1 + p.m1*p.l1^2;   % pendulum inertia about its pivot
p.h  = p.m1*p.L0*p.l1;       % coupling term m1*L0*l1
end
