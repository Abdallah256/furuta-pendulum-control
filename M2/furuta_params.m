function p = furuta_params()
%FURUTA_PARAMS  Physical parameters of the Furuta (rotary inverted) pendulum.
%
%   *** THESE ARE PLACEHOLDER VALUES FOR A TYPICAL SMALL LAB RIG. ***
%   Replace them with the identified values of your own hardware. Every
%   other script/model in this folder reads its numbers from here, so this
%   is the only file that has to change.
%
%   Notation follows Figure 1 of the project description and the TA's
%   Sheet 2 - Q4 model:
%       theta0 : arm angle            (rad)
%       theta1 : pendulum angle, 0 = upright (rad)
%       tau    : motor torque on the arm (N.m)

% ---- arm -----------------------------------------------------------------
p.L0 = 0.15;          % arm length: motor axis -> pendulum pivot        [m]
p.J0 = 8.0e-4;        % inertia of arm + hub + rotor about motor axis   [kg.m^2]
p.b0 = 0;             % viscous friction at the arm joint               [N.m.s/rad]

% ---- pendulum ------------------------------------------------------------
p.m1 = 0.050;         % pendulum mass                                   [kg]
p.l1 = 0.10;          % pivot -> pendulum centre of mass                [m]
p.J1 = p.m1*(2*p.l1)^2/12;   % pendulum inertia about its OWN centre of
                             % mass (uniform rod of length 2*l1)        [kg.m^2]
p.b1 = 0;             % viscous friction at the pendulum joint          [N.m.s/rad]

% ---- environment / actuator ---------------------------------------------
p.g       = 9.81;     % gravity                                         [m/s^2]
p.tau_max = 0.20;     % actuator torque limit (saturation)              [N.m]

% ---- derived quantities used by the TA model ----------------------------
% I0 in the TA equations is the TOTAL inertia seen by the motor when the
% pendulum is upright: the arm itself plus the pendulum mass carried at
% the arm tip.
p.I0 = p.J0 + p.m1*p.L0^2;        % [kg.m^2]
p.Jp = p.J1 + p.m1*p.l1^2;        % pendulum inertia about its pivot
p.h  = p.m1*p.L0*p.l1;            % inertial coupling term m1*L0*l1
end
