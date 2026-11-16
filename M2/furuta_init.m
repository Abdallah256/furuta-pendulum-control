%% furuta_init  -  Workspace variables used by the Simulink / Simscape models
%  Runs automatically when Furuta_M1_OpenLoop.slx or Furuta_M2_ClosedLoop.slx
%  is opened (model PreLoadFcn). Run it again after editing furuta_params.m.

p = furuta_params();              % physical parameters
c = furuta_controllers(p);        % PID / pole placement / LQR gains

% initial state [theta0; theta0_dot; theta1; theta1_dot]  (theta1 = 0 upright)
x0 = [0; 0; deg2rad(10); 0];

% parameter vector for the "Nonlinear EOM" MATLAB Function block
pv = [p.I0, p.Jp, p.h, p.m1*p.g*p.l1, p.b0, p.b1];

% linear model used by the open-loop model (TA model about upright)
[lin.A, lin.B] = furuta_linear(p, 'up');
lin.offset = [0; 0; 0; 0];        % equilibrium the linear model is built around
lin.x0     = x0 - lin.offset;     % linear model works with deviations

% open-loop test input: motor torque pulse
tauPulse = struct('amp', 0, 't0', 0.5, 'dur', 0.1);

% closed-loop test: torque pulse on the pendulum joint, controller selector
dist    = struct('amp', 0.02, 't0', 0.5, 'dur', 0.05);
ctrlSel = 3;                      % 1 = PID, 2 = pole placement, 3 = LQR
