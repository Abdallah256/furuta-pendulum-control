%% setup_workspace  -  Variables the Simulink models need.
%  Runs automatically when a model is opened (model PreLoadFcn).
%  Change x0 / ctrl here (or in the Command Window) and press Run.

p  = params();
c  = controllers(p);

x0 = [0; 0; deg2rad(10); 0];   % initial state [theta0; theta0'; theta1; theta1']
tau_in = 0;                    % open-loop model: constant motor torque [N.m]

ctrl = 3;                      % closed-loop model: 1 = PID, 2 = pole placement, 3 = LQR

% swing-up model (Furuta_SwingUp.slx)
x0_swing = [0; 0; deg2rad(179); 0];   % hanging, 1 deg off so the swing can start
sw = c.swing;                         % swing-up settings (controllers.m, section 4)
