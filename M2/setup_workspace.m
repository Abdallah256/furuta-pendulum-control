%% setup_workspace  -  Variables the two Simulink models need.
%  Runs automatically when a model is opened (model PreLoadFcn).
%  Change x0 / ctrl / K here (or in the Command Window) and press Run.

p  = params();
c  = controllers(p);

x0 = [0; 0; deg2rad(10); 0];   % initial state [theta0; theta0'; theta1; theta1']
tau_in = 0;                    % open-loop model: constant motor torque [N.m]

ctrl = 2;                      % closed-loop model: 1 = PID, 2 = state feedback u = -K*x
K = c.lqr.K;                   % state-feedback gain: c.pp.K or c.lqr.K
