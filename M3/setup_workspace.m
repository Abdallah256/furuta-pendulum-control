%% setup_workspace  -  Variables the Simulink models need.
%  Runs automatically when a model is opened (model PreLoadFcn).
%  Change x0 / ctrl here (or in the Command Window) and press Run.

p  = params();
c  = controllers(p);

x0 = [0; 0; deg2rad(10); 0];   % initial state [theta0; theta0'; theta1; theta1']
tau_in = 0;                    % open-loop model: constant motor torque [N.m]

ctrl = 3;                      % closed-loop model: 1 = PID, 2 = pole placement, 3 = LQR


% Milestone 3 (Furuta_M3_Sim.slx, Furuta_M3_HIL.slx, furuta_dashboard.m)
sup = c.sup;                          % Stateflow supervisor settings (controllers.m, section 5)
hw  = p.hw;                           % sample time, encoders, speed filter (params.m, section 5)
x0_m3 = [0; 0; pi; 0];                % starts hanging at rest, like the real rig at power-on
cmd_start = 1;                        % operator commands (the dashboard changes them while running)
cmd_estop = 0;
push = struct('amp', 0, 't0', 6, 'dur', 0.05);   % push on the pendulum [N.m] (0 = none)
