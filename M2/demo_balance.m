%  Run ONE section at a time: click in the section, then press Ctrl+Enter.
%  Each run is the same as pressing Run in Furuta_ClosedLoop.slx: the 3D view
%  (Multibody Explorer) opens and plays in real time, then a plot of the run appears.
%  Same model, same motor, same start for all three: only "ctrl" changes.
%  Each run lasts sim_time seconds (10 s), starting start_deg (20 deg) from upright.

%% 0) Open the closed-loop model (this also loads p, c, x0, ctrl)
open_system('Furuta_ClosedLoop');
set_param('Furuta_ClosedLoop', 'EnablePacing', 'on', 'PacingRate', 1);  % real time (0.5 = slow motion)
start_deg = 20;                          % pendulum released this far from upright [deg]
                                         % (all three catch it up to 25 deg; at 26 the 0.2 N.m limit is too small)
sim_time  = 10;                          % length of each run [s]
x0 = [0; 0; deg2rad(start_deg); 0];
set_param('Furuta_ClosedLoop', 'StopTime', num2str(sim_time));

%% 1) PID on theta1: balances the pendulum, but the arm drifts away
ctrl = 1;
out  = run_model('Furuta_ClosedLoop');
show_run(out, 'PID on \theta_1');

%% 2) Pole placement: balances AND brings the arm back to 0
ctrl = 2;
out  = run_model('Furuta_ClosedLoop');
show_run(out, 'Pole placement');

%% 3) LQR: balances AND brings the arm back, with the best margins
ctrl = 3;
out  = run_model('Furuta_ClosedLoop');
show_run(out, 'LQR');

%% 4) (optional) Tap the balanced pendulum instead of a release
%  A tap = an impulse of 1e-4 N.m.s on the pendulum: it starts upright but moving.
dq   = [p.I0 p.h; p.h p.Jp] \ [0; 1e-4];
x0   = [0; dq(1); 0; dq(2)];
ctrl = 3;                          % try 1, 2 or 3
out  = run_model('Furuta_ClosedLoop');
show_run(out, 'Tap on the pendulum');
x0   = [0; 0; deg2rad(start_deg); 0];   % back to the normal start

%% ---------------------------------------------------------------------------
function out = run_model(mdl)
% Same as pressing Run: start the model, wait until it stops, return its output
set_param(mdl, 'SimulationCommand', 'start');
while ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
    pause(0.2);
end
out = evalin('base', 'out');
end

function show_run(out, name)
% Pendulum angle, arm angle and motor torque of one run
f = figure('Name', name);  theme(f, 'light');
subplot(3,1,1); plot(out.tout, rad2deg(out.x(:,3)), 'LineWidth', 1.5); grid on;
ylabel('\theta_1 pendulum [deg]');  title(name);
subplot(3,1,2); plot(out.tout, rad2deg(out.x(:,1)), 'LineWidth', 1.5); grid on;
ylabel('\theta_0 arm [deg]');
subplot(3,1,3); plot(out.tout, out.u, 'LineWidth', 1.5); grid on;
ylabel('motor \tau [N.m]');  xlabel('t [s]');
fprintf('%s: pendulum ends at %.2f deg (0 = upright), arm ends at %.1f deg\n', ...
        strrep(name, '\theta_1', 'theta1'), rad2deg(out.x(end,3)), rad2deg(out.x(end,1)));
end
