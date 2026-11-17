%% Milestone 2 - Stability analysis and control (PID, pole placement, LQR)
%  Run section by section (Ctrl+Enter).

clear; close all; clc;
load_system('Furuta_ClosedLoop');   % load first: opening the model runs setup_workspace
p = params();
[A, B, C, D] = linear_model(p);
if ~isfolder('figures'), mkdir('figures'); end

%% 1) Stability of the open loop
open_loop_poles = eig(A)
% -> one pole at +11.4 rad/s (right half plane)  =>  UNSTABLE, must be controlled

%% 2) Controllability and observability
rank_controllability = rank(ctrb(A, B))   % 4 = full  -> we can place all poles
rank_observability   = rank(obsv(A, C))   % 4 = full  -> theta0, theta1 sensors are enough

%% 3) Design the three controllers (see controllers.m)
c = controllers(p);

fprintf('\nPID on theta1:   Kp = %.4f   Ki = %.4f   Kd = %.4f\n', c.pid.Kp, c.pid.Ki, c.pid.Kd);
fprintf('Pole placement:  K = [%s]\n', num2str(c.pp.K, '%9.4f'));
fprintf('LQR:             K = [%s]\n\n', num2str(c.lqr.K, '%9.4f'));

disp('Closed-loop poles:');
disp('PID (pendulum loop):');   damp(c.pid.poles(:))
disp('Pole placement:');        damp(eig(A - B*c.pp.K))
disp('LQR:');                   damp(eig(A - B*c.lqr.K))
% All poles in the left half plane -> all three closed loops are stable.
% Dominant poles have damping ~0.7 -> small overshoot, settling < 1 s.

%% 4) Simulate the three controllers on the Simscape model
%  Same test for all: pendulum released 10 deg from upright, torque limited to tau_max.
x0    = [0; 0; deg2rad(10); 0];
names = {'PID', 'Pole placement', 'LQR'};
ctrl  = [1, 2, 2];                         % 1 = PID block, 2 = u = -K*x block
gains = {c.lqr.K, c.pp.K, c.lqr.K};        % (K is not used when ctrl = 1)

for k = 1:3
    in  = Simulink.SimulationInput('Furuta_ClosedLoop');
    in  = in.setVariable('x0', x0).setVariable('ctrl', ctrl(k)).setVariable('K', gains{k});
    out = sim(in);
    res(k).t = out.tout;  res(k).x = out.x;  res(k).u = out.u;   %#ok<SAGROW>
end

%% 5) Plots
f = figure('Name', 'M2 comparison', 'Position', [100 100 800 700]); theme(f, 'light');
col = {'#0072BD', '#D95319', '#77AC30'};
for k = 1:3
    subplot(3,1,1); hold on; plot(res(k).t, rad2deg(res(k).x(:,3)), 'Color', col{k}, 'LineWidth', 1.5);
    subplot(3,1,2); hold on; plot(res(k).t, rad2deg(res(k).x(:,1)), 'Color', col{k}, 'LineWidth', 1.5);
    subplot(3,1,3); hold on; plot(res(k).t, res(k).u,               'Color', col{k}, 'LineWidth', 1.5);
end
subplot(3,1,1); grid on; ylabel('\theta_1 pendulum [deg]'); legend(names);
title('Pendulum released 10 deg from upright (Simscape model)');
subplot(3,1,2); grid on; ylabel('\theta_0 arm [deg]');
subplot(3,1,3); grid on; ylabel('\tau [N.m]'); xlabel('t [s]');
yline([-p.tau_max p.tau_max], 'k--', 'HandleVisibility', 'off');
drawnow; exportgraphics(f, fullfile('figures', 'M2_controller_comparison.png'), 'Resolution', 200);

%% 6) Performance table
for k = 1:3
    t = res(k).t;  th1 = res(k).x(:,3);
    i_out = find(abs(th1) > 0.02*abs(th1(1)), 1, 'last');       % last time outside 2% band
    Ts(k, 1)         = t(min(i_out + 1, numel(t)));              %#ok<SAGROW>
    SwingPast0(k, 1) = rad2deg(max(0, -min(th1)));              %#ok<SAGROW>
    MaxArm(k, 1)     = rad2deg(max(abs(res(k).x(:,1))));         %#ok<SAGROW>
    FinalArm(k, 1)   = rad2deg(res(k).x(end,1));                 %#ok<SAGROW>
    PeakTorque(k, 1) = max(abs(res(k).u));                       %#ok<SAGROW>
end
results = table(Ts, SwingPast0, MaxArm, FinalArm, PeakTorque, 'RowNames', names, ...
    'VariableNames', {'Settling_time_s', 'Pendulum_swing_past_0_deg', 'Max_arm_deg', ...
                      'Final_arm_deg', 'Peak_torque_Nm'})
writetable(results, fullfile('figures', 'M2_results.csv'), 'WriteRowNames', true);

% Settling time: pendulum stays within 2% of the initial 10 deg (0.2 deg).
% "Swing past 0": to bring the arm back, the pendulum must briefly lean the other
% way (the base has to get under it again) - this is normal, not a bad design.
% PID only looks at theta1, so it balances the pendulum but nothing brings the
% arm back: the arm ends at a different angle and keeps creeping slowly.
% Pole placement and LQR use all 4 states, so they also return the arm to 0.
