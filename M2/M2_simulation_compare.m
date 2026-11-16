%% M2_simulation_compare  -  Nonlinear simulation and benchmarking of the 3 controllers
%  Milestone 2, Sections 4.3 (simulation results) and 4.7 (metrics).
%
%  Plant: full nonlinear model + actuator saturation (furuta_sim_closed_loop).
%  Test 1  initial condition : pendulum released 10 deg from upright
%  Test 2  disturbance       : torque pulse on the pendulum joint
%  Test 3  robustness        : Test 2 repeated with +/-20 % pendulum mass and
%                              length errors (controllers NOT re-designed)

clear; close all;
p = furuta_params();
c = furuta_controllers(p);
figDir = fullfile(fileparts(mfilename('fullpath')), 'figures');
if ~isfolder(figDir), mkdir(figDir); end

names = {'PID', 'Pole placement', 'LQR'};
ctrls = {c.pid, c.pp, c.lqr};
cols  = {[0.10 0.60 0.10], [0.00 0.30 0.85], [0.85 0.10 0.10]};
tEnd  = 4;

%% Test 1: initial condition ------------------------------------------------
x0 = [0; 0; deg2rad(10); 0];
for k = 1:3
    R1{k} = furuta_sim_closed_loop(p, ctrls{k}, x0, tEnd); %#ok<SAGROW>
    M1(k) = furuta_metrics(R1{k}, p, 0); %#ok<SAGROW>
end
plot_runs(R1, names, cols, p, 'Test 1: release from \theta_1 = 10 deg (nonlinear plant)');
furuta_savefig(gcf, fullfile(figDir, 'M2_test1_initial_condition.png'));

%% Test 2: disturbance pulse on the pendulum --------------------------------
% 0.02 N.m for 50 ms = angular impulse of 1e-3 N.m.s (a repeatable "tap").
dist = struct('t0', 0.5, 'dur', 0.05, 'amp', 0.02);
for k = 1:3
    R2{k} = furuta_sim_closed_loop(p, ctrls{k}, zeros(4, 1), tEnd, dist); %#ok<SAGROW>
    M2(k) = furuta_metrics(R2{k}, p, dist.t0); %#ok<SAGROW>
end
plot_runs(R2, names, cols, p, sprintf('Test 2: %.0f mN.m x %.0f ms torque pulse on the pendulum at t = %.1f s', ...
          1e3*dist.amp, 1e3*dist.dur, dist.t0));
furuta_savefig(gcf, fullfile(figDir, 'M2_test2_disturbance.png'));

%% Comparison tables --------------------------------------------------------
T1 = metrics_table(M1, names);   T2 = metrics_table(M2, names);
fprintf('\n===== Test 1: initial condition theta1(0) = 10 deg =====\n'); disp(T1);
fprintf('\n===== Test 2: disturbance pulse (times measured from the pulse) =====\n'); disp(T2);
writetable(T1, fullfile(figDir, 'M2_metrics_test1.csv'), 'WriteRowNames', true);
writetable(T2, fullfile(figDir, 'M2_metrics_test2.csv'), 'WriteRowNames', true);

%% Test 3: robustness to parameter error ------------------------------------
% The plant is perturbed, the controller gains stay at their nominal values.
cases = {'nominal', [1 1]; 'm1 +20 %', [1.2 1]; 'm1 -20 %', [0.8 1]; ...
         'l1 +20 %', [1 1.2]; 'l1 -20 %', [1 0.8]; 'both +20 %', [1.2 1.2]; 'both -20 %', [0.8 0.8]};
fprintf('\n===== Test 3: disturbance test with plant parameter errors =====\n');
fprintf('%-10s | %-16s | %8s %9s %9s %8s | %s\n', 'case', 'controller', 'ts [s]', 'peak[deg]', 'IAE', 'uPeak', 'stable');
f3 = figure('Name', 'Robustness', 'Color', 'w', 'Position', [100 80 1000 420]);
for k = 1:3
    subplot(1, 3, k); hold on; grid on;
    for j = 1:size(cases, 1)
        pp = perturb(p, cases{j, 2}(1), cases{j, 2}(2));
        r  = furuta_sim_closed_loop(pp, ctrls{k}, zeros(4, 1), tEnd, dist);
        m  = furuta_metrics(r, pp, dist.t0);
        ok = max(abs(r.x(:, 3))) < pi/2 && abs(r.x(end, 3)) < deg2rad(0.5);
        fprintf('%-10s | %-16s | %8.3f %9.2f %9.4f %8.3f | %s\n', cases{j, 1}, names{k}, ...
                m.tSettle, m.peakDev_deg, m.IAE, m.uPeak, mat2str(ok));
        plot(r.t, rad2deg(r.x(:, 3)), 'LineWidth', 1.1, 'DisplayName', cases{j, 1});
    end
    title(names{k}); xlabel('t [s]'); ylabel('\theta_1 [deg]'); xlim([0.4 2.5]);
    if k == 3, legend('Location', 'northeast'); end
end
sgtitle('Test 3: disturbance rejection with \pm20 % errors in m_1 and l_1 (nominal gains)');
furuta_savefig(f3, fullfile(figDir, 'M2_test3_robustness.png'));

%% Linear vs nonlinear closed loop (design-model validity) -------------------
[A, B] = furuta_linear(p);
f4 = figure('Name', 'Linear vs nonlinear closed loop', 'Color', 'w', 'Position', [120 100 900 380]);
lab = {'Pole placement', 'LQR'}; kk = [2 3];
for i = 1:2
    K = ctrls{kk(i)}.K;
    [tl, xl] = ode45(@(t, x) (A - B*K)*x, [0 tEnd], x0, odeset('RelTol', 1e-8, 'AbsTol', 1e-10));
    subplot(1, 2, i); hold on; grid on;
    plot(R1{kk(i)}.t, rad2deg(R1{kk(i)}.x(:, [1 3])), 'LineWidth', 1.4);
    set(gca, 'ColorOrderIndex', 1);
    plot(tl, rad2deg(xl(:, [1 3])), '--', 'LineWidth', 1.4);
    title([lab{i} ': nonlinear (solid) vs linear model (dashed)']);
    xlabel('t [s]'); ylabel('angle [deg]'); legend('\theta_0', '\theta_1'); xlim([0 2.5]);
end
furuta_savefig(f4, fullfile(figDir, 'M2_linear_vs_nonlinear_closedloop.png'));

% ================= local functions ========================================
function pp = perturb(p, km, kl)
% Scale pendulum mass and COM distance of the PLANT; recompute what depends on them.
pp = p;
pp.m1 = km*p.m1;  pp.l1 = kl*p.l1;
pp.J1 = pp.m1*(2*pp.l1)^2/12;
pp.I0 = pp.J0 + pp.m1*pp.L0^2;
pp.Jp = pp.J1 + pp.m1*pp.l1^2;
pp.h  = pp.m1*pp.L0*pp.l1;
end

function T = metrics_table(M, names)
T = struct2table(M);
T.Properties.RowNames = names;
T = T(:, {'tSettle', 'tRise', 'tPeak', 'peakDev_deg', 'overshoot_pct', 'ess_th1_deg', 'ess_th0_deg', ...
          'IAE', 'ISE', 'ITAE', 'uPeak', 'uRMS', 'satPct', 'th0Peak_deg'});
end

function plot_runs(R, names, cols, p, ttl)
figure('Name', ttl, 'Color', 'w', 'Position', [80 60 820 720]);
ax(1) = subplot(3, 1, 1); hold on; grid on; ylabel('\theta_1 (pendulum) [deg]'); title(ttl);
ax(2) = subplot(3, 1, 2); hold on; grid on; ylabel('\theta_0 (arm) [deg]');
ax(3) = subplot(3, 1, 3); hold on; grid on; ylabel('\tau (motor) [N.m]'); xlabel('t [s]');
for k = 1:numel(R)
    plot(ax(1), R{k}.t, rad2deg(R{k}.x(:, 3)), 'Color', cols{k}, 'LineWidth', 1.5);
    plot(ax(2), R{k}.t, rad2deg(R{k}.x(:, 1)), 'Color', cols{k}, 'LineWidth', 1.5);
    plot(ax(3), R{k}.t, R{k}.u, 'Color', cols{k}, 'LineWidth', 1.5);
end
yline(ax(3), [-p.tau_max p.tau_max], 'k--');
legend(ax(1), names, 'Location', 'northeast');
linkaxes(ax, 'x'); xlim(ax(1), [0 3]);
end
