%% M3_hybrid  -  Milestone 3 in simulation: Stateflow swing-up + balance, push, safety
%  Runs Furuta_M3_Sim.slx (the same controller block that goes on the ESP32, the
%  GA25-370 motor as measured on the rig, the CAD Simscape plant, encoders with whole counts).
%  Run one section at a time (Ctrl+Enter). Figures and tables go to figures/.

%% 1) Settings
setup_workspace;
mdl = 'Furuta_M3_Sim';
load_system(mdl);
names = {'PID', 'Pole placement', 'LQR'};
modeNames = {'IDLE', 'SWING_UP', 'BALANCE', 'SAFE'};
fprintf('Supervisor: catch when |theta1| < %.0f deg and |theta1''| < %.0f rad/s, release past %.0f deg,\n', ...
        rad2deg(sup.catch_angle), sup.catch_rate, rad2deg(sup.release_angle));
fprintf('            SAFE on e-stop or |theta0| > %.0f deg.  Controller sample time %.0f ms.\n', ...
        rad2deg(sup.arm_limit), 1000*hw.Ts);

%% 2) Swing-up from hanging at rest, catch, balance, then a push at t = 8 s
pushTest = struct('amp', 0.005, 't0', 8, 'dur', 0.05);   % 0.005 N.m for 50 ms on the pendulum
% = a speed kick push*dur/Jp = 3.2 rad/s. (Was 6 rad/s, as in V3; with the measured motor
%  the arm is >100x heavier; LQR loses the pendulum after 3.8 rad/s, PP and LQR after 4.8.)
R = table();  clear r
for k = 1:3
    in = Simulink.SimulationInput(mdl).setVariable('ctrl', k).setVariable('push', pushTest) ...
            .setModelParameter('StopTime', '12');
    r(k) = run_case(sim(in));                                                   %#ok<SAGROW>
    R = [R; metrics(r(k), pushTest, p)];                                       %#ok<AGROW>
end
R.Properties.RowNames = names
writetable(R, fullfile('figures', 'M3_results.csv'), 'WriteRowNames', true);

f = figure('Name', 'M3 swing-up', 'Position', [100 50 900 900]); theme(f, 'light');
for k = 3:-1:1
    plot_case(r(k), k, names{k});
end
subplot(4,1,1); legend(names{3:-1:1}, 'Location', 'southeast');
save_figure(f, 'M3_swingup_push.png');

%% 3) Safety: e-stop while balancing (LQR)
% Run 6 s, "press" the e-stop, continue 3 s from the same state (operating point).
in = Simulink.SimulationInput(mdl).setVariable('ctrl', 3).setModelParameter( ...
        'StopTime', '6', 'SaveFinalState', 'on', 'SaveOperatingPoint', 'on', 'FinalStateName', 'op');
o1 = sim(in);
in = Simulink.SimulationInput(mdl).setVariable('ctrl', 3).setVariable('cmd_estop', 1) ...
        .setInitialState(o1.op).setModelParameter('StopTime', '9');
o2 = sim(in);
e1 = run_case(o1);  e2 = run_case(o2);
mAfter = e2.mode(e2.tm > 6.01);  uAfter = e2.u(e2.tm > 6.01);
fprintf('E-stop at 6 s: mode %s -> %s, |u| after = %.3g N.m\n', modeNames{e1.mode(end)+1}, ...
        modeNames{mAfter(1)+1}, max(abs(uAfter)));
assert(all(mAfter == 3) && all(uAfter == 0), 'e-stop did not switch the motor off');

% Soft limit: the arm swings up to ~90-130 deg during swing-up (simulation and rig). Test the fallback with the
% limit set to 30 deg: the supervisor must switch to SAFE (motor off) by itself.
supTest = sup;  supTest.arm_limit = deg2rad(30);
in = Simulink.SimulationInput(mdl).setVariable('ctrl', 3).setVariable('sup', supTest) ...
        .setModelParameter('StopTime', '4');
s1 = run_case(sim(in));
iSafe = find(s1.mode == 3, 1);
assert(~isempty(iSafe), 'soft limit did not switch to SAFE');
fprintf('Soft limit test (30 deg): SAFE at t = %.2f s, arm %.0f deg\n', s1.tm(iSafe), ...
        rad2deg(interp1(s1.t, s1.x(:,1), s1.tm(iSafe))));

f = figure('Name', 'M3 safety', 'Position', [150 80 900 600]); theme(f, 'light');
tE = [e1.tm; e2.tm];  uE = [e1.u; e2.u];  mE = [e1.mode; e2.mode];
tx = [e1.t; e2.t];   th1 = rad2deg(wrapToPi([e1.x(:,3); e2.x(:,3)]));
subplot(3,1,1); plot(tx, th1, 'LineWidth', 1.5); grid on; ylabel('\theta_1 [deg]'); xline(6, 'r--', 'E-STOP');
title('E-stop while balancing (LQR): SAFE state, motor off, pendulum falls');
subplot(3,1,2); plot(tE, uE, 'LineWidth', 1.2); grid on; ylabel('u [N\cdotm]'); xline(6, 'r--');
subplot(3,1,3); stairs(tE, mE, 'LineWidth', 1.5); grid on; ylim([-0.5 3.5]); xline(6, 'r--');
yticks(0:3); yticklabels(modeNames); xlabel('t [s]'); set(gca, 'TickLabelInterpreter', 'none');
save_figure(f, 'M3_estop.png');

% ================= local functions ========================================
function r = run_case(o)
% pull the logs out of a simulation output
r.t  = o.x.time;     r.x  = o.x.signals.values;
r.tm = o.mode.time;  r.mode = squeeze(o.mode.signals.values);
r.u  = squeeze(o.u.signals.values);
r.V  = squeeze(o.V.signals.values);
end

function T = metrics(r, push, p)
% swing-up and push-recovery numbers for one run
th1 = rad2deg(wrapToPi(r.x(:,3)));  th0 = rad2deg(r.x(:,1));
iC = find(r.mode == 2, 1);
tCatch = NaN;  if ~isempty(iC), tCatch = r.tm(iC); end
aft = r.t > push.t0;
peak = max(abs(th1(aft)));
% recovery time: last time |theta1| is outside 2 deg after the push (still balancing)
out2 = r.t(aft & abs(th1) > 2);
tRec = NaN;  if ~isempty(out2) && r.mode(end) == 2, tRec = out2(end) - push.t0; end
ip = r.tm > push.t0;
T = table(tCatch, sum(diff(r.mode) ~= 0), max(abs(th0(r.t < push.t0))), r.mode(end) == 2, ...
          peak, tRec, max(abs(r.u(ip))), sum(abs(r.u(ip)))*p.hw.Ts, max(abs(r.V)), ...
          'VariableNames', {'Catch_s', 'Mode_changes', 'Max_arm_deg', 'Balancing_at_end', ...
          'Push_peak_th1_deg', 'Push_recovery_s', 'Push_peak_u_Nm', 'Push_effort_Nms', 'Peak_V'});
end

function plot_case(r, k, name)
col = lines(3);
subplot(4,1,1); hold on; grid on;
plot(r.t, rad2deg(wrapToPi(r.x(:,3))), 'Color', col(k,:), 'LineWidth', 1.3); ylabel('\theta_1 [deg]');
title('Swing-up from hanging, catch, balance, push at 8 s');
subplot(4,1,2); hold on; grid on;
plot(r.t, rad2deg(r.x(:,1)), 'Color', col(k,:), 'LineWidth', 1.3); ylabel('\theta_0 [deg]');
yline([-180 180], 'r:', 'soft limit');
subplot(4,1,3); hold on; grid on;
plot(r.tm, r.u, 'Color', col(k,:)); ylabel('u [N\cdotm]');
subplot(4,1,4); hold on; grid on;
stairs(r.tm, r.mode, 'Color', col(k,:), 'LineWidth', 1.5); ylim([-0.5 3.5]);
yticks(0:3); yticklabels({'IDLE', 'SWING_UP', 'BALANCE', 'SAFE'}); xlabel('t [s]');
set(gca, 'TickLabelInterpreter', 'none');
end

function save_figure(f, name)
drawnow; exportgraphics(f, fullfile('figures', name), 'Resolution', 200);
end
