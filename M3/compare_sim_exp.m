%% compare_sim_exp  -  simulation vs experiment (report: "Simulation vs experiment", section 4.7 metrics)
%  Uses the runs saved by furuta_dashboard (RECORD button) in recordings/.
%  For every run it simulates the SAME test in Furuta_M3_Sim.slx (same controller, start
%  from hanging, a push of the same size at the same time), overlays the two and compares
%  the metrics. Run one section at a time (Ctrl+Enter).
%
%  How to record a run on the rig (dashboard, Source = ESP32):
%    pendulum hanging at rest -> RECORD -> START -> wait until it balances ~3 s ->
%    one push on the pendulum -> wait ~3 s -> press RECORD again (= save).
%    Do it at least twice per controller (the description asks for repeated tests).

%% 1) Settings and the runs to compare
setup_workspace;
mdl = 'Furuta_M3_Sim';  load_system(mdl);
files = dir(fullfile('recordings', 'ESP32_*.mat'));   % hardware runs ('*.mat' = also simulated ones)
names = {'PID', 'Pole placement', 'LQR'};
fprintf('%d recordings found\n', numel(files));

%% 2) Simulate each run, overlay, metrics
T = table();
for i = 1:numel(files)
    e = load(fullfile(files(i).folder, files(i).name));
    e = from_start(e);                                 % t = 0 when START was pressed
    tP = push_time(e);                                 % when the push was seen (NaN: no push)

    % same test in simulation; the push torque on the rig is unknown, so it is sized
    % to give the same peak angle as on the rig (rescaled a few times: the torque limit
    % makes the response not quite proportional to the push)
    stopT = num2str(min(e.t(end), 30));
    pushSim = struct('amp', 0, 't0', 1e3, 'dur', 0.05);
    if ~isnan(tP), pushSim = struct('amp', 0.004, 't0', tP, 'dur', 0.05); end
    s = simulate(mdl, e.ctrl, pushSim, stopT);
    for it = 1:4 * ~isnan(tP)
        ps = push_time(s);
        if isnan(ps), pushSim.amp = pushSim.amp/2;            % too small to be seen: shouldn't happen
        else,         pushSim.amp = pushSim.amp * peak_after(e, tP) / peak_after(s, ps);
        end
        s = simulate(mdl, e.ctrl, pushSim, stopT);
    end

    [~, runName] = fileparts(files(i).name);
    T = [T; metrics(e, 'experiment', runName, names{e.ctrl}); ...
            metrics(s, 'simulation', runName, names{e.ctrl})];          %#ok<AGROW>
    plot_run(e, s, runName, names{e.ctrl});
end
T                                                                         %#ok<NOPTS>
writetable(T, fullfile('figures', 'sim_vs_exp.csv'));
% Read the table in pairs (experiment / simulation of the same run). Typical reasons for
% differences: friction (b0 = 0, b1 = 5e-5 estimated in the model), motor constants scaled from the 250 rpm
% datasheet, the L298N voltage drop (~1.5-2 V, the model assumes 12 V at the motor),
% encoder speed noise, the PWM dead zone near 0 V, the 20 ms dashboard sampling.

%% 3) Repeatability (each test at least twice per controller)
X = T(T.Source == "experiment", :);
if ~isempty(X)
    rep = groupsummary(X, 'Controller', {'mean', 'std'}, ...
                       {'Catch_s', 'Push_peak_deg', 'Recovery_s', 'IAE', 'Peak_u_Nm', 'RMS_u_Nm'})
    writetable(rep, fullfile('figures', 'repeatability.csv'));
end

% ================= local functions ========================================
function e = from_start(e)
% start the time at START (first sample out of IDLE); wrap theta1 to [-pi, pi)
i0 = find(e.mode ~= 0, 1);  if isempty(i0), i0 = 1; end
k = i0:numel(e.t);
e.t = e.t(k) - e.t(i0);  e.th0 = e.th0(k);  e.th1 = wrapToPi(e.th1(k));
e.u = e.u(k);  e.mode = round(e.mode(k));
end

function tP = push_time(r)
% first time, at least 1.5 s after the catch, that |theta1| > 3 deg while balancing
tP = NaN;
iC = find(r.mode == 2, 1);  if isempty(iC), return; end
i = find(r.t > r.t(iC) + 1.5 & r.mode == 2 & abs(r.th1) > deg2rad(3), 1);
if ~isempty(i), tP = r.t(i); end
end

function pk = peak_after(r, tP)
w = r.t >= tP & r.t <= tP + 1;
pk = max(abs(r.th1(w)));
end

function r = simulate(mdl, ctrl, push, stopT)
% Furuta_M3_Sim from hanging, START at t = 0; same fields as a recording
in = Simulink.SimulationInput(mdl).setVariable('ctrl', ctrl).setVariable('push', push) ...
        .setModelParameter('StopTime', stopT);
o = sim(in);
r.t = o.mode.time;  r.mode = round(squeeze(o.mode.signals.values));
r.u = squeeze(o.u.signals.values);
r.th0 = interp1(o.x.time, o.x.signals.values(:,1), r.t);
r.th1 = wrapToPi(interp1(o.x.time, o.x.signals.values(:,3), r.t));
r.ctrl = ctrl;
end

function m = metrics(r, source, run, ctrlName)
% swing-up and push-recovery metrics (section 4.7); push window = 3 s from the push
iC = find(r.mode == 2, 1);
tC = NaN;  armSwing = NaN;
if ~isempty(iC), tC = r.t(iC);  armSwing = rad2deg(max(abs(r.th0(1:iC)))); end
tP = push_time(r);
[pk, tpk, os, tr, ts, iae, ise, itae, upk, urms, sse1, sse0] = deal(NaN);
if ~isnan(tP)
    before = r.t > tP - 1 & r.t < tP - 0.1;                 % balancing just before the push
    sse1 = rad2deg(mean(r.th1(before)));  sse0 = rad2deg(mean(r.th0(before)));
    w = r.t >= tP & r.t <= tP + 3;
    t = r.t(w) - tP;  y = r.th1(w);  u = r.u(w);
    [pk, ip] = max(abs(y));  s0 = sign(y(ip));
    tpk = t(ip);
    other = -s0*y;  other(1:ip) = 0;  os = 100*max(max(other), 0)/pk;     % swing to the other side
    i10 = find(abs(y(ip:end)) <= 0.1*pk, 1);  if ~isempty(i10), tr = t(ip + i10 - 1) - tpk; end
    iOut = find(abs(y) > deg2rad(2), 1, 'last');  if ~isempty(iOut), ts = t(iOut); end
    iae = trapz(t, abs(y));  ise = trapz(t, y.^2);  itae = trapz(t, t.*abs(y));
    upk = max(abs(u));  urms = sqrt(trapz(t, u.^2)/t(end));
    pk = rad2deg(pk);
end
m = table(string(run), string(source), string(ctrlName), tC, armSwing, sse1, sse0, pk, tpk, os, tr, ts, ...
          iae, ise, itae, upk, urms, ...
          'VariableNames', {'Run', 'Source', 'Controller', 'Catch_s', 'Max_arm_swing_deg', ...
          'SSE_theta1_deg', 'SSE_theta0_deg', 'Push_peak_deg', 'Peak_time_s', 'Overshoot_pct', ...
          'Fall_time_s', 'Recovery_s', 'IAE', 'ISE', 'ITAE', 'Peak_u_Nm', 'RMS_u_Nm'});
% Fall_time: from the peak to 10 % of it.  Recovery: last time |theta1| > 2 deg after the push.
end

function plot_run(e, s, runName, ctrlName)
f = figure('Name', runName, 'Position', [80 60 1300 800]);  theme(f, 'light');
tl = tiledlayout(f, 3, 2, 'TileIndexing', 'columnmajor');
title(tl, sprintf('%s (%s): experiment vs simulation', runName, ctrlName), 'Interpreter', 'none');
both = @(ax, fe, fs) plot(ax, e.t, fe(e), 'b', s.t, fs(s), 'r--', 'LineWidth', 1.2);
ax = nexttile; both(ax, @(r) rad2deg(r.th1), @(r) rad2deg(r.th1)); grid on; ylabel('\theta_1 [deg]');
legend('experiment', 'simulation', 'Location', 'best');
ax = nexttile; both(ax, @(r) rad2deg(r.th0), @(r) rad2deg(r.th0)); grid on; ylabel('\theta_0 [deg]');
ax = nexttile; stairs(ax, e.t, e.mode, 'b', 'LineWidth', 1.2); hold on; stairs(ax, s.t, s.mode, 'r--', 'LineWidth', 1.2);
grid on; ylim([-0.5 3.5]); yticks(0:3); yticklabels({'IDLE', 'SWING_UP', 'BALANCE', 'SAFE'});
set(ax, 'TickLabelInterpreter', 'none'); xlabel('t from START [s]');
% push: each aligned on its own push detection
tPe = push_time(e);  tPs = push_time(s);
if ~isnan(tPe) && ~isnan(tPs)
    we = e.t >= tPe - 0.3 & e.t <= tPe + 3;  ws = s.t >= tPs - 0.3 & s.t <= tPs + 3;
    nexttile; plot(e.t(we) - tPe, rad2deg(e.th1(we)), 'b', s.t(ws) - tPs, rad2deg(s.th1(ws)), 'r--', 'LineWidth', 1.2);
    grid on; ylabel('\theta_1 [deg]'); title('push (aligned on the push)'); yline([-2 2], 'k:');
    nexttile; plot(e.t(we) - tPe, e.u(we), 'b', s.t(ws) - tPs, s.u(ws), 'r--', 'LineWidth', 1.2);
    grid on; ylabel('u = \tau_{cmd} [N\cdotm]'); xlabel('t from the push [s]');
end
for ax = findall(f, 'Type', 'axes').', ax.Toolbar.Visible = 'off'; end
drawnow; exportgraphics(f,fullfile('figures', ['simexp_' runName '.png']), 'Resolution', 150);
end
