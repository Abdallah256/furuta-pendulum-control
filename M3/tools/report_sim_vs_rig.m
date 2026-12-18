%% report_sim_vs_rig  -  overlays for the report: rig recording vs the same test in Furuta_M3_Sim
%  Same controller, start from hanging at rest, START at t = 0. Run from the V5 folder.
%  Writes figures/report_sim_vs_rig.png, figures/report_push_pid.png and figures/report_sim_vs_rig.csv.
setup_workspace;  mdl = 'Furuta_M3_Sim';  load_system(mdl);
runs = {1, 'ESP32_ctrl1_20261218_144150', 'Cascade PID';      % 250 rpm motor (since 2026-12-18 14:03)
        2, 'ESP32_ctrl2_20261218_144435', 'Pole placement';
        3, 'ESP32_ctrl3_20261218_144902', 'LQR'};
Tw = 12;                                                       % seconds shown / compared after START
f = figure('Position', [40 40 1500 900], 'Color', 'w');  theme(f, 'light');  tl = tiledlayout(f, 3, 3, 'TileSpacing', 'compact');
T = table();
for k = 1:3
    e = from_start(load(fullfile('recordings', [runs{k,2} '.mat'])), Tw);
    o = sim(Simulink.SimulationInput(mdl).setVariable('ctrl', runs{k,1}) ...
            .setVariable('push', struct('amp', 0, 't0', 1e3, 'dur', 0.05)).setModelParameter('StopTime', num2str(Tw)));
    s = struct(); s.t = o.mode.time;  s.mode = round(squeeze(o.mode.signals.values));  s.u = squeeze(o.u.signals.values);
    s.th0 = interp1(o.x.time, o.x.signals.values(:,1), s.t);  s.th1 = wrapToPi(interp1(o.x.time, o.x.signals.values(:,3), s.t));
    nexttile(tl, k);     plot(e.t, rad2deg(e.th1), 'b', s.t, rad2deg(s.th1), 'r--', 'LineWidth', 1.1); grid on; ylim([-60 60]);
    title(runs{k,3}); if k == 1, ylabel('\theta_1 [deg]'); legend('rig', 'simulation', 'Location', 'southeast'); end
    nexttile(tl, k + 3); plot(e.t, rad2deg(e.th0), 'b', s.t, rad2deg(s.th0), 'r--', 'LineWidth', 1.1); grid on;
    if k == 1, ylabel('\theta_0 [deg]'); end
    nexttile(tl, k + 6); plot(e.t, e.u, 'b', s.t, s.u, 'r--', 'LineWidth', 0.8); grid on; ylim([-2.5 2.5]); xlabel('t from START [s]');
    if k == 1, ylabel('u = \tau_{cmd} [N\cdotm]'); end
    T = [T; metrics(e, "rig", runs{k,3}); metrics(s, "simulation", runs{k,3})]; %#ok<AGROW>
end
title(tl, 'Swing-up, catch and balance: rig (blue) vs Furuta\_M3\_Sim (red dashed)');
exportgraphics(f, fullfile('figures', 'report_sim_vs_rig.png'), 'Resolution', 120);  close(f);

% push on the PID: rig run 14:41 (a hand tap at ~140 s) vs a simulated 50 ms push sized to the same peak angle.
% The rig taps are short (the pendulum is back in ~0.5 s), so the simulated push lasts 50 ms, as in M3_hybrid.
e = from_start(load(fullfile('recordings', 'ESP32_ctrl1_20261218_144150.mat')), 150);
iP = find(e.t > 139 & abs(e.th1) > deg2rad(12), 1);  tPe = e.t(iP);       % rig tap seen at ~140.3 s from START
pkE = max(abs(e.th1(e.t >= tPe & e.t <= tPe + 0.5)));
amp = -0.010 * sign(e.th1(iP));     % 0.010 N·m gives the rig's 23 deg peak and is the largest the sim survives; negative push leans +
o = sim(Simulink.SimulationInput(mdl).setVariable('ctrl', 1) ...
        .setVariable('push', struct('amp', amp, 't0', 6, 'dur', 0.05)).setModelParameter('StopTime', '9'));
th1 = wrapToPi(o.x.signals.values(:,3));  ts = o.x.time;
us = interp1(o.u.time, squeeze(o.u.signals.values), ts);
we = e.t >= tPe - 0.5 & e.t <= tPe + 1.6;  wsim = ts >= 6 - 0.5 & ts <= 6 + 2;
iPs = find(ts >= 6 & abs(th1) > deg2rad(12), 1);  tPs = ts(iPs);            % align both on the 12 deg crossing
f = figure('Position', [40 40 1100 650], 'Color', 'w');  theme(f, 'light');  tl = tiledlayout(f, 2, 1);
nexttile; plot(e.t(we) - tPe, rad2deg(e.th1(we)), 'b.-', ts(wsim) - tPs, rad2deg(th1(wsim)), 'r--', 'LineWidth', 1.2);
grid on; ylabel('\theta_1 [deg]'); yline([-2 2], 'k:'); ylim([-30 30]); xlim([-0.5 1.6]);
legend('rig (hand tap)', sprintf('simulation (push %.3f N·m for 50 ms)', abs(amp)), 'Location', 'southeast');
nexttile; plot(e.t(we) - tPe, e.u(we), 'b.-', ts(wsim) - tPs, us(wsim), 'r--', 'LineWidth', 1.2);
grid on; ylabel('u = \tau_{cmd} [N\cdotm]'); xlabel('t from the 12° crossing [s]'); xlim([-0.5 1.6]);
title(tl, sprintf('PID push: rig (peak %.0f°) vs a simulated push of the same size', rad2deg(pkE)));
exportgraphics(f, fullfile('figures', 'report_push_pid.png'), 'Resolution', 120);  close(f);
ws = ts >= 6;  iOut = find(abs(th1(ws)) > deg2rad(2), 1, 'last');  t2 = ts(ws);
wr = e.t >= tPe & e.t <= tPe + 3;  tr = e.t(wr);  iOr = find(abs(e.th1(wr)) > deg2rad(2), 1, 'last');
fprintf('push: rig peak %.1f deg, back within 2 deg %.2f s, peak u %.2f | sim peak %.1f deg, back within 2 deg %.2f s, peak u %.2f (after the 12 deg crossing)\n', ...
        rad2deg(pkE), tr(iOr) - tPe, max(abs(e.u(wr & e.t <= tPe + 1))), rad2deg(max(abs(th1(ws)))), t2(iOut) - tPs, max(abs(us(ws & ts <= 8))));
writetable(T, fullfile('figures', 'report_sim_vs_rig.csv'));  disp(T)

function e = from_start(e, Tw)
m = double(e.mode(:));  i0 = find(m ~= 0, 1);  t = double(e.t(:)) - double(e.t(i0));
k = t >= 0 & t <= Tw;
e = struct('t', t(k), 'th0', double(e.th0(k)), 'th1', wrapToPi(double(e.th1(k))), 'u', double(e.u(k)), 'mode', m(k));
end

function m = metrics(r, source, name)
% catch time, arm swing before the catch, balance quality from 1 s after the catch to the end of the window
iC = find(r.mode == 2, 1);  tC = r.t(iC);  b = r.t > tC + 1 & r.mode == 2;
du = diff(interp1(r.t, r.u, (r.t(1):0.02:r.t(end))'));                    % torque change per 20 ms (chatter)
m = table(source, string(name), tC, rad2deg(max(abs(r.th0(1:iC)))), rad2deg(rms(r.th1(b))), rad2deg(max(abs(r.th1(b)))), ...
          rad2deg(min(r.th0(b))), rad2deg(max(r.th0(b))), rms(r.u(b)), 100*mean(abs(r.u(b)) >= 0.99*evalin('base','p.tau_max')), rms(du), ...
          'VariableNames', {'Source', 'Controller', 'Catch_s', 'Arm_swing_deg', 'th1_rms_deg', 'th1_max_deg', ...
                            'arm_min_deg', 'arm_max_deg', 'u_rms_Nm', 'Sat_pct', 'du20_rms_Nm'});
end
