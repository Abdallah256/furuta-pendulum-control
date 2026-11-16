%% M2_simulink_validation  -  The three controllers on the Simscape Multibody plant
%  Milestone 2: runs Furuta_M2_ClosedLoop.slx with ctrlSel = 1 (PID),
%  2 (pole placement), 3 (LQR) for the same two tests as
%  M2_simulation_compare.m and checks that Simulink/Simscape reproduces the
%  script-based nonlinear simulation.

clear; close all;
here   = fileparts(mfilename('fullpath'));
figDir = fullfile(here, 'figures');
if ~isfolder(figDir), mkdir(figDir); end
mdl = 'Furuta_M2_ClosedLoop';
if ~isfile(fullfile(here, [mdl '.slx'])), build_furuta_models(); end
load_system(mdl);

p = furuta_params();
c = furuta_controllers(p);
names = {'PID', 'Pole placement', 'LQR'};
ctrls = {c.pid, c.pp, c.lqr};
cols  = {[0.10 0.60 0.10], [0.00 0.30 0.85], [0.85 0.10 0.10]};
tEnd  = 4;

tests = {'Test 1: release from 10 deg', [0;0;deg2rad(10);0], struct('amp', 0,    't0', 0.5, 'dur', 0.05);
         'Test 2: disturbance pulse',   [0;0;0;0],            struct('amp', 0.02, 't0', 0.5, 'dur', 0.05)};

fprintf('%-30s %-16s %22s\n', 'test', 'controller', 'max |Simscape - script|');
for j = 1:size(tests, 1)
    [tname, xinit, dpulse] = tests{j, :};
    f = figure('Name', tname, 'Color', 'w', 'Position', [80 + 40*j, 60, 820, 720]);
    ax(1) = subplot(3, 1, 1); hold on; grid on; ylabel('\theta_1 [deg]');
    title([tname ' - Simscape Multibody plant (solid) vs script simulation (dotted)']);
    ax(2) = subplot(3, 1, 2); hold on; grid on; ylabel('\theta_0 [deg]');
    ax(3) = subplot(3, 1, 3); hold on; grid on; ylabel('\tau [N.m]'); xlabel('t [s]');
    for k = 1:3
        in = Simulink.SimulationInput(mdl);
        in = in.setVariable('x0', xinit).setVariable('dist', dpulse).setVariable('ctrlSel', k);
        in = in.setVariable('p', p).setVariable('c', c);
        in = in.setModelParameter('StopTime', num2str(tEnd));
        out = sim(in);
        t = out.x_cl.Time;  x = out.x_cl.Data;  u = squeeze(out.u_cl.Data);
        if ndims(x) == 3, x = squeeze(x).'; end

        if dpulse.amp == 0, dd = []; else, dd = dpulse; end
        r = furuta_sim_closed_loop(p, ctrls{k}, xinit, tEnd, dd);
        [tu, iu] = unique(t);
        err = max(abs(x(iu, [1 3]) - interp1(r.t, r.x(:, [1 3]), tu, 'pchip')), [], 'all');
        fprintf('%-30s %-16s %18.2e rad\n', tname, names{k}, err);
        assert(err < 1e-3, 'Simulink and script simulations disagree (%s, %s)', tname, names{k});

        plot(ax(1), t, rad2deg(x(:, 3)), 'Color', cols{k}, 'LineWidth', 1.6, 'DisplayName', names{k});
        plot(ax(1), r.t, rad2deg(r.x(:, 3)), 'k:', 'LineWidth', 1.0, 'HandleVisibility', 'off');
        plot(ax(2), t, rad2deg(x(:, 1)), 'Color', cols{k}, 'LineWidth', 1.6);
        plot(ax(2), r.t, rad2deg(r.x(:, 1)), 'k:', 'LineWidth', 1.0);
        plot(ax(3), t, u, 'Color', cols{k}, 'LineWidth', 1.6);
    end
    legend(ax(1), 'Location', 'northeast'); linkaxes(ax, 'x'); xlim(ax(1), [0 3]);
    furuta_savefig(f, fullfile(figDir, sprintf('M2_simulink_test%d.png', j)));
end
fprintf('\nSimulink/Simscape closed-loop results match the script simulations.\n');
