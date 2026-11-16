%% M1_open_loop_validation  -  Open-loop dynamic validation of the plant models
%  Milestone 1 (Phase 1): Simscape Multibody model + analytical model and a
%  check that they are consistent (Section 4.1).
%
%  Furuta_M1_OpenLoop.slx runs three plants with the same input:
%     1) Simscape Multibody model          (built from bodies and joints)
%     2) nonlinear Euler-Lagrange model    (furuta_nonlinear.m equations)
%     3) linear state-space model          (TA model, furuta_linear.m)
%
%  Tests
%     A  small free swing about the hanging position      (5 deg)
%     B  large free swing about the hanging position      (60 deg)
%     C  fall from 1 deg off the upright position
%     D  motor torque pulse, pendulum initially hanging at rest

clear; close all;
here   = fileparts(mfilename('fullpath'));
figDir = fullfile(here, 'figures');
if ~isfolder(figDir), mkdir(figDir); end
mdl = 'Furuta_M1_OpenLoop';
if ~isfile(fullfile(here, [mdl '.slx'])), build_furuta_models(); end
load_system(mdl);                       % (runs furuta_init)

p = furuta_params();
[Au, Bu] = furuta_linear(p, 'up');
[Ad, Bd] = furuta_linear(p, 'down');
wn = sqrt(p.I0*p.m1*p.g*p.l1/(p.I0*p.Jp - p.h^2));     % linear frequency [rad/s]

noPulse = struct('amp', 0, 't0', 0.5, 'dur', 0.1);
T = {  % name, x0, equilibrium of linear model, torque pulse, stop time
 'A: 5 deg free swing about hanging',  [0;0;pi-deg2rad(5);0],  'down', noPulse, 4;
 'B: 60 deg free swing about hanging', [0;0;pi-deg2rad(60);0], 'down', noPulse, 4;
 'C: fall from 1 deg off upright',     [0;0;deg2rad(1);0],     'up',   noPulse, 0.35;
 'D: torque pulse 20 mN.m x 0.1 s, hanging at rest', [0;0;pi;0], 'down', ...
        struct('amp', 0.02, 't0', 0.5, 'dur', 0.1), 4};

fprintf('%-52s %14s %14s %14s\n', 'test', 'Simscape-EOM', 'EOM-ode45', 'linear-EOM');
fprintf('%-52s %14s %14s %14s\n', '', 'max err [rad]', 'max err [rad]', 'max th1 err');
for k = 1:size(T, 1)
    [name, xinit, eq, pulse, tStop] = T{k, :};
    if strcmp(eq, 'up'), lin = struct('A', Au, 'B', Bu, 'offset', [0;0;0;0]);
    else,                lin = struct('A', Ad, 'B', Bd, 'offset', [0;0;pi;0]);
    end
    lin.x0 = xinit - lin.offset;

    in = Simulink.SimulationInput(mdl);
    in = in.setVariable('x0', xinit).setVariable('lin', lin).setVariable('tauPulse', pulse);
    in = in.setModelParameter('StopTime', num2str(tStop));
    out = sim(in);

    t  = out.x_simscape.Time;
    xs = tsdata(out.x_simscape);  xn = tsdata(out.x_nonlinear);  xl = tsdata(out.x_linear);

    % independent check of furuta_nonlinear.m with ode45 (piecewise over the pulse)
    xo = ode_reference(p, xinit, pulse, t);

    errSE = max(abs(xs(:, [1 3]) - xn(:, [1 3])), [], 'all');
    errNO = max(abs(xn(:, [1 3]) - xo(:, [1 3])), [], 'all');
    errLN = max(abs(xl(:, 3) - xn(:, 3)));
    fprintf('%-52s %14.2e %14.2e %14.2e\n', name, errSE, errNO, errLN);
    assert(errSE < 1e-4, 'Simscape and Euler-Lagrange models disagree in test %s', name);
    assert(errNO < 1e-4, 'Simulink EOM block and furuta_nonlinear.m disagree in test %s', name);

    % energy conservation (no input, no friction)
    if pulse.amp == 0 && p.b0 == 0 && p.b1 == 0
        E = energy(xs, p);
        fprintf('     energy drift of the Simscape run: %.2e J (E0 = %.4f J)\n', max(abs(E - E(1))), E(1));
    end
    % oscillation frequency of the small swing vs the linear eigenvalue
    if k == 1
        d  = xs(:, 3) - pi;
        zc = t(d(1:end-1) < 0 & d(2:end) >= 0);            % upward zero crossings
        fprintf('     measured swing frequency %.4f rad/s, eig(A_down) gives %.4f rad/s\n', ...
                2*pi/mean(diff(zc)), wn);
    end
    if k == 3
        % unstable growth: theta1 ~ theta1(0)*cosh(wn*t) for the linear model
        fprintf('     linear prediction theta1(%.2f s) = %.3f deg, Simscape = %.3f deg\n', ...
                t(end), rad2deg(xinit(3)*cosh(wn*t(end))), rad2deg(xs(end, 3)));
    end

    % ---- figure ----------------------------------------------------------
    f = figure('Name', name, 'Color', 'w', 'Position', [60 + 30*k, 60 + 20*k, 900, 560]);
    lab = {'\theta_0 (arm) [deg]', '\theta_1 (pendulum) [deg]'};  col = [1 3];
    for j = 1:2
        subplot(2, 1, j); hold on; grid on;
        plot(t, rad2deg(xs(:, col(j))), 'b-',  'LineWidth', 2.2);
        plot(t, rad2deg(xn(:, col(j))), '--', 'Color', [1 0.55 0], 'LineWidth', 1.2);
        plot(t, rad2deg(xl(:, col(j))), 'r:',  'LineWidth', 1.6);
        ylabel(lab{j});
        if j == 1, title(['Open-loop test ' name]); legend('Simscape Multibody', ...
                'nonlinear Euler-Lagrange', ['linear (' eq ')'], 'Location', 'best'); end
    end
    xlabel('t [s]');
    furuta_savefig(f, fullfile(figDir, sprintf('M1_openloop_test_%s.png', name(1))));
end
fprintf('\nAll open-loop consistency checks passed.\n');

% ================= local functions ========================================
function d = tsdata(ts)
% N-by-4 matrix from a logged timeseries (handles both storage layouts)
d = ts.Data;
if ndims(d) == 3, d = squeeze(d).'; end
end

function xo = ode_reference(p, x0, pulse, t)
opts  = odeset('RelTol', 1e-10, 'AbsTol', 1e-12, 'MaxStep', 1e-3);
edges = unique([0, min(pulse.t0, t(end)), min(pulse.t0 + pulse.dur, t(end)), t(end)]);
sol_t = []; sol_x = []; xk = x0;
for k = 1:numel(edges) - 1
    tm  = 0.5*(edges(k) + edges(k+1));
    tau = pulse.amp*(tm >= pulse.t0 && tm < pulse.t0 + pulse.dur);
    [tk, xx] = ode45(@(t, x) furuta_nonlinear(x, tau, p), edges(k:k+1), xk, opts);
    sol_t = [sol_t; tk(1:end-1)]; sol_x = [sol_x; xx(1:end-1, :)]; %#ok<AGROW>
    xk = xx(end, :).';
end
sol_t = [sol_t; edges(end)]; sol_x = [sol_x; xk.'];
[tu, iu] = unique(t);                       % Simulink repeats times at events
xo = interp1(sol_t, sol_x, tu, 'pchip');
xo = xo(interp1(tu, 1:numel(tu), t, 'nearest'), :);
assert(numel(iu) > 1);
end

function E = energy(x, p)
% total mechanical energy T + V of the nonlinear model
th0d = x(:, 2); th1 = x(:, 3); th1d = x(:, 4);
E = 0.5*((p.I0 + p.Jp*sin(th1).^2).*th0d.^2 + 2*p.h*cos(th1).*th0d.*th1d + p.Jp*th1d.^2) ...
    + p.m1*p.g*p.l1*cos(th1);
end
