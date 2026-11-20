%  Run section by section (Ctrl+Enter).

clear; close all; clc;
load_system('Furuta_ClosedLoop');   % load first: opening the model runs setup_workspace
p = params();
% Milestone 2 plant = GA25-370 motor + pendulum (input: torque command to the driver)
[A, B, C, D] = linear_model(p, 'up', true);     % upright  (theta1 = 0)
[Ad, Bd]     = linear_model(p, 'down', true);   % hanging  (theta1 = 180 deg)
if ~isfolder('figures'), mkdir('figures'); end

%% 1) Equilibrium points and open-loop stability
poles_upright = eig(A)
% -> 0, -73.5, -10.7, +10.9 rad/s : +10.9 is in the right half plane => UPRIGHT is UNSTABLE
poles_hanging = eig(Ad)
% -> 0, -73.1, -0.12 +-10.8j rad/s : all in the left half plane (0 aside) => HANGING is STABLE
%    (the motor's back-EMF brakes the arm, and through the arm the swing slowly dies out)
% The pole at 0 is the arm angle: no spring holds the arm, so any theta0 is an equilibrium.
% The pole near -73 is the arm speed, braked by the motor's back-EMF (about b_m/I0).
% Without the motor (Milestone 1, linear_model(p)) the poles are 0, 0, +-11.6 and 0, 0, +-11.6j.

%% 2) Controllability and observability (upright)
rank_controllability = rank(ctrb(A, B))   % 4 = full  -> we can place all poles
rank_observability   = rank(obsv(A, C))   % 4 = full  -> theta0, theta1 sensors are enough

%% 3) Requirements, controller design and closed-loop poles (see controllers.m)
c = controllers(p);
fprintf('Motor: b_m = Kt*Ke/R = %.4f N.m.s/rad,  driver gives %.1f V per N.m\n', p.motor.b, p.motor.R/p.motor.Kt);
fprintf('Requirements: Ts < %.1f s, zeta >= %.1f, PM >= %d deg, |tau| <= %.1f N.m, arm within %d deg\n\n', ...
        c.req.Ts_max, c.req.zeta_min, c.req.PM_min, c.req.tau_max, c.req.arm_max);

fprintf('PID on theta1:   Kp = %.4f   Ki = %.4f   Kd = %.4f\n', c.pid.Kp, c.pid.Ki, c.pid.Kd);
fprintf('Pole placement:  K = [%s]\n', num2str(c.pp.K, '%9.4f'));
fprintf('LQR:             K = [%s]\n\n', num2str(c.lqr.K, '%9.4f'));

disp('Closed-loop poles:');
disp('PID (pendulum loop):');   damp(c.pid.poles(:))   % + the arm pole at 0 (the PID does not see theta0)
disp('Pole placement:');        damp(eig(A - B*c.pp.K))
disp('LQR:');                   damp(eig(A - B*c.lqr.K))
% All poles in the left half plane -> all three closed loops are stable.
% (PID: the arm's pole at 0 is not moved, because the PID does not use theta0.)

%% 4) Gain and phase margins (loop broken at the motor input)
% The open loop is unstable, so the gain can be raised as much as we like; the gain
% margin tells how much it can be REDUCED before the loop goes unstable again.
s  = tf('s');
G1 = tf(ss(A, B, [0 0 1 0], 0));                       % theta1 / tau
% (PID: minreal cancels the PID's 1/s against the zero at s = 0 of theta1/tau)
L  = {minreal(-(c.pid.Kp + c.pid.Ki/s + c.pid.Kd*s)*G1), ...   % PID: tau = C(s)*theta1
      ss(A, B, c.pp.K, 0), ss(A, B, c.lqr.K, 0)};      % K:    tau = -K*x
names = {'PID', 'Pole placement', 'LQR'};

f = figure('Name', 'M2 margins', 'Position', [50 100 1800 450]); theme(f, 'light');
for k = 1:3
    m = allmargin(L{k});
    GainReduction_dB(k, 1) = 20*log10(min(m.GainMargin));    %#ok<SAGROW>
    PhaseMargin_deg(k, 1)  = min(m.PhaseMargin);             %#ok<SAGROW>
    DelayMargin_ms(k, 1)   = 1000*min(m.DelayMargin);        %#ok<SAGROW>
    ClosedLoopStable(k, 1) = m.Stable;                       %#ok<SAGROW>
    subplot(1, 3, k); margin(L{k}); grid on;
    title(sprintf('%s:  PM %.0f deg,  GM %.1f dB', names{k}, ...
          PhaseMargin_deg(k), GainReduction_dB(k)));
end
margins = table(GainReduction_dB, PhaseMargin_deg, DelayMargin_ms, ClosedLoopStable, 'RowNames', names)
save_figure(f, 'M2_margins.png');

%% 5) Simulate the three controllers on the Simscape model (two tests)
% Test A: pendulum released 10 deg from upright.
% Test B: a tap on the upright pendulum = a torque impulse J on the pendulum joint.
%         An impulse changes the speeds instantly:  M * dq' = [0; J]  ->  dq' = M \ [0; J]
J_tap = 1e-4;                                          % impulse [N.m.s]
dq    = [p.I0 p.h; p.h p.Jp] \ [0; J_tap];             % jump in [theta0'; theta1']
tests = {'A: released 10 deg from upright', [0; 0; deg2rad(10); 0];
         'B: tap on the pendulum',          [0; dq(1); 0; dq(2)]};
for i = 1:2
    for k = 1:3                                % ctrl = 1 PID, 2 pole placement, 3 LQR
        res(i, k) = run_closed_loop(tests{i, 2}, k);    %#ok<SAGROW>
    end
end

%% 6) Plots
files = {'M2_controller_comparison.png', 'M2_disturbance.png'};
col = {'#0072BD', '#D95319', '#77AC30'};
for i = 1:2
    f = figure('Name', ['M2 test ' tests{i,1}(1)], 'Position', [100 100 800 700]); theme(f, 'light');
    for k = 1:3
        r = res(i, k);
        subplot(3,1,1); hold on; plot(r.t, rad2deg(r.x(:,3)), 'Color', col{k}, 'LineWidth', 1.5);
        subplot(3,1,2); hold on; plot(r.t, rad2deg(r.x(:,1)), 'Color', col{k}, 'LineWidth', 1.5);
        subplot(3,1,3); hold on; plot(r.t, r.u,               'Color', col{k}, 'LineWidth', 1.5);
    end
    subplot(3,1,1); grid on; ylabel('\theta_1 pendulum [deg]'); legend(names);
    title(['Test ' tests{i,1} ' (Simscape model)']);
    subplot(3,1,2); grid on; ylabel('\theta_0 arm [deg]');
    subplot(3,1,3); grid on; ylabel('motor \tau [N.m]'); xlabel('t [s]');
    yline([-p.tau_max p.tau_max], 'k--', 'HandleVisibility', 'off');
    save_figure(f, files{i});
end

%% 7) Performance tables (Section 4.7 metrics)
for i = 1:2
    clear T
    for k = 1:3
        T(k) = metrics(res(i, k), p);                                  %#ok<SAGROW>
    end
    T = struct2table(T, 'RowNames', names);
    if i == 1
        resultsA = T                                                    %#ok<NOPTS>
        writetable(T, fullfile('figures', 'M2_results.csv'), 'WriteRowNames', true);
    else
        resultsB = T                                                    %#ok<NOPTS>
        writetable(T, fullfile('figures', 'M2_results_disturbance.csv'), 'WriteRowNames', true);
    end
end
% Rise time  : theta1 from 90% to 10% of its first peak.  Peak time / overshoot: the
%              largest swing to the other side of 0 (needed to bring the arm back).
% Settling   : last time |theta1| > 0.2 deg (2% of 10 deg).
% IAE, ISE, ITAE of theta1 in rad.  Sat: % of the time the command is at +-tau_max.
% Peak_u, RMS_u: motor shaft torque (command minus back-EMF). Peak_V: motor voltage.
% Steady-state errors are the values at t = 3 s. PID leaves the arm away from 0.
% Simulation is deterministic, so repeating a test gives identical numbers; on the
% hardware each test will be repeated (Phase 3).

%% 8) Requirements check (Test A + margins + poles)
zeta = [min(damp(c.pid.poles(:))), min(damp(eig(A - B*c.pp.K))), min(damp(eig(A - B*c.lqr.K)))].';
R1_settling = resultsA.Settling_s       < c.req.Ts_max;
R2_damping  = zeta                      >= c.req.zeta_min - 1e-6;
R3_phase    = margins.PhaseMargin_deg   >= c.req.PM_min;
R4_torque   = resultsA.Peak_u_Nm        <= c.req.tau_max + 1e-9;
R5_arm      = resultsA.Max_arm_deg      <= c.req.arm_max & abs(resultsA.SSE_theta0_deg) < 1;
requirements = table(R1_settling, R2_damping, R3_phase, R4_torque, R5_arm, 'RowNames', names)
% PID fails R5 on purpose: it only measures theta1, so it cannot bring the arm back.
% This is why the project asks for state feedback (pole placement, LQR).

%% 9) Robustness: model errors (gains designed on the nominal model)
% m1 and l1 +-20 %, J0 from 0.8x up to 3x (encoder and gearbox are not in the CAD).
km = [0.8 1 1.2];  kl = [0.8 1 1.2];  kJ = [0.8 1 2 3];     % 3 x 3 x 4 = 36 plants
worst = -inf(3, 1);  nStable = zeros(3, 1);
for a = km, for b = kl, for d = kJ
    q = perturb(p, a, b, d);
    [Aq, Bq] = linear_model(q, 'up', true);
    a0 = -q.motor.b*q.m1*q.g*q.l1/(q.I0*q.Jp - q.h^2);                       % PID pendulum loop
    cp = [1, q.motor.b*Bq(2) - Bq(4)*c.pid.Kd, -Aq(4,3) - Bq(4)*c.pid.Kp, a0 - Bq(4)*c.pid.Ki];
    w  = [max(real(roots(cp))); max(real(eig(Aq - Bq*c.pp.K))); max(real(eig(Aq - Bq*c.lqr.K)))];
    worst   = max(worst, w);
    nStable = nStable + (w < 0);
end, end, end
robustness = table(worst, nStable, 'RowNames', names, ...
    'VariableNames', {'Worst_pole_real_part', 'Stable_plants_of_36'})
% LQR is stable for all 36 plants. PID and pole placement only fail in the extreme
% corner (l1 20 % longer AND J0 3x larger), which is one more reason to prefer LQR.

%% ---------------------------------------------------------------------------
function save_figure(f, name)
% Save a figure to figures/ without the axes toolbars
for ax = findall(f, 'Type', 'axes').'
    if ~isempty(ax.Toolbar), ax.Toolbar.Visible = 'off'; end
end
drawnow; exportgraphics(f, fullfile('figures', name), 'Resolution', 200);
end

function r = run_closed_loop(x0, ctrl)
% Simulate Furuta_ClosedLoop.slx (motor + Simscape plant) for one controller
in  = Simulink.SimulationInput('Furuta_ClosedLoop');
in  = in.setVariable('x0', x0).setVariable('ctrl', ctrl);
in  = in.setModelParameter('SimMechanicsOpenEditorOnUpdate', 'off', 'EnablePacing', 'off', ...
                           'StopTime', '3');   % no 3D window, full speed, 3 s
out = sim(in);
r.t = out.tout;  r.x = out.x;  r.u = out.u;  r.V = out.V;
end

function m = metrics(r, p)
% Section 4.7 metrics of one run
t = r.t;  th1 = r.x(:,3);  u = r.u;  T = t(end);
ucmd = r.V*p.motor.Kt/p.motor.R;                       % torque command (driver input)
[pk, ip] = max(abs(th1));  s0 = sign(th1(ip));        % first/largest peak and its side
i90 = find(abs(th1) >= 0.9*pk, 1, 'last');             % falling from 90% ...
i10 = find(abs(th1(i90:end)) <= 0.1*pk, 1) + i90 - 1;  % ... to 10% of the peak
other = -s0*th1;  other(1:ip) = 0;                     % swing to the other side of 0
[os, io] = max(other);
i_out = find(abs(th1) > deg2rad(0.2), 1, 'last');
dt = diff(t);  sat = abs(ucmd(1:end-1)) >= p.tau_max - 1e-6;

m.Max_theta1_deg  = rad2deg(pk);
m.Rise_s          = t(i10) - t(i90);
m.Peak_time_s     = t(io);
m.Overshoot_pct   = 100*max(os, 0)/pk;
m.Settling_s      = t(min(i_out + 1, numel(t)));
m.SSE_theta1_deg  = rad2deg(th1(end));
m.SSE_theta0_deg  = rad2deg(r.x(end,1));
m.Max_arm_deg     = rad2deg(max(abs(r.x(:,1))));
m.IAE             = trapz(t, abs(th1));
m.ISE             = trapz(t, th1.^2);
m.ITAE            = trapz(t, t.*abs(th1));
m.Peak_u_Nm       = max(abs(u));
m.RMS_u_Nm        = sqrt(trapz(t, u.^2)/T);
m.Sat_pct         = 100*sum(dt(sat))/T;
m.Peak_V          = max(abs(r.V));
end

function q = perturb(p, km, kl, kJ)
% Plant with model errors: pendulum mass x km, length x kl, arm inertia x kJ
q = p;
q.m1 = p.m1*km;  q.l1 = p.l1*kl;  q.J1 = p.J1*km*kl^2;  q.J0 = p.J0*kJ;
q.I0 = q.J0 + q.m1*q.L0^2;  q.Jp = q.J1 + q.m1*q.l1^2;  q.h = q.m1*q.L0*q.l1;
end
