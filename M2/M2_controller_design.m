%% M2_controller_design  -  PID, pole placement and LQR design
%  Milestone 2, Sections 4.2 (closed-loop stability) and 4.3.
%  The numbers live in furuta_controllers.m; this script explains and
%  verifies them (closed-loop poles, margins) on the linearised TA model.

clear; close all;
p = furuta_params();
c = furuta_controllers(p);
[A, B, C, D] = furuta_linear(p, 'up');
G = ss(A, B, C, D);
figDir = fullfile(fileparts(mfilename('fullpath')), 'figures');
if ~isfolder(figDir), mkdir(figDir); end

%% 1. Pole placement --------------------------------------------------------
fprintf('================ POLE PLACEMENT ================\n');
fprintf('Desired poles : %s\n', mat2str(c.pp.poles, 4));
fprintf('K             : [%s]\n', num2str(c.pp.K, '%10.4f'));
ecl = eig(A - B*c.pp.K);
fprintf('eig(A - B*K)  : %s\n', mat2str(ecl.', 4));
assert(norm(sort(ecl) - sort(c.pp.poles.')) < 1e-6);
% Ackermann cross-check: K = [0 0 0 1]*inv(ctrb)*phi_d(A)
K_acker = [0 0 0 1]/ctrb(A, B)*polyvalm(poly(c.pp.poles), A);
fprintf('Ackermann     : [%s]  (same)\n', num2str(real(K_acker), '%10.4f'));
assert(norm(K_acker - c.pp.K) < 1e-6);
report_margins('Pole placement', ss(A, B, c.pp.K, 0));

%% 2. LQR -------------------------------------------------------------------
fprintf('\n================ LQR ================\n');
fprintf('Q = diag([%s]),  R = %.4g\n', num2str(diag(c.lqr.Q).', '%.4g  '), c.lqr.R);
fprintf('K             : [%s]\n', num2str(c.lqr.K, '%10.4f'));
fprintf('eig(A - B*K)  : %s\n', mat2str(eig(A - B*c.lqr.K).', 4));
% Riccati residual: A'S + SA - S B R^-1 B' S + Q = 0
res = A.'*c.lqr.S + c.lqr.S*A - c.lqr.S*B/c.lqr.R*B.'*c.lqr.S + c.lqr.Q;
fprintf('Riccati residual norm = %.2e (relative %.1e)\n', norm(res), norm(res)/norm(c.lqr.S));
assert(norm(res)/norm(c.lqr.S) < 1e-8 && all(real(eig(A - B*c.lqr.K)) < 0));
report_margins('LQR', ss(A, B, c.lqr.K, 0));

%% 3. Cascade PID -----------------------------------------------------------
fprintf('\n================ CASCADE PID ================\n');
fprintf(['Note: Ziegler-Nichols closed-loop tuning needs a plant that can be driven to a\n' ...
         'sustained oscillation by P-only feedback. theta1/tau = b4/(s^2 - a43) is open-loop\n' ...
         'unstable and P-only feedback gives either a real unstable pole or an undamped\n' ...
         'oscillation for EVERY gain above a43/|b4|, so there is no unique ultimate gain.\n' ...
         'The design is therefore done by linear analysis:\n\n']);

% --- Step 1: inner loop on the pendulum, G1(s) = theta1/tau ---------------
a43 = A(4, 3);  b4 = B(4);
G1  = tf(b4, [1 0 -a43]);
fprintf('Step 1  G1(s) = theta1/tau = %.1f/(s^2 - %.2f), poles +/-%.2f rad/s\n', b4, a43, sqrt(a43));
fprintf('        P-only stabilisation requires |Kp1| > a43/|b4| = %.4f N.m/rad\n', a43/abs(b4));
fprintf('        PD part: s^2 + |b4*Kd1| s + (|b4*Kp1| - a43) = 0\n');
inner = roots([1, b4*c.pid.Kd1, b4*c.pid.Kp1 - a43]);
fprintf('        Kp1 = %.3f, Kd1 = %.3f -> inner poles %s (real, well damped)\n', ...
        c.pid.Kp1, c.pid.Kd1, mat2str(inner.', 4));

% --- Step 2: outer PD loop on the arm, then integral action ----------------
fprintf('Step 2  outer PD on theta0 (Kp0 = %.3f, Kd0 = %.3f) gives theta1_ref,\n', c.pid.Kp0, c.pid.Kd0);
fprintf('        tuned on the root locus / by simulation so the arm returns in < 1 s.\n');
fprintf('Step 3  Ki1 = %.3f removes the steady arm offset that a constant torque\n', c.pid.Ki1);
fprintf('        disturbance / friction would otherwise leave.\n');
fprintf('        Derivative filter N = %g rad/s on both measured angles.\n\n', c.pid.N);

% --- full closed loop (plant 4 states + integrator + 2 filter states) -----
ecl_pid = eig(c.pid.Acl);
fprintf('Closed-loop poles (4 plant + 1 integrator + 2 derivative-filter states):\n'); disp(ecl_pid);
% cross-check against the transfer-function form tau = Ky(s)*[theta0; theta1]
ecl_tf = pole(feedback(G, ss(c.pid.Ky), +1));
assert(all(min(abs(ecl_tf - ecl_pid.'), [], 2) < 1e-4), 'PID closed-loop forms disagree');
assert(all(real(ecl_pid) < 0), 'PID closed loop is not stable');
L_pid = minreal(-c.pid.Ky*G, [], false);         % loop broken at the motor torque
report_margins('Cascade PID', L_pid);

%% 4. Figures ---------------------------------------------------------------
f1 = figure('Name', 'Closed-loop poles', 'Color', 'w', 'Position', [80 80 720 520]);
eo = eig(A);
plot(real(eo), imag(eo), 'kx', 'MarkerSize', 11, 'LineWidth', 1.8); hold on;
plot(real(eig(A - B*c.pp.K)),  imag(eig(A - B*c.pp.K)),  'bo', 'MarkerSize', 8, 'LineWidth', 1.8);
plot(real(eig(A - B*c.lqr.K)), imag(eig(A - B*c.lqr.K)), 'rs', 'MarkerSize', 8, 'LineWidth', 1.8);
plot(real(ecl_pid), imag(ecl_pid), 'g^', 'MarkerSize', 7, 'LineWidth', 1.8);
xline(0, 'k:'); grid on; xlabel('Re [rad/s]'); ylabel('Im [rad/s]');
legend('open loop', 'pole placement', 'LQR', 'cascade PID', 'Location', 'northwest');
title('Open- and closed-loop poles (upright model)');
furuta_savefig(f1, fullfile(figDir,'M2_closedloop_poles.png'));

f2 = figure('Name', 'Loop transfer at plant input', 'Color', 'w', 'Position', [120 120 820 560]);
bodeplot(L_pid, ss(A, B, c.pp.K, 0), ss(A, B, c.lqr.K, 0), {1e-1, 1e3}); grid on;
legend('cascade PID', 'pole placement', 'LQR', 'Location', 'southwest');
title('Loop transfer function broken at the motor torque');
furuta_savefig(f2, fullfile(figDir,'M2_loop_bode.png'));

f3 = figure('Name', 'Nyquist PID', 'Color', 'w', 'Position', [160 160 620 520]);
nyquistplot(L_pid); grid on; xlim([-4 1]); ylim([-2.5 2.5]);
title('Nyquist of the PID loop (1 unstable open-loop pole -> 1 CCW encirclement of -1)');
furuta_savefig(f3, fullfile(figDir,'M2_pid_nyquist.png'));

% -------------------------------------------------------------------------
function report_margins(name, L)
% Classical margins of the loop broken at the plant input. Because the
% plant is open-loop unstable the gain margin is two-sided: the loop gain
% may neither rise above the upper nor FALL below the lower limit.
S  = allmargin(L);
dm = diskmargin(L);
assert(S.Stable == 1, '%s: closed loop reported unstable', name);
gm = sort(S.GainMargin);
lo = max([gm(gm < 1), 0]);  hi = min([gm(gm > 1), inf]);
fprintf('%s margins (loop broken at tau):\n', name);
fprintf('   gain may vary between x%.3f (%.1f dB) and x%.3g (%.1f dB)\n', lo, 20*log10(lo), hi, 20*log10(hi));
fprintf('   phase margin %.1f deg at %.1f rad/s,  delay margin %.1f ms\n', ...
        min(abs(S.PhaseMargin)), S.PMFrequency(1), 1e3*min(S.DelayMargin));
fprintf('   disk margin: gain x[%.2f, %.2f], phase +/-%.1f deg\n', dm.GainMargin(1), dm.GainMargin(2), dm.PhaseMargin(2));
end
