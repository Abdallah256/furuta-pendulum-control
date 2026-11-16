%% M2_stability_analysis  -  Open-loop stability, controllability, observability
%  Milestone 2, Section 4.2 of the project description.

clear; close all;
p = furuta_params();
figDir = fullfile(fileparts(mfilename('fullpath')), 'figures');
if ~isfolder(figDir), mkdir(figDir); end

%% 1. Equilibrium points ----------------------------------------------------
% With tau = 0 the nonlinear model is at rest whenever sin(theta1) = 0:
%   upright  theta1 = 0     and   hanging  theta1 = pi   (any theta0).
[Au, Bu, C, D] = furuta_linear(p, 'up');
[Ad, Bd]       = furuta_linear(p, 'down');

eu = eig(Au);  ed = eig(Ad);
fprintf('=== Upright equilibrium (theta1 = 0) ===\n');
disp(Au); disp(Bu);
fprintf('eig(A) = %s\n', mat2str(eu.', 5));
fprintf('-> one eigenvalue in the right half plane (+%.3f rad/s): UNSTABLE.\n', max(real(eu)));
fprintf('   The double eigenvalue at 0 is the free arm (rigid-body mode).\n\n');

fprintf('=== Hanging equilibrium (theta1 = pi) ===\n');
disp(Ad); disp(Bd);
fprintf('eig(A) = %s\n', mat2str(ed.', 5));
fprintf(['-> no eigenvalue in the right half plane; a pair on the imaginary axis at\n' ...
         '   +/-%.3fj rad/s (%.3f Hz pendulum oscillation): marginally stable\n' ...
         '   (asymptotically stable in theta1 as soon as there is joint friction).\n\n'], ...
         max(imag(ed)), max(imag(ed))/(2*pi));

% analytical check of the two characteristic frequencies
Delta = p.I0*p.Jp - p.h^2;
w_an  = sqrt(p.I0*p.m1*p.g*p.l1/Delta);
fprintf('Analytical sqrt(I0*m1*g*l1/Delta) = %.4f rad/s (matches both cases).\n\n', w_an);
assert(abs(w_an - max(real(eu))) < 1e-9 && abs(w_an - max(imag(ed))) < 1e-9);

%% 2. Controllability and observability (upright model) ---------------------
Co = ctrb(Au, Bu);   Ob = obsv(Au, C);
fprintf('=== Controllability / observability of the upright model ===\n');
fprintf('rank [B AB A^2B A^3B] = %d of 4, det = %.4g -> %s\n', rank(Co), det(Co), ...
        ternary(rank(Co) == 4, 'CONTROLLABLE', 'NOT controllable'));
fprintf('rank obsv(A,C), y = [theta0; theta1]  = %d of 4 -> %s\n', rank(Ob), ...
        ternary(rank(Ob) == 4, 'OBSERVABLE', 'NOT observable'));
fprintf('rank obsv(A,C), y = theta0 only       = %d of 4\n', rank(obsv(Au, C(1, :))));
fprintf('rank obsv(A,C), y = theta1 only       = %d of 4  (arm angle cannot be seen from theta1)\n', ...
        rank(obsv(Au, C(2, :))));
fprintf('cond(ctrb) = %.3g, cond(obsv) = %.3g\n\n', cond(Co), cond(Ob));

% PBH test at every eigenvalue
for lam = unique(round(eu, 8)).'
    fprintf('PBH  lambda = %8.4f : rank[A-lambda*I, B] = %d, rank[A-lambda*I; C] = %d\n', ...
            lam, rank([Au - lam*eye(4), Bu]), rank([Au - lam*eye(4); C]));
end

%% 3. Open-loop transfer functions -----------------------------------------
G = minreal(zpk(ss(Au, Bu, C, D)));
G.InputName = 'tau'; G.OutputName = {'theta0', 'theta1'};
fprintf('\n=== Open-loop transfer functions (upright) ===\n');
G %#ok<NOPTS>

%% 4. Figures ---------------------------------------------------------------
f = figure('Name', 'Open-loop poles', 'Color', 'w', 'Position', [100 100 900 380]);
subplot(1, 2, 1);
plot(real(eu), imag(eu), 'rx', 'MarkerSize', 12, 'LineWidth', 2); grid on; xline(0, 'k:');
title('Upright equilibrium: eig(A)'); xlabel('Re'); ylabel('Im'); xlim([-15 15]); ylim([-15 15]);
subplot(1, 2, 2);
plot(real(ed), imag(ed), 'bx', 'MarkerSize', 12, 'LineWidth', 2); grid on; xline(0, 'k:');
title('Hanging equilibrium: eig(A)'); xlabel('Re'); ylabel('Im'); xlim([-15 15]); ylim([-15 15]);
furuta_savefig(f, fullfile(figDir,'M2_openloop_poles.png'));

function s = ternary(cond, a, b)
if cond, s = a; else, s = b; end
end
