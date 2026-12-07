%% Milestone 1 - Model of the Furuta pendulum and open-loop validation
%  Run section by section (Ctrl+Enter).
%
%  Three versions of the same plant:
%    1) Simscape Multibody model  (Furuta_OpenLoop.slx, CAD meshes + inertias from cad/furuta.urdf)
%    2) Nonlinear equations       (furuta_eom.m, from Lagrange)
%    3) Linear TA model           (linear_model.m, valid near upright)
%  If 1 and 2 agree, our equations are right (Simscape uses the full 3D CAD
%  bodies, the equations a thin-rod pendulum, so expect ~1e-3 rad). If 3 agrees with 2 for small
%  angles, the TA linear model is right and can be used for control design.

clear; close all; clc;
load_system('Furuta_OpenLoop');     % load first: opening the model runs setup_workspace
p = params();
if ~isfolder('figures'), mkdir('figures'); end

%% 1) Linear state-space model (TA model) and its eigenvalues
[A, B, C, D] = linear_model(p)
open_loop_poles = eig(A)
% -> 0, 0, +11.1, -12.0 rad/s : the pole at +11.1 means the upright
%    pendulum is UNSTABLE (it falls with time constant 1/11.1 = 0.09 s)

%% 2) Test 1: free swing about the hanging position (Simscape vs equations)
x0 = [0; 0; pi - deg2rad(30); 0];          % hanging (theta1 = 180 deg), pushed 30 deg
[t, x_sim, x_eom] = run_open_loop(x0, 4, p);
fprintf('Test 1  max difference Simscape vs equations = %.1e rad\n', ...
        max(abs(x_sim(:,[1 3]) - x_eom(:,[1 3])), [], 'all'));

f = figure('Name', 'M1 test 1'); theme(f, 'light');
subplot(2,1,1); plot(t, rad2deg(x_sim(:,1)), 'b', t, rad2deg(x_eom(:,1)), 'r--', 'LineWidth', 1.5);
grid on; ylabel('\theta_0 arm [deg]'); legend('Simscape', 'nonlinear equations');
title('Test 1: free swing about the hanging position');
subplot(2,1,2); plot(t, rad2deg(x_sim(:,3)), 'b', t, rad2deg(x_eom(:,3)), 'r--', 'LineWidth', 1.5);
grid on; ylabel('\theta_1 pendulum [deg]'); xlabel('t [s]');
drawnow; exportgraphics(f, fullfile('figures', 'M1_test1_hanging_swing.png'), 'Resolution', 200);

%% 3) Test 2: release 2 deg from upright (Simscape vs equations vs linear)
x0 = [0; 0; deg2rad(2); 0];
[t, x_sim, x_eom] = run_open_loop(x0, 0.4, p);
x_lin = initial(ss(A, B, eye(4), 0), x0, t);    % linear model, same initial state
fprintf('Test 2  max difference Simscape vs equations = %.1e rad\n', ...
        max(abs(x_sim(:,[1 3]) - x_eom(:,[1 3])), [], 'all'));

f = figure('Name', 'M1 test 2'); theme(f, 'light');
plot(t, rad2deg(x_sim(:,3)), 'b', t, rad2deg(x_eom(:,3)), 'r--', ...
     t, rad2deg(x_lin(:,3)), 'k:', 'LineWidth', 1.5);
grid on; xlabel('t [s]'); ylabel('\theta_1 pendulum [deg]');
legend('Simscape', 'nonlinear equations', 'linear TA model', 'Location', 'northwest');
title('Test 2: pendulum falls from 2 deg off upright (unstable)');
drawnow; exportgraphics(f, fullfile('figures', 'M1_test2_upright_fall.png'), 'Resolution', 200);
% The linear model follows the true model while the angle is small and
% drifts away once the angle becomes large (sin(theta) ~= theta no longer holds).

%% ---------------------------------------------------------------------------
function [t, x_sim, x_eom] = run_open_loop(x0, tEnd, p)
% Simulate the Simscape model and the nonlinear equations with zero torque
t = linspace(0, tEnd, 401).';

in  = Simulink.SimulationInput('Furuta_OpenLoop');
in  = in.setVariable('x0', x0).setVariable('tau_in', 0);
in  = in.setModelParameter('SimMechanicsOpenEditorOnUpdate', 'off');   % no 3D window here
in  = in.setModelParameter('StopTime', num2str(tEnd));
out = sim(in);
[ts, iu] = unique(out.tout);
x_sim = interp1(ts, out.x(iu, :), t);

opts = odeset('RelTol', 1e-10, 'AbsTol', 1e-12);
[~, x_eom] = ode45(@(~, x) furuta_eom(x, 0, p), t, x0, opts);
end
