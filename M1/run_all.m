%% run_all  -  Regenerate every Milestone 1 and Milestone 2 result
%  Run this after editing furuta_params.m. Each script stops with an error
%  if one of its built-in consistency checks fails.

steps = {'M1_derive_model', ...          % M1: Euler-Lagrange derivation, linearisation
         'M1_open_loop_validation', ...  % M1: Simscape vs equations vs linear model
         'M2_stability_analysis', ...    % M2: eigenvalues, controllability, observability
         'M2_controller_design', ...     % M2: PID, pole placement, LQR + margins
         'M2_simulation_compare', ...    % M2: nonlinear simulations, metrics, robustness
         'M2_simulink_validation'};      % M2: same controllers on the Simscape plant

build_furuta_models();                   % (re)create the two .slx models
for runAllIdx = 1:numel(steps)
    fprintf('\n\n######## %s ########\n', steps{runAllIdx});
    run_step(steps{runAllIdx});
end
fprintf('\nAll scripts finished. Figures and metric tables are in the "figures" folder.\n');

function run_step(name)
% each script runs in its own workspace so its "clear" cannot touch the loop
run(name);
end
