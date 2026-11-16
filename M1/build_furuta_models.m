function build_furuta_models()
%BUILD_FURUTA_MODELS  Generate the Simulink / Simscape Multibody models.
%
%   Creates (overwrites) in this folder:
%     Furuta_M1_OpenLoop.slx   - Simscape Multibody plant, nonlinear
%                                Euler-Lagrange plant and linear state-space
%                                (TA) plant side by side, same torque input.
%     Furuta_M2_ClosedLoop.slx - Simscape Multibody plant in closed loop with
%                                the PID, pole-placement and LQR controllers
%                                (selected by the workspace variable ctrlSel).
%
%   The models read all numbers from the base workspace (see furuta_init.m),
%   so they never need to be rebuilt when parameters or gains change.

here = fileparts(mfilename('fullpath'));
evalin('base', 'furuta_init');
load_system('simulink'); load_system('sm_lib'); load_system('nesl_utility');

build_open_loop(here);
build_closed_loop(here);
fprintf('Models written to %s\n', here);
end

% =========================================================================
function build_open_loop(here)
mdl = 'Furuta_M1_OpenLoop';
new_model(mdl);

% ---- torque input: rectangular pulse ------------------------------------
add_pulse(mdl, 'Motor torque pulse', 'tauPulse', [40 150]);
add_block('simulink/Sources/Constant', [mdl '/No pendulum disturbance'], 'Value', '0', ...
          'Position', [60 60 110 90]);

% ---- plant 1: Simscape Multibody ----------------------------------------
add_simscape_plant([mdl '/Simscape Multibody plant'], [330 40 500 120]);
add_line(mdl, 'Motor torque pulse/1', 'Simscape Multibody plant/1', 'autorouting', 'smart');
add_line(mdl, 'No pendulum disturbance/1', 'Simscape Multibody plant/2', 'autorouting', 'smart');

% ---- plant 2: nonlinear Euler-Lagrange equations ------------------------
add_nonlinear_plant([mdl '/Nonlinear EOM plant'], [330 180 500 260]);
add_block('simulink/Sources/Constant', [mdl '/Zero'], 'Value', '0', 'Position', [240 235 270 255]);
add_line(mdl, 'Motor torque pulse/1', 'Nonlinear EOM plant/1', 'autorouting', 'smart');
add_line(mdl, 'Zero/1', 'Nonlinear EOM plant/2', 'autorouting', 'smart');

% ---- plant 3: linear state space (TA model) ------------------------------
add_block('simulink/Continuous/State-Space', [mdl '/Linear state-space (TA model)'], ...
          'A', 'lin.A', 'B', 'lin.B', 'C', 'eye(4)', 'D', 'zeros(4,1)', 'X0', 'lin.x0', ...
          'Position', [330 320 500 380]);
add_block('simulink/Sources/Constant', [mdl '/Equilibrium offset'], 'Value', 'lin.offset', ...
          'Position', [470 410 550 440]);
add_block('simulink/Math Operations/Sum', [mdl '/Add offset'], 'Inputs', '++', ...
          'IconShape', 'rectangular', 'Position', [590 335 620 425]);
add_line(mdl, 'Motor torque pulse/1', 'Linear state-space (TA model)/1', 'autorouting', 'smart');
add_line(mdl, 'Linear state-space (TA model)/1', 'Add offset/1', 'autorouting', 'smart');
add_line(mdl, 'Equilibrium offset/1', 'Add offset/2', 'autorouting', 'smart');

% ---- logging and scopes --------------------------------------------------
add_logger(mdl, 'x_simscape',  'Simscape Multibody plant/1',  [700 65 800 95]);
add_logger(mdl, 'x_nonlinear', 'Nonlinear EOM plant/1',       [700 205 800 235]);
add_logger(mdl, 'x_linear',    'Add offset/1',                [700 365 800 395]);
add_logger(mdl, 'tau_log',     'Motor torque pulse/1',        [240 300 320 330]);

srcs = {'Simscape Multibody plant/1', 'Nonlinear EOM plant/1', 'Add offset/1'};
add_compare_scope(mdl, 'theta0 [rad]', srcs, 1, [900 60]);
add_compare_scope(mdl, 'theta1 [rad]', srcs, 3, [900 260]);

add_block('simulink/Model-Wide Utilities/DocBlock', [mdl '/README'], 'Position', [40 330 110 380]);
set_param([mdl '/README'], 'UserData', sprintf([ ...
    'Furuta pendulum - Milestone 1 open-loop model\n\n' ...
    'Three plants driven by the same motor torque:\n' ...
    '  1) Simscape Multibody model (rigid bodies + joints)\n' ...
    '  2) Nonlinear Euler-Lagrange equations (same as furuta_nonlinear.m)\n' ...
    '  3) Linear state-space model (TA Sheet 2 Q4 model, furuta_linear.m)\n\n' ...
    'State order x = [theta0; theta0_dot; theta1; theta1_dot], theta1 = 0 upright.\n' ...
    'Workspace variables come from furuta_init.m. Run M1_open_loop_validation.m.']), ...
    'UserDataPersistent', 'on');

finish_model(mdl, here, 5);
end

% =========================================================================
function build_closed_loop(here)
mdl = 'Furuta_M2_ClosedLoop';
new_model(mdl);

% ---- plant ---------------------------------------------------------------
add_simscape_plant([mdl '/Simscape Multibody plant'], [760 150 930 230]);
add_pulse(mdl, 'Pendulum disturbance pulse', 'dist', [560 300]);
add_line(mdl, 'Pendulum disturbance pulse/1', 'Simscape Multibody plant/2', 'autorouting', 'smart');

% ---- controllers ---------------------------------------------------------
add_pid_controller([mdl '/PID (cascade)'], [240 60 400 120]);
add_block('simulink/Math Operations/Gain', [mdl '/Pole placement  u = -K x'], ...
          'Gain', '-c.pp.K', 'Multiplication', 'Matrix(K*u)', 'Position', [240 160 400 220]);
add_block('simulink/Math Operations/Gain', [mdl '/LQR  u = -K x'], ...
          'Gain', '-c.lqr.K', 'Multiplication', 'Matrix(K*u)', 'Position', [240 260 400 320]);

add_block('simulink/Sources/Constant', [mdl '/ctrlSel'], 'Value', 'ctrlSel', ...
          'Position', [440 20 500 50]);
add_block('simulink/Signal Routing/Multiport Switch', [mdl '/Controller select'], ...
          'Inputs', '3', 'Position', [540 100 580 280]);
add_block('simulink/Discontinuities/Saturation', [mdl '/Torque saturation'], ...
          'UpperLimit', 'p.tau_max', 'LowerLimit', '-p.tau_max', 'Position', [630 175 680 205]);

add_line(mdl, 'ctrlSel/1', 'Controller select/1', 'autorouting', 'smart');
add_line(mdl, 'PID (cascade)/1', 'Controller select/2', 'autorouting', 'smart');
add_line(mdl, 'Pole placement  u = -K x/1', 'Controller select/3', 'autorouting', 'smart');
add_line(mdl, 'LQR  u = -K x/1', 'Controller select/4', 'autorouting', 'smart');
add_line(mdl, 'Controller select/1', 'Torque saturation/1', 'autorouting', 'smart');
add_line(mdl, 'Torque saturation/1', 'Simscape Multibody plant/1', 'autorouting', 'smart');

% ---- state feedback path -------------------------------------------------
add_block('simulink/Signal Routing/Goto', [mdl '/Goto x'], 'GotoTag', 'x', 'Position', [990 180 1040 200]);
add_line(mdl, 'Simscape Multibody plant/1', 'Goto x/1', 'autorouting', 'smart');
ctl = {'PID (cascade)', 'Pole placement  u = -K x', 'LQR  u = -K x'};
for k = 1:3
    nm = sprintf('From x %d', k);
    add_block('simulink/Signal Routing/From', [mdl '/' nm], 'GotoTag', 'x', ...
              'Position', [120 80 + 100*(k-1) 170 100 + 100*(k-1)]);
    add_line(mdl, [nm '/1'], [ctl{k} '/1'], 'autorouting', 'smart');
end

% ---- logging and scopes --------------------------------------------------
add_logger(mdl, 'x_cl', 'Simscape Multibody plant/1', [990 100 1080 130]);
add_logger(mdl, 'u_cl', 'Torque saturation/1',        [720 60 800 90]);
add_block('simulink/Signal Routing/Demux', [mdl '/Demux x'], 'Outputs', '4', 'Position', [1000 215 1005 415]);
add_line(mdl, 'Simscape Multibody plant/1', 'Demux x/1', 'autorouting', 'smart');
sc = {'theta0 [rad]', 'theta0_dot [rad/s]', 'theta1 [rad]', 'theta1_dot [rad/s]'};
for k = 1:4
    if any(k == [1 3])
        add_block('simulink/Sinks/Scope', [mdl '/' sc{k}], 'Position', [1080 225 + 50*(k-1) 1110 255 + 50*(k-1)]);
    else
        add_block('simulink/Sinks/Terminator', [mdl '/T' num2str(k)], 'Position', [1080 230 + 50*(k-1) 1100 250 + 50*(k-1)]);
        sc{k} = ['T' num2str(k)];
    end
    add_line(mdl, sprintf('Demux x/%d', k), [sc{k} '/1'], 'autorouting', 'smart');
end
add_block('simulink/Sinks/Scope', [mdl '/tau [N.m]'], 'Position', [720 110 750 140]);
add_line(mdl, 'Torque saturation/1', 'tau [N.m]/1', 'autorouting', 'smart');

add_block('simulink/Model-Wide Utilities/DocBlock', [mdl '/README'], 'Position', [40 330 110 380]);
set_param([mdl '/README'], 'UserData', sprintf([ ...
    'Furuta pendulum - Milestone 2 closed-loop model\n\n' ...
    'Plant: Simscape Multibody model with actuator saturation.\n' ...
    'ctrlSel = 1 PID (cascade), 2 pole placement, 3 LQR.\n' ...
    'Gains: c = furuta_controllers(p) (see M2_controller_design.m).\n' ...
    'x0 = initial state, dist = torque pulse on the pendulum joint.\n' ...
    'Run M2_simulink_validation.m to simulate all three and compare.']), ...
    'UserDataPersistent', 'on');

finish_model(mdl, here, 4);
end

% =========================================================================
%                              building blocks
% =========================================================================
function new_model(mdl)
if bdIsLoaded(mdl), close_system(mdl, 0); end
warning('off', 'Simulink:Engine:MdlFileShadowing');
new_system(mdl);
end

function finish_model(mdl, here, stopTime)
set_param(mdl, 'Solver', 'ode45', 'RelTol', '1e-8', 'AbsTol', '1e-10', 'MaxStep', '1e-3', ...
          'StopTime', num2str(stopTime), 'PreLoadFcn', 'furuta_init', ...
          'ReturnWorkspaceOutputs', 'on', 'SimMechanicsOpenEditorOnUpdate', 'off');
save_system(mdl, fullfile(here, [mdl '.slx']));
close_system(mdl, 0);
end

function add_logger(mdl, var, src, pos)
blk = [mdl '/log ' var];
add_block('simulink/Sinks/To Workspace', blk, 'VariableName', var, ...
          'SaveFormat', 'Timeseries', 'Position', pos);
add_line(mdl, src, ['log ' var '/1'], 'autorouting', 'smart');
end

function add_pulse(mdl, name, var, xy)
% Rectangular pulse: amp between t0 and t0 + dur (struct <var> in workspace)
sys = [mdl '/' name];
add_block('built-in/Subsystem', sys, 'Position', [xy(1) xy(2) xy(1)+120 xy(2)+50]);
add_block('simulink/Sources/Step', [sys '/On'],  'Time', [var '.t0'], ...
          'Before', '0', 'After', [var '.amp'], 'SampleTime', '0', 'Position', [40 40 70 70]);
add_block('simulink/Sources/Step', [sys '/Off'], 'Time', [var '.t0 + ' var '.dur'], ...
          'Before', '0', 'After', [var '.amp'], 'SampleTime', '0', 'Position', [40 110 70 140]);
add_block('simulink/Math Operations/Sum', [sys '/Sum'], 'Inputs', '+-', 'Position', [130 80 150 100]);
add_block('built-in/Outport', [sys '/pulse'], 'Position', [200 83 230 97]);
add_line(sys, 'On/1', 'Sum/1', 'autorouting', 'smart');
add_line(sys, 'Off/1', 'Sum/2', 'autorouting', 'smart');
add_line(sys, 'Sum/1', 'pulse/1');
end

function add_compare_scope(mdl, name, srcs, idx, xy)
% Scope comparing element idx of the state of the three plants
tag = regexprep(name, '\W', '');
add_block('simulink/Signal Routing/Mux', [mdl '/Mux ' tag], 'Inputs', num2str(numel(srcs)), ...
          'Position', [xy(1)+90 xy(2) xy(1)+95 xy(2)+120]);
for k = 1:numel(srcs)
    sel = sprintf('Sel %s %d', tag, k);
    add_block('simulink/Signal Routing/Selector', [mdl '/' sel], 'InputPortWidth', '4', ...
              'Indices', sprintf('[%d]', idx), 'Position', [xy(1) xy(2)+40*(k-1) xy(1)+40 xy(2)+25+40*(k-1)]);
    add_line(mdl, srcs{k}, [sel '/1'], 'autorouting', 'smart');
    add_line(mdl, [sel '/1'], sprintf('Mux %s/%d', tag, k), 'autorouting', 'smart');
end
add_block('simulink/Sinks/Scope', [mdl '/' name], 'Position', [xy(1)+150 xy(2)+40 xy(1)+190 xy(2)+80]);
add_line(mdl, ['Mux ' tag '/1'], [name '/1'], 'autorouting', 'smart');
end

% -------------------------------------------------------------------------
function add_nonlinear_plant(sys, pos)
% x' = f(x, tau, tau_d): Euler-Lagrange equations in a MATLAB Function block
add_block('built-in/Subsystem', sys, 'Position', pos);
add_block('built-in/Inport',  [sys '/tau'],   'Position', [30 43 60 57]);
add_block('built-in/Inport',  [sys '/tau_d'], 'Position', [30 83 60 97]);
add_block('simulink/Sources/Constant', [sys '/pv'], 'Value', 'pv', 'Position', [30 120 60 140]);
add_block('simulink/User-Defined Functions/MATLAB Function', [sys '/Euler-Lagrange EOM'], ...
          'Position', [150 20 330 150]);
ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [sys '/Euler-Lagrange EOM']);
ch.Script = sprintf([ ...
    'function dx = eom(x, tau, tau_d, pv)\n' ...
    '%% Nonlinear Furuta pendulum (identical to furuta_nonlinear.m)\n' ...
    '%% x = [th0; th0d; th1; th1d],  pv = [I0 Jp h m1*g*l1 b0 b1]\n' ...
    'I0 = pv(1); Jp = pv(2); h = pv(3); mgl = pv(4); b0 = pv(5); b1 = pv(6);\n' ...
    'th0d = x(2); th1 = x(3); th1d = x(4);\n' ...
    's = sin(th1); c = cos(th1);\n' ...
    'M = [I0 + Jp*s^2, h*c; h*c, Jp];\n' ...
    'rhs = [tau   - b0*th0d + h*s*th1d^2 - 2*Jp*s*c*th0d*th1d;\n' ...
    '       tau_d - b1*th1d + Jp*s*c*th0d^2 + mgl*s];\n' ...
    'qdd = M\\rhs;\n' ...
    'dx = [th0d; qdd(1); th1d; qdd(2)];\n']);
add_block('simulink/Continuous/Integrator', [sys '/Integrator'], 'InitialCondition', 'x0', ...
          'Position', [390 70 420 100]);
add_block('built-in/Outport', [sys '/x'], 'Position', [480 78 510 92]);
add_line(sys, 'Integrator/1', 'Euler-Lagrange EOM/1', 'autorouting', 'smart');
add_line(sys, 'tau/1',   'Euler-Lagrange EOM/2', 'autorouting', 'smart');
add_line(sys, 'tau_d/1', 'Euler-Lagrange EOM/3', 'autorouting', 'smart');
add_line(sys, 'pv/1',    'Euler-Lagrange EOM/4', 'autorouting', 'smart');
add_line(sys, 'Euler-Lagrange EOM/1', 'Integrator/1', 'autorouting', 'smart');
add_line(sys, 'Integrator/1', 'x/1', 'autorouting', 'smart');
end

% -------------------------------------------------------------------------
function add_pid_controller(sys, pos)
% Cascade PID, same law as furuta_sim_closed_loop.m:
%   th1_ref = -Kp0*th0 - Kd0*d(th0)
%   e       = th1_ref - th1
%   u       = Kp1*e + Ki1*int(e) - Kd1*d(th1)        (+ back-calculation anti-windup)
add_block('built-in/Subsystem', sys, 'Position', pos);
A = @(lib, name, varargin) add_block(lib, [sys '/' name], varargin{:});
L = @(a, b) add_line(sys, a, b, 'autorouting', 'smart');

A('built-in/Inport', 'x', 'Position', [20 133 50 147]);
A('simulink/Signal Routing/Selector', 'theta0', 'InputPortWidth', '4', 'Indices', '[1]', 'Position', [90 60 130 90]);
A('simulink/Signal Routing/Selector', 'theta1', 'InputPortWidth', '4', 'Indices', '[3]', 'Position', [90 190 130 220]);
L('x/1', 'theta0/1'); L('x/1', 'theta1/1');

add_filtered_derivative([sys '/d(theta0)'], 'x0(1)', [180 100 280 140]);
add_filtered_derivative([sys '/d(theta1)'], 'x0(3)', [180 250 280 290]);
L('theta0/1', 'd(theta0)/1'); L('theta1/1', 'd(theta1)/1');

% outer loop: arm PD -> pendulum reference
A('simulink/Math Operations/Gain', 'Kp0', 'Gain', 'c.pid.Kp0', 'Position', [330 60 380 90]);
A('simulink/Math Operations/Gain', 'Kd0', 'Gain', 'c.pid.Kd0', 'Position', [330 105 380 135]);
A('simulink/Math Operations/Sum', 'theta1_ref', 'Inputs', '--', 'IconShape', 'rectangular', 'Position', [420 65 450 130]);
L('theta0/1', 'Kp0/1'); L('d(theta0)/1', 'Kd0/1'); L('Kp0/1', 'theta1_ref/1'); L('Kd0/1', 'theta1_ref/2');

% inner loop: pendulum PID
A('simulink/Math Operations/Sum', 'e', 'Inputs', '+-', 'IconShape', 'rectangular', 'Position', [490 90 520 215]);
L('theta1_ref/1', 'e/1'); L('theta1/1', 'e/2');
A('simulink/Math Operations/Gain', 'Kp1', 'Gain', 'c.pid.Kp1', 'Position', [690 90 740 120]);
A('simulink/Math Operations/Sum', 'e + anti-windup', 'Inputs', '++', 'IconShape', 'rectangular', 'Position', [570 150 600 200]);
A('simulink/Continuous/Integrator', 'Integrator', 'InitialCondition', '0', 'Position', [630 160 660 190]);
A('simulink/Math Operations/Gain', 'Ki1', 'Gain', 'c.pid.Ki1', 'Position', [690 160 740 190]);
A('simulink/Math Operations/Gain', 'Kd1', 'Gain', 'c.pid.Kd1', 'Position', [690 255 740 285]);
A('simulink/Math Operations/Sum', 'u_raw', 'Inputs', '++-', 'IconShape', 'rectangular', 'Position', [790 95 820 285]);
L('e/1', 'Kp1/1'); L('e/1', 'e + anti-windup/1'); L('e + anti-windup/1', 'Integrator/1');
L('Integrator/1', 'Ki1/1'); L('d(theta1)/1', 'Kd1/1');
L('Kp1/1', 'u_raw/1'); L('Ki1/1', 'u_raw/2'); L('Kd1/1', 'u_raw/3');

% saturation + back-calculation: xi' = e + (u_sat - u_raw)/(Ki1*Tt)
A('simulink/Discontinuities/Saturation', 'Saturation', 'UpperLimit', 'p.tau_max', 'LowerLimit', '-p.tau_max', 'Position', [860 175 910 205]);
A('simulink/Math Operations/Sum', 'u_sat - u_raw', 'Inputs', '+-', 'IconShape', 'rectangular', 'Position', [860 330 890 380], 'Orientation', 'left');
A('simulink/Math Operations/Gain', 'Kaw', 'Gain', '1/(c.pid.Ki1*c.pid.Tt)', 'Position', [700 340 780 370], 'Orientation', 'left');
A('built-in/Outport', 'u', 'Position', [960 183 990 197]);
L('u_raw/1', 'Saturation/1'); L('Saturation/1', 'u/1');
L('Saturation/1', 'u_sat - u_raw/1'); L('u_raw/1', 'u_sat - u_raw/2');
L('u_sat - u_raw/1', 'Kaw/1'); L('Kaw/1', 'e + anti-windup/2');
end

function add_filtered_derivative(sys, icExpr, pos)
% d = N*(u - xf),  xf' = d,  xf(0) = initial angle  ->  N*s/(s+N) with no
% derivative kick at t = 0
add_block('built-in/Subsystem', sys, 'Position', pos);
add_block('built-in/Inport', [sys '/angle'], 'Position', [20 43 50 57]);
add_block('simulink/Math Operations/Sum', [sys '/Sum'], 'Inputs', '+-', 'IconShape', 'rectangular', 'Position', [90 40 120 100]);
add_block('simulink/Math Operations/Gain', [sys '/N'], 'Gain', 'c.pid.N', 'Position', [160 55 210 85]);
add_block('simulink/Continuous/Integrator', [sys '/Filter state'], 'InitialCondition', icExpr, ...
          'Position', [160 130 190 160], 'Orientation', 'left');
add_block('built-in/Outport', [sys '/rate'], 'Position', [270 63 300 77]);
add_line(sys, 'angle/1', 'Sum/1', 'autorouting', 'smart');
add_line(sys, 'Sum/1', 'N/1', 'autorouting', 'smart');
add_line(sys, 'N/1', 'rate/1', 'autorouting', 'smart');
add_line(sys, 'N/1', 'Filter state/1', 'autorouting', 'smart');
add_line(sys, 'Filter state/1', 'Sum/2', 'autorouting', 'smart');
end

% -------------------------------------------------------------------------
function add_simscape_plant(sys, pos)
% Simscape Multibody model of the Furuta pendulum.
%   in : tau [N.m] on the arm joint, tau_d [N.m] on the pendulum joint
%   out: x = [theta0; theta0_dot; theta1; theta1_dot]
%
% Frames: World z is vertical (gravity -z). The arm joint rotates about
% World z. At the arm tip a frame is rotated -90 deg about y so that its
% z axis points along -arm (the pendulum joint axis) and its x axis points
% up; the pendulum COM sits at +l1 along that x axis, so the joint angle is
% exactly theta1 (0 = upright, positive = leaning towards +theta0 motion).
add_block('built-in/Subsystem', sys, 'Position', pos);
RT = sprintf('sm_lib/Frames and\nTransforms/Rigid Transform');
A  = @(lib, name, varargin) add_block(lib, [sys '/' name], varargin{:});

A('built-in/Inport', 'tau',   'Position', [20 213 50 227]);
A('built-in/Inport', 'tau_d', 'Position', [20 373 50 387]);

A(sprintf('sm_lib/Frames and\nTransforms/World Frame'), 'World', 'Position', [150 40 190 80]);
A('sm_lib/Utilities/Mechanism Configuration', 'Mechanism Configuration', ...
  'GravityVector', '[0 0 -p.g]', 'Position', [150 100 190 140]);
A('nesl_utility/Solver Configuration', 'Solver Configuration', 'Position', [240 100 280 140]);

% arm joint: revolute about World z, torque input, senses q and w
A('sm_lib/Joints/Revolute Joint', 'Arm joint (theta0)', 'Position', [300 180 360 260]);
config_joint([sys '/Arm joint (theta0)'], 'p.b0', 'x0(1)', 'x0(2)');

% arm body: lumped inertia J0 about the motor axis (COM on the axis)
A(RT, 'To arm centre', 'TranslationMethod', 'StandardAxis', 'TranslationStandardAxis', '+X', ...
  'TranslationStandardOffset', 'p.L0/2', 'TranslationStandardOffsetUnits', 'm', 'Position', [430 100 470 140]);
A('sm_lib/Body Elements/Brick Solid', 'Arm (J0)', 'BrickDimensions', '[p.L0 0.02 0.01]', ...
  'InertiaType', 'Custom', 'Mass', '0.1', 'CenterOfMass', '[-p.L0/2 0 0]', ...
  'MomentsOfInertia', '[p.J0 p.J0 p.J0]', 'ProductsOfInertia', '[0 0 0]', ...
  'GraphicDiffuseColor', '[0.2 0.4 0.8]', 'Position', [530 100 570 140]);

% arm tip -> pendulum joint frame
A(RT, 'To arm tip', 'TranslationMethod', 'StandardAxis', 'TranslationStandardAxis', '+X', ...
  'TranslationStandardOffset', 'p.L0', 'TranslationStandardOffsetUnits', 'm', 'Position', [430 200 470 240]);
A(RT, 'Joint axis along -arm', 'RotationMethod', 'StandardAxis', 'RotationStandardAxis', '+Y', ...
  'RotationAngle', '-90', 'RotationAngleUnits', 'deg', 'Position', [530 200 570 240]);

% pendulum joint
A('sm_lib/Joints/Revolute Joint', 'Pendulum joint (theta1)', 'Position', [640 340 700 420]);
config_joint([sys '/Pendulum joint (theta1)'], 'p.b1', 'x0(3)', 'x0(4)');

% pendulum body: mass m1 at l1 from the pivot, inertia J1 about its COM
A(RT, 'To pendulum COM', 'TranslationMethod', 'StandardAxis', 'TranslationStandardAxis', '+X', ...
  'TranslationStandardOffset', 'p.l1', 'TranslationStandardOffsetUnits', 'm', 'Position', [770 340 810 380]);
A('sm_lib/Body Elements/Brick Solid', 'Pendulum (m1, J1)', 'BrickDimensions', '[2*p.l1 0.008 0.008]', ...
  'InertiaType', 'Custom', 'Mass', 'p.m1', 'CenterOfMass', '[0 0 0]', ...
  'MomentsOfInertia', '[1e-6*p.J1 p.J1 p.J1]', 'ProductsOfInertia', '[0 0 0]', ...
  'GraphicDiffuseColor', '[0.85 0.2 0.2]', 'Position', [870 340 910 380]);

% signal interfaces
A('nesl_utility/Simulink-PS Converter', 'tau to PS',   'Unit', 'N*m', 'Position', [100 212 120 228]);
A('nesl_utility/Simulink-PS Converter', 'tau_d to PS', 'Unit', 'N*m', 'Position', [100 372 120 388]);
names = {'th0', 'th0d', 'th1', 'th1d'};  units = {'rad', 'rad/s', 'rad', 'rad/s'};
for k = 1:4
    A('nesl_utility/PS-Simulink Converter', [names{k} ' to SL'], 'Unit', units{k}, ...
      'Position', [960 470 + 40*(k-1) 980 486 + 40*(k-1)]);
end
A('simulink/Signal Routing/Mux', 'Mux', 'Inputs', '4', 'Position', [1040 465 1045 625]);
A('built-in/Outport', 'x', 'Position', [1090 538 1120 552]);

% ---- physical connections ------------------------------------------------
P = @(name) get_param([sys '/' name], 'PortHandles');
frame = @(name) first_port(P(name));                     % single frame port of a body / world
pl = @(h1, h2) add_line(sys, h1, h2, 'autorouting', 'on');

ja = P('Arm joint (theta0)');   jp = P('Pendulum joint (theta1)');
w  = frame('World');
pl(w, frame('Mechanism Configuration'));
pl(w, frame('Solver Configuration'));
pl(w, ja.LConn(1));                                      % World -> arm joint base

t = P('To arm centre');  pl(ja.RConn(1), t.LConn(1));  pl(t.RConn(1), frame('Arm (J0)'));
t = P('To arm tip');     pl(ja.RConn(1), t.LConn(1));
r = P('Joint axis along -arm');  pl(t.RConn(1), r.LConn(1));
pl(r.RConn(1), jp.LConn(1));                             % -> pendulum joint base
t = P('To pendulum COM'); pl(jp.RConn(1), t.LConn(1));  pl(t.RConn(1), frame('Pendulum (m1, J1)'));

% actuation and sensing
c = P('tau to PS');    pl(c.RConn(1), ja.LConn(2));
c = P('tau_d to PS');  pl(c.RConn(1), jp.LConn(2));
src = [ja.RConn(2), ja.RConn(3), jp.RConn(2), jp.RConn(3)];   % q, w of each joint
for k = 1:4
    c = P([names{k} ' to SL']);
    pl(src(k), c.LConn(1));
    add_line(sys, [names{k} ' to SL/1'], sprintf('Mux/%d', k), 'autorouting', 'smart');
end
add_line(sys, 'tau/1',   'tau to PS/1');
add_line(sys, 'tau_d/1', 'tau_d to PS/1');
add_line(sys, 'Mux/1', 'x/1');
end

function config_joint(blk, damping, q0, w0)
set_param(blk, 'TorqueActuationMode', 'InputTorque', 'MotionActuationMode', 'ComputedMotion', ...
    'SensePosition', 'on', 'SenseVelocity', 'on', ...
    'DampingCoefficient', damping, 'DampingCoefficientUnits', 'N*m/(rad/s)', ...
    'PositionTargetSpecify', 'on', 'PositionTargetPriority', 'High', ...
    'PositionTargetValue', q0, 'PositionTargetValueUnits', 'rad', ...
    'VelocityTargetSpecify', 'on', 'VelocityTargetPriority', 'High', ...
    'VelocityTargetValue', w0, 'VelocityTargetValueUnits', 'rad/s');
end

function h = first_port(ph)
h = [ph.LConn, ph.RConn];
h = h(1);
end
