function make_models()
%MAKE_MODELS  (Re)creates Furuta_OpenLoop.slx, Furuta_ClosedLoop.slx and Furuta_SwingUp.slx.
%   You never need to run this unless a .slx file is lost: the models read
%   every number (p, x0, K, ctrl, ...) from the workspace.
%   Not part of the presentation.

root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
evalin('base', 'setup_workspace');
load_system('simulink'); load_system('sm_lib'); load_system('nesl_utility');
build_open_loop(root);
build_closed_loop(root);
build_swingup(root);
fprintf('Models written to %s\n', root);
end

% =========================================================================
function build_open_loop(root)
mdl = 'Furuta_OpenLoop';
new_model(mdl);
add_block('simulink/Sources/Constant', [mdl '/Motor torque tau'], 'Value', 'tau_in', ...
          'Position', [60 85 130 115]);
add_simscape_plant([mdl '/Furuta pendulum (Simscape)'], [220 60 400 140]);
add_line(mdl, 'Motor torque tau/1', 'Furuta pendulum (Simscape)/1');
add_outputs(mdl, 'Furuta pendulum (Simscape)/1', 520);
note(mdl, ['Furuta_OpenLoop  -  Milestone 1: open-loop validation of the Simscape plant\n' ...
           'Variables (p, x0, tau_in) come from setup_workspace.m, run automatically when the model opens (PreLoadFcn).'], ...
     [60 -60 760 -20], 'white');
note(mdl, ['INPUT: a constant motor torque tau_in (0 = free motion).\n' ...
           'M1_model.m runs this model and compares it with our Lagrange\n' ...
           'equations (furuta_eom.m) and the linear TA model.'], [0 330 400 390], 'lightBlue');
note(mdl, ['PLANT: Simscape Multibody model built from our CAD (cad/furuta.urdf).\n' ...
           'Output x = [theta0; theta0''; theta1; theta1''] in rad, rad/s. theta1 = 0 is upright.'], ...
     [420 330 900 380], 'lightBlue');
note(mdl, 'DATA LOGGING: out.x, and scopes of\nthe two angles in degrees.', [920 330 1150 370], 'lightBlue');
finish_model(mdl, root, 4);
end

% =========================================================================
function build_closed_loop(root)
mdl = 'Furuta_ClosedLoop';
new_model(mdl);
L = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');

add_pid([mdl '/PID on theta1'], [300 40 440 100]);
add_block('simulink/Math Operations/Gain', [mdl '/Pole placement  -Kpp*x'], ...
          'Gain', '-c.pp.K', 'Multiplication', 'Matrix(K*u)', 'Position', [300 140 440 200]);
add_block('simulink/Math Operations/Gain', [mdl '/LQR  -Klqr*x'], ...
          'Gain', '-c.lqr.K', 'Multiplication', 'Matrix(K*u)', 'Position', [300 240 440 300]);
add_block('simulink/Sources/Constant', [mdl '/ctrl (1 PID, 2 PP, 3 LQR)'], 'Value', 'ctrl', ...
          'Position', [440 -60 500 -30], 'NamePlacement', 'alternate');
add_block('simulink/Signal Routing/Multiport Switch', [mdl '/Controller select'], ...
          'Inputs', '3', 'Position', [530 30 570 320]);
add_block('simulink/Discontinuities/Saturation', [mdl '/Torque limit'], ...
          'UpperLimit', 'p.tau_max', 'LowerLimit', '-p.tau_max', 'Position', [610 160 660 190]);
add_motor([mdl '/DC motor GA25-370'], [700 150 820 230]);
add_simscape_plant([mdl '/Furuta pendulum (Simscape)'], [880 150 1050 230]);

L('ctrl (1 PID, 2 PP, 3 LQR)/1', 'Controller select/1');
L('PID on theta1/1', 'Controller select/2');
L('Pole placement  -Kpp*x/1', 'Controller select/3');
L('LQR  -Klqr*x/1', 'Controller select/4');
L('Controller select/1', 'Torque limit/1');
L('Torque limit/1', 'DC motor GA25-370/1');
L('DC motor GA25-370/1', 'Furuta pendulum (Simscape)/1');
L('Furuta pendulum (Simscape)/1', 'DC motor GA25-370/2');
L('Furuta pendulum (Simscape)/1', 'PID on theta1/1');
L('Furuta pendulum (Simscape)/1', 'Pole placement  -Kpp*x/1');
L('Furuta pendulum (Simscape)/1', 'LQR  -Klqr*x/1');

add_outputs(mdl, 'Furuta pendulum (Simscape)/1', 1150);
add_motor_logs(mdl, 'DC motor GA25-370', 860);
note(mdl, ['Furuta_ClosedLoop  -  Milestone 2: balancing the pendulum upright with PID, pole placement or LQR\n' ...
           'Variables (p, c, x0, ctrl) come from setup_workspace.m, run automatically when the model opens (PreLoadFcn).'], ...
     [0 -140 900 -100], 'white');
note(mdl, ['CONTROLLERS (designed in controllers.m): each reads the state x and outputs a torque command [N.m].\n' ...
           '1) PID on theta1 only   2) pole placement  u = -Kpp*x   3) LQR  u = -Klqr*x.\n' ...
           'ctrl (1, 2 or 3) picks which one drives the motor.'], [0 380 520 440], 'lightBlue');
note(mdl, ['ACTUATOR: the command is clipped to +-0.2 N.m (Torque limit), then the\n' ...
           'GA25-370 DC motor model turns it into a voltage and back into shaft torque,\n' ...
           'minus the back-EMF braking b_m*theta0''.'], ...
     [560 380 1000 440], 'lightBlue');
note(mdl, ['PLANT: Simscape Multibody model from our CAD (cad/furuta.urdf).\n' ...
           'x = [theta0; theta0''; theta1; theta1''], theta1 = 0 upright.\n' ...
           'x is fed back to the controllers and to the motor.'], [1040 380 1460 440], 'lightBlue');
note(mdl, ['DATA LOGGING: out.x (state), out.u (motor torque), out.V (motor voltage);\n' ...
           'scopes show the angles in degrees, the torque and the voltage.'], [860 -70 1300 -30], 'lightBlue');
finish_model(mdl, root, 3);
end

% =========================================================================
function build_swingup(root)
% Starts hanging, swings up by energy pumping, then balances with LQR.
mdl = 'Furuta_SwingUp';
new_model(mdl);
L = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');
blk = [mdl '/Swing-up + LQR'];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', [300 95 440 165]);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
ch.Script = sprintf(['function tau = controller(x, sw)\n' ...
    '%% Swing up from hanging, then balance with LQR (see swingup_controller.m)\n' ...
    'tau = swingup_controller(x, sw);\n']);
d = ch.find('-isa', 'Stateflow.Data', 'Name', 'sw');  d.Scope = 'Parameter';
set_param(blk, 'SystemSampleTime', '1e-3');   % digital controller: runs every 1 ms (1 kHz), like a microcontroller
add_block('simulink/Discontinuities/Saturation', [mdl '/Torque limit'], ...
          'UpperLimit', 'p.tau_max', 'LowerLimit', '-p.tau_max', 'Position', [500 115 550 145]);
add_motor([mdl '/DC motor GA25-370'], [590 100 710 180]);
add_simscape_plant([mdl '/Furuta pendulum (Simscape)'], [770 100 940 180], 'x0_swing');
L('Swing-up + LQR/1', 'Torque limit/1');
L('Torque limit/1', 'DC motor GA25-370/1');
L('DC motor GA25-370/1', 'Furuta pendulum (Simscape)/1');
L('Furuta pendulum (Simscape)/1', 'DC motor GA25-370/2');
L('Furuta pendulum (Simscape)/1', 'Swing-up + LQR/1');
add_outputs(mdl, 'Furuta pendulum (Simscape)/1', 1050);
add_motor_logs(mdl, 'DC motor GA25-370', 760);
note(mdl, ['Furuta_SwingUp  -  bonus: swing up from hanging, then balance with the Milestone 2 LQR\n' ...
           'Variables (p, x0_swing, sw) come from setup_workspace.m (PreLoadFcn). The pendulum starts hanging at 179 deg.'], ...
     [200 -120 1000 -80], 'white');
note(mdl, ['HYBRID CONTROLLER (swingup_controller.m, runs every 1 ms):\n' ...
           'SWING mode pumps energy E into the pendulum; within 20 deg of upright it switches to\n' ...
           'BALANCE mode (LQR); past 45 deg it falls back to SWING.'], [200 330 700 390], 'lightBlue');
note(mdl, ['ACTUATOR and PLANT: the same torque limit, GA25-370 motor model and CAD Simscape plant\n' ...
           'as Furuta_ClosedLoop.slx. DATA LOGGING: out.x, out.u, out.V.'], [740 330 1240 370], 'lightBlue');
finish_model(mdl, root, 6);
end

% =========================================================================
function add_motor(sys, pos)
% GA25-370 DC motor + driver.  in: tau_cmd [N.m], x (for theta0')   out: tau [N.m], V [V]
%   V   = R/Kt*tau_cmd, limited to +-12 V        (driver)
%   tau = Kt*(V - Ke*theta0')/R                   (motor, at the gearbox output)
add_block('built-in/Subsystem', sys, 'Position', pos);
A = @(lib, name, varargin) add_block(lib, [sys '/' name], varargin{:});
L = @(a, b) add_line(sys, a, b, 'autorouting', 'smart');
A('built-in/Inport', 'tau_cmd', 'Position', [20 43 50 57]);
A('built-in/Inport', 'x', 'Position', [20 153 50 167]);
A('simulink/Math Operations/Gain', 'Driver: torque to volts', 'Gain', 'p.motor.R/p.motor.Kt', 'Position', [90 35 150 65]);
A('simulink/Discontinuities/Saturation', 'Supply +-12 V', 'UpperLimit', 'p.motor.V', ...
  'LowerLimit', '-p.motor.V', 'Position', [190 35 240 65]);
A('simulink/Signal Routing/Selector', 'theta0_dot', 'InputPortWidth', '4', 'Indices', '2', 'Position', [90 145 130 175]);
A('simulink/Math Operations/Gain', 'Back-EMF Ke', 'Gain', 'p.motor.Ke', 'Position', [170 145 230 175]);
A('simulink/Math Operations/Sum', 'V - Ke*w', 'Inputs', '+-', 'Position', [290 40 320 70], 'ShowName', 'off');
A('simulink/Math Operations/Gain', 'Current (Ohm law)', 'Gain', '1/p.motor.R', 'Position', [360 40 420 70]);
A('simulink/Math Operations/Gain', 'Torque Kt', 'Gain', 'p.motor.Kt', 'Position', [460 40 520 70]);
A('built-in/Outport', 'tau', 'Position', [570 48 600 62]);
A('built-in/Outport', 'V', 'Position', [570 108 600 122]);
L('tau_cmd/1', 'Driver: torque to volts/1'); L('Driver: torque to volts/1', 'Supply +-12 V/1');
L('Supply +-12 V/1', 'V - Ke*w/1'); L('Supply +-12 V/1', 'V/1');
L('x/1', 'theta0_dot/1'); L('theta0_dot/1', 'Back-EMF Ke/1'); L('Back-EMF Ke/1', 'V - Ke*w/2');
L('V - Ke*w/1', 'Current (Ohm law)/1'); L('Current (Ohm law)/1', 'Torque Kt/1'); L('Torque Kt/1', 'tau/1');
note(sys, ['GA25-370 DC motor + driver (params.m, section 3), all at the gearbox output shaft:\n' ...
           'driver  V = (R/Kt)*tau_cmd, limited to the 12 V supply\n' ...
           'motor   i = (V - Ke*theta0'')/R,   tau = Kt*i = tau_cmd - b_m*theta0''   (b_m = Kt*Ke/R)'], ...
     [20 220 600 280], 'lightBlue');
end

function add_motor_logs(mdl, motor, x)
% log the motor torque as "u" and the voltage as "V", with scopes
L = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');
add_block('simulink/Sinks/To Workspace', [mdl '/log u'], 'VariableName', 'u', ...
          'SaveFormat', 'Array', 'Position', [x 10 x+60 30]);
add_block('simulink/Sinks/Scope', [mdl '/tau [N.m]'], 'Position', [x+90 5 x+120 35]);
add_block('simulink/Sinks/To Workspace', [mdl '/log V'], 'VariableName', 'V', ...
          'SaveFormat', 'Array', 'Position', [x 270 x+60 290]);
add_block('simulink/Sinks/Scope', [mdl '/motor voltage [V]'], 'Position', [x+90 265 x+120 295]);
L([motor '/1'], 'log u/1');  L([motor '/1'], 'tau [N.m]/1');
L([motor '/2'], 'log V/1');  L([motor '/2'], 'motor voltage [V]/1');
end

% =========================================================================
function add_pid(sys, pos)
% tau = Kp*theta1 + Ki*integral(theta1) + Kd*theta1_dot
add_block('built-in/Subsystem', sys, 'Position', pos);
A = @(lib, name, varargin) add_block(lib, [sys '/' name], varargin{:});
L = @(a, b) add_line(sys, a, b, 'autorouting', 'smart');
A('built-in/Inport', 'x', 'Position', [20 103 50 117]);
A('simulink/Signal Routing/Selector', 'theta1', 'InputPortWidth', '4', 'Indices', '3', 'Position', [100 50 140 80]);
A('simulink/Signal Routing/Selector', 'theta1_dot', 'InputPortWidth', '4', 'Indices', '4', 'Position', [100 170 140 200]);
A('simulink/Continuous/Integrator', 'Integral', 'Position', [200 110 230 140]);
A('simulink/Math Operations/Gain', 'Kp', 'Gain', 'c.pid.Kp', 'Position', [290 50 340 80]);
A('simulink/Math Operations/Gain', 'Ki', 'Gain', 'c.pid.Ki', 'Position', [290 110 340 140]);
A('simulink/Math Operations/Gain', 'Kd', 'Gain', 'c.pid.Kd', 'Position', [290 170 340 200]);
A('simulink/Math Operations/Sum', 'Sum', 'Inputs', '+++', 'Position', [400 100 430 150]);
A('built-in/Outport', 'tau', 'Position', [480 118 510 132]);
L('x/1', 'theta1/1'); L('x/1', 'theta1_dot/1');
L('theta1/1', 'Kp/1'); L('theta1/1', 'Integral/1'); L('Integral/1', 'Ki/1');
L('theta1_dot/1', 'Kd/1');
L('Kp/1', 'Sum/1'); L('Ki/1', 'Sum/2'); L('Kd/1', 'Sum/3'); L('Sum/1', 'tau/1');
note(sys, ['PID on the pendulum angle only:  tau = Kp*theta1 + Ki*integral(theta1) + Kd*theta1''\n' ...
           'The reference is theta1 = 0 (upright), so the error is theta1 itself. theta1'' is measured,\n' ...
           'so no derivative block is needed. Gains: controllers.m, section 1.'], [20 230 520 290], 'lightBlue');
end

function add_outputs(mdl, src, x)
% log the state as "x" and show theta0, theta1 on scopes (in degrees)
L = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');
add_block('simulink/Sinks/To Workspace', [mdl '/log x'], 'VariableName', 'x', ...
          'SaveFormat', 'Array', 'Position', [x 40 x+60 60]);
add_block('simulink/Math Operations/Gain', [mdl '/rad to deg'], 'Gain', '180/pi', ...
          'Position', [x 120 x+40 150]);
add_block('simulink/Signal Routing/Demux', [mdl '/Demux'], 'Outputs', '4', 'Position', [x+80 90 x+85 270]);
add_block('simulink/Sinks/Scope', [mdl '/theta0 arm [deg]'], 'Position', [x+150 95 x+180 125]);
add_block('simulink/Sinks/Terminator', [mdl '/T2'], 'Position', [x+150 145 x+165 160]);
add_block('simulink/Sinks/Scope', [mdl '/theta1 pendulum [deg]'], 'Position', [x+150 185 x+180 215]);
add_block('simulink/Sinks/Terminator', [mdl '/T4'], 'Position', [x+150 240 x+165 255]);
L(src, 'log x/1'); L(src, 'rad to deg/1'); L('rad to deg/1', 'Demux/1');
L('Demux/1', 'theta0 arm [deg]/1'); L('Demux/2', 'T2/1');
L('Demux/3', 'theta1 pendulum [deg]/1'); L('Demux/4', 'T4/1');
end

function note(sys, txt, pos, col)
% Add a comment box (annotation) to a model or subsystem
a = Simulink.Annotation(sys, sprintf(txt));
a.Interpreter = 'off';  a.HorizontalAlignment = 'left';  a.FontSize = 10;
a.FixedWidth = 'on';  a.Position = pos;
if strcmp(col, 'lightBlue'), col = '[0.86, 0.93, 1.0]'; end    % light blue
a.BackgroundColor = col;
end

function new_model(mdl)
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
end

function finish_model(mdl, root, stopTime)
set_param(mdl, 'Solver', 'ode45', 'RelTol', '1e-8', 'AbsTol', '1e-10', 'MaxStep', '1e-3', ...
          'StopTime', num2str(stopTime), 'PreLoadFcn', 'setup_workspace', ...
          'ReturnWorkspaceOutputs', 'on');
save_system(mdl, fullfile(root, [mdl '.slx']));
close_system(mdl, 0);
end

% -------------------------------------------------------------------------
function add_simscape_plant(sys, pos, x0name)
if nargin < 3, x0name = 'x0'; end            % workspace variable with the initial state
% Simscape Multibody Furuta pendulum.  in: tau [N.m]   out: x (4x1)
% Same frames, meshes and inertias as cad/furuta.urdf (all numbers come from p).
% World z is vertical. Arm joint rotates about z, the pendulum joint about the
% arm's long axis at the pivot hole; theta1 = 0 is upright.
add_block('built-in/Subsystem', sys, 'Position', pos);
RT = sprintf('sm_lib/Frames and\nTransforms/Rigid Transform');
A  = @(lib, name, varargin) add_block(lib, [sys '/' name], varargin{:});

A('built-in/Inport', 'tau', 'Position', [20 213 50 227]);
A(sprintf('sm_lib/Frames and\nTransforms/World Frame'), 'World', 'Position', [150 40 190 80]);
A('sm_lib/Utilities/Mechanism Configuration', 'Mechanism Configuration', ...
  'GravityVector', '[0 0 -p.g]', 'Position', [150 100 190 140]);
A('nesl_utility/Solver Configuration', 'Solver Configuration', 'Position', [240 100 280 140]);

FS = @(name, file, b, col, pos) A('sm_lib/Body Elements/File Solid', name, ...
  'ExtGeomFileName', file, 'UnitType', 'Custom', 'ExtGeomFileUnits', 'm', 'InertiaType', 'Custom', ...
  'Mass', [b '.m'], 'CenterOfMass', [b '.com'], 'MomentsOfInertia', [b '.I'], ...
  'ProductsOfInertia', [b '.P'], 'GraphicDiffuseColor', col, 'Position', pos);

% base (fixed to the world, only for the picture)
A('sm_lib/Body Elements/File Solid', 'Base (CAD)', 'ExtGeomFileName', 'cad/meshes/base_link.STL', ...
  'UnitType', 'Custom', 'ExtGeomFileUnits', 'm', 'InertiaType', 'PointMass', 'Mass', '0.3', ...
  'GraphicDiffuseColor', '[0.8 0.8 0.8]', 'Position', [300 20 340 60]);
% motor joint about the vertical (world z) axis, then the URDF origin of the arm link
A('sm_lib/Joints/Revolute Joint', 'Arm joint (theta0)', 'Position', [300 180 360 260]);
config_joint([sys '/Arm joint (theta0)'], [x0name '(1)'], [x0name '(2)'], true);
A(RT, 'URDF arm origin', 'TranslationMethod', 'Cartesian', ...
  'TranslationCartesianOffset', '[0 0 0.141]', 'TranslationCartesianOffsetUnits', 'm', ...
  'RotationMethod', 'RotationSequence', 'RotationSequenceAxes', 'BaseAxes', 'RotationSequence', 'XYZ', ...
  'RotationSequenceAngles', '[1.5708 0 0.83085]', 'RotationSequenceAnglesUnits', 'rad', ...
  'Position', [430 100 470 140]);
FS('Arm L1 (CAD)', 'cad/meshes/L1.STL', 'p.arm', '[0.2 0.4 0.8]', [530 100 570 140]);
% pendulum joint at the pivot hole, about the arm's long axis (L1 z axis), 0 = upright
A(RT, 'To pendulum pivot', 'TranslationMethod', 'Cartesian', ...
  'TranslationCartesianOffset', 'p.pivot', 'TranslationCartesianOffsetUnits', 'm', ...
  'Position', [530 200 570 240]);
A('sm_lib/Joints/Revolute Joint', 'Pendulum joint (theta1)', 'Position', [640 340 700 420]);
config_joint([sys '/Pendulum joint (theta1)'], [x0name '(3)'], [x0name '(4)'], false);
FS('Pendulum L2 (CAD)', 'cad/meshes/L2.STL', 'p.pend', '[0.85 0.2 0.2]', [770 340 810 380]);

A('nesl_utility/Simulink-PS Converter', 'tau to PS', 'Unit', 'N*m', 'Position', [100 212 120 228]);
names = {'th0', 'th0d', 'th1', 'th1d'};  units = {'rad', 'rad/s', 'rad', 'rad/s'};
for k = 1:4
    A('nesl_utility/PS-Simulink Converter', [names{k} ' to SL'], 'Unit', units{k}, ...
      'Position', [960 470 + 40*(k-1) 980 486 + 40*(k-1)]);
end
A('simulink/Signal Routing/Mux', 'Mux', 'Inputs', '4', 'Position', [1040 465 1045 625]);
A('built-in/Outport', 'x', 'Position', [1090 538 1120 552]);

P = @(name) get_param([sys '/' name], 'PortHandles');
frame = @(name) first_port(P(name));
pl = @(h1, h2) add_line(sys, h1, h2, 'autorouting', 'on');
ja = P('Arm joint (theta0)');   jp = P('Pendulum joint (theta1)');
w  = frame('World');
pl(w, frame('Mechanism Configuration'));  pl(w, frame('Solver Configuration'));
pl(w, ja.LConn(1));
pl(w, frame('Base (CAD)'));
t = P('URDF arm origin');   pl(ja.RConn(1), t.LConn(1));  pl(t.RConn(1), frame('Arm L1 (CAD)'));
r = P('To pendulum pivot'); pl(t.RConn(1), r.LConn(1));   pl(r.RConn(1), jp.LConn(1));
pl(jp.RConn(1), frame('Pendulum L2 (CAD)'));
cv = P('tau to PS');  pl(cv.RConn(1), ja.LConn(2));
src = [ja.RConn(2), ja.RConn(3), jp.RConn(2), jp.RConn(3)];   % sensed q, w of each joint
for k = 1:4
    cv = P([names{k} ' to SL']);
    pl(src(k), cv.LConn(1));
    add_line(sys, [names{k} ' to SL/1'], sprintf('Mux/%d', k), 'autorouting', 'smart');
end
add_line(sys, 'tau/1', 'tau to PS/1');
add_line(sys, 'Mux/1', 'x/1');
note(sys, ['Simscape Multibody plant, built from cad/furuta.urdf (same frames, meshes and inertias).\n' ...
           'World z is vertical. Arm joint (theta0) = motor shaft, torque input tau.\n' ...
           'Pendulum joint (theta1) = free pivot at the end of the arm; theta1 = 0 is upright.\n' ...
           'Masses and inertias come from p.arm and p.pend (params.m). Output x = [theta0; theta0''; theta1; theta1''].'], ...
     [20 -120 700 -40], 'lightBlue');
end

function config_joint(blk, q0, w0, actuated)
if actuated, set_param(blk, 'TorqueActuationMode', 'InputTorque'); end
set_param(blk, 'MotionActuationMode', 'ComputedMotion', ...
    'SensePosition', 'on', 'SenseVelocity', 'on', ...
    'PositionTargetSpecify', 'on', 'PositionTargetPriority', 'High', ...
    'PositionTargetValue', q0, 'PositionTargetValueUnits', 'rad', ...
    'VelocityTargetSpecify', 'on', 'VelocityTargetPriority', 'High', ...
    'VelocityTargetValue', w0, 'VelocityTargetValueUnits', 'rad/s');
end

function h = first_port(ph)
h = [ph.LConn, ph.RConn];
h = h(1);
end
