function make_models()
%MAKE_MODELS  (Re)creates Furuta_OpenLoop.slx and Furuta_ClosedLoop.slx.
%   You never need to run this unless a .slx file is lost: the models read
%   every number (p, x0, K, ctrl, ...) from the workspace.
%   Not part of the presentation.

root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
evalin('base', 'setup_workspace');
load_system('simulink'); load_system('sm_lib'); load_system('nesl_utility');
build_open_loop(root);
build_closed_loop(root);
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
finish_model(mdl, root, 4);
end

% =========================================================================
function build_closed_loop(root)
mdl = 'Furuta_ClosedLoop';
new_model(mdl);
L = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');

add_pid([mdl '/PID on theta1'], [300 60 440 120]);
add_block('simulink/Math Operations/Gain', [mdl '/State feedback  -K*x'], ...
          'Gain', '-K', 'Multiplication', 'Matrix(K*u)', 'Position', [300 170 440 230]);
add_block('simulink/Sources/Constant', [mdl '/ctrl (1 = PID, 2 = -Kx)'], 'Value', 'ctrl', ...
          'Position', [440 10 500 40]);
add_block('simulink/Signal Routing/Multiport Switch', [mdl '/Controller select'], ...
          'Inputs', '2', 'Position', [530 50 570 240]);
add_block('simulink/Discontinuities/Saturation', [mdl '/Motor limit'], ...
          'UpperLimit', 'p.tau_max', 'LowerLimit', '-p.tau_max', 'Position', [620 130 670 160]);
add_simscape_plant([mdl '/Furuta pendulum (Simscape)'], [730 105 900 185]);

L('ctrl (1 = PID, 2 = -Kx)/1', 'Controller select/1');
L('PID on theta1/1', 'Controller select/2');
L('State feedback  -K*x/1', 'Controller select/3');
L('Controller select/1', 'Motor limit/1');
L('Motor limit/1', 'Furuta pendulum (Simscape)/1');
L('Furuta pendulum (Simscape)/1', 'PID on theta1/1');
L('Furuta pendulum (Simscape)/1', 'State feedback  -K*x/1');

add_outputs(mdl, 'Furuta pendulum (Simscape)/1', 1000);
add_block('simulink/Sinks/To Workspace', [mdl '/log u'], 'VariableName', 'u', ...
          'SaveFormat', 'Array', 'Position', [700 20 760 40]);
add_block('simulink/Sinks/Scope', [mdl '/tau [N.m]'], 'Position', [790 15 820 45]);
L('Motor limit/1', 'log u/1');
L('Motor limit/1', 'tau [N.m]/1');
finish_model(mdl, root, 3);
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
function add_simscape_plant(sys, pos)
% Simscape Multibody Furuta pendulum.  in: tau [N.m]   out: x (4x1)
% World z is vertical. Arm joint rotates about z. At the arm tip the frame is
% turned -90 deg about y so the pendulum joint axis lies along the arm and the
% pendulum centre of mass sits at +l1 along the (upward) x axis -> theta1 = 0 upright.
add_block('built-in/Subsystem', sys, 'Position', pos);
RT = sprintf('sm_lib/Frames and\nTransforms/Rigid Transform');
A  = @(lib, name, varargin) add_block(lib, [sys '/' name], varargin{:});

A('built-in/Inport', 'tau', 'Position', [20 213 50 227]);
A(sprintf('sm_lib/Frames and\nTransforms/World Frame'), 'World', 'Position', [150 40 190 80]);
A('sm_lib/Utilities/Mechanism Configuration', 'Mechanism Configuration', ...
  'GravityVector', '[0 0 -p.g]', 'Position', [150 100 190 140]);
A('nesl_utility/Solver Configuration', 'Solver Configuration', 'Position', [240 100 280 140]);

A('sm_lib/Joints/Revolute Joint', 'Arm joint (theta0)', 'Position', [300 180 360 260]);
config_joint([sys '/Arm joint (theta0)'], 'x0(1)', 'x0(2)', true);
A(RT, 'To arm centre', 'TranslationMethod', 'StandardAxis', 'TranslationStandardAxis', '+X', ...
  'TranslationStandardOffset', 'p.L0/2', 'TranslationStandardOffsetUnits', 'm', 'Position', [430 100 470 140]);
A('sm_lib/Body Elements/Brick Solid', 'Arm (J0)', 'BrickDimensions', '[p.L0 0.02 0.01]', ...
  'InertiaType', 'Custom', 'Mass', '0.1', 'CenterOfMass', '[-p.L0/2 0 0]', ...
  'MomentsOfInertia', '[p.J0 p.J0 p.J0]', 'ProductsOfInertia', '[0 0 0]', ...
  'GraphicDiffuseColor', '[0.2 0.4 0.8]', 'Position', [530 100 570 140]);
A(RT, 'To arm tip', 'TranslationMethod', 'StandardAxis', 'TranslationStandardAxis', '+X', ...
  'TranslationStandardOffset', 'p.L0', 'TranslationStandardOffsetUnits', 'm', 'Position', [430 200 470 240]);
A(RT, 'Turn joint axis', 'RotationMethod', 'StandardAxis', 'RotationStandardAxis', '+Y', ...
  'RotationAngle', '-90', 'RotationAngleUnits', 'deg', 'Position', [530 200 570 240]);
A('sm_lib/Joints/Revolute Joint', 'Pendulum joint (theta1)', 'Position', [640 340 700 420]);
config_joint([sys '/Pendulum joint (theta1)'], 'x0(3)', 'x0(4)', false);
A(RT, 'To pendulum COM', 'TranslationMethod', 'StandardAxis', 'TranslationStandardAxis', '+X', ...
  'TranslationStandardOffset', 'p.l1', 'TranslationStandardOffsetUnits', 'm', 'Position', [770 340 810 380]);
A('sm_lib/Body Elements/Brick Solid', 'Pendulum (m1, J1)', 'BrickDimensions', '[2*p.l1 0.008 0.008]', ...
  'InertiaType', 'Custom', 'Mass', 'p.m1', 'CenterOfMass', '[0 0 0]', ...
  'MomentsOfInertia', '[1e-6*p.J1 p.J1 p.J1]', 'ProductsOfInertia', '[0 0 0]', ...
  'GraphicDiffuseColor', '[0.85 0.2 0.2]', 'Position', [870 340 910 380]);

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
t = P('To arm centre');  pl(ja.RConn(1), t.LConn(1));  pl(t.RConn(1), frame('Arm (J0)'));
t = P('To arm tip');     pl(ja.RConn(1), t.LConn(1));
r = P('Turn joint axis'); pl(t.RConn(1), r.LConn(1));  pl(r.RConn(1), jp.LConn(1));
t = P('To pendulum COM'); pl(jp.RConn(1), t.LConn(1));  pl(t.RConn(1), frame('Pendulum (m1, J1)'));
cv = P('tau to PS');  pl(cv.RConn(1), ja.LConn(2));
src = [ja.RConn(2), ja.RConn(3), jp.RConn(2), jp.RConn(3)];   % sensed q, w of each joint
for k = 1:4
    cv = P([names{k} ' to SL']);
    pl(src(k), cv.LConn(1));
    add_line(sys, [names{k} ' to SL/1'], sprintf('Mux/%d', k), 'autorouting', 'smart');
end
add_line(sys, 'tau/1', 'tau to PS/1');
add_line(sys, 'Mux/1', 'x/1');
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
