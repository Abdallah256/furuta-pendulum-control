function make_models(what)
%MAKE_MODELS  (Re)creates the Simulink models.
%   make_models        all of them
%   make_models('M3')  only the Milestone 3 ones: Furuta_Controller_Lib.slx (controller +
%                      Stateflow supervisor) and Furuta_M3_Sim.slx
%   You never need to run this unless a .slx file is lost: the models read
%   every number (p, x0, K, ctrl, ...) from the workspace.
%   Not part of the presentation.
if nargin < 1, what = 'all'; end

root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
evalin('base', 'setup_workspace');
load_system('simulink'); load_system('sm_lib'); load_system('nesl_utility');
if strcmp(what, 'all')
    build_open_loop(root);
    build_closed_loop(root);
end
build_controller_lib(root);
build_m3_sim(root);
try                                        % needs the Simulink Support Package for Arduino Hardware (ESP32)
    build_m3_hil(root);
catch e
    if bdIsLoaded('Furuta_M3_HIL'), close_system('Furuta_M3_HIL', 0); end
    warning('Furuta_M3_HIL.slx not built: %s', e.message);
end
fprintf('Models written to %s\n', root);
end

% =========================================================================
function build_m3_hil(root)
% Milestone 3 on the real rig: the shared controller block on an ESP32, with
% the encoders, the L298N driver, the e-stop pin and the serial link to the dashboard.
mdl = 'Furuta_M3_HIL';
new_model(mdl);
hw = evalin('base', 'hw');  pin = hw.pin;
Ts = num2str(hw.Ts);
set_param(mdl, 'HardwareBoard', 'ESP32-WROOM (Arduino Compatible)');   % first: the I/O blocks check pins against it
L = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');
A = @(src, name, varargin) add_block(src, [mdl '/' name], varargin{:});
load_system('arduinolib');
load_system(fullfile(root, 'Furuta_Controller_Lib.slx'));
set_param(0, 'CurrentSystem', mdl);   % the I/O blocks check their pins against the CURRENT model's board

% --- sensors: encoder counts -> angles (theta1 = pi at power-on: switch on with the pendulum hanging)
% (the package's Encoder block only accepts Arduino Mega pins, so we decode the encoders ourselves)
add_quad_encoder(mdl, 'Arm encoder', pin.enc0, 'count0', Ts, [40 40 140 90]);
add_quad_encoder(mdl, 'Pendulum encoder', pin.enc1, 'count1', Ts, [40 140 140 190]);
A('simulink/Signal Attributes/Data Type Conversion', 'to double 0', 'OutDataTypeStr', 'double', 'Position', [170 50 210 80]);
A('simulink/Signal Attributes/Data Type Conversion', 'to double 1', 'OutDataTypeStr', 'double', 'Position', [170 150 210 180]);
A('simulink/Math Operations/Gain', 'counts to rad (arm)', 'Gain', 'hw.dir0*2*pi/hw.cpr0', 'Position', [240 50 300 80]);
A('simulink/Math Operations/Gain', 'counts to rad (pendulum)', 'Gain', 'hw.dir1*2*pi/hw.cpr1', 'Position', [240 150 300 180]);
A('simulink/Math Operations/Bias', '+pi (starts hanging)', 'Bias', 'pi', 'Position', [330 150 370 180]);
L('Arm encoder/1', 'to double 0/1');  L('to double 0/1', 'counts to rad (arm)/1');
L('Pendulum encoder/1', 'to double 1/1');  L('to double 1/1', 'counts to rad (pendulum)/1');
L('counts to rad (pendulum)/1', '+pi (starts hanging)/1');

% --- commands from the dashboard (0xA5, flags, ctrl) and the e-stop pin
A('arduinolib/Serial Receive', 'Commands from dashboard', 'portNumber', '0', 'DataType', 'uint8', ...
  'Header', '165', 'Datalength', '2', 'SampleTime', '0.02', 'Position', [40 260 160 320]);
A('arduinolib/Digital Input', 'E-stop pin', 'pinNumber', num2str(pin.estop), 'mode', 'Input Pullup', ...
  'SampleTime', Ts, 'Position', [40 360 140 400]);
A('simulink/User-Defined Functions/MATLAB Function', 'Decode commands', 'Position', [220 260 360 400]);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Decode commands']);
ch.Script = sprintf([ ...
 'function [start, estop, ctrl] = decode(data, status, estop_pin)\n' ...
 '%% data = [flags ctrl] from the dashboard; flags bit 0 = start, bit 1 = e-stop.\n' ...
 '%% The e-stop pin is pulled up: the (normally closed) button to GND opens -> 1.\n' ...
 '%% A broken wire also reads 1, so it fails safe.\n' ...
 'persistent s e c\n' ...
 'if isempty(s), s = 0; e = 0; c = 3; end      %% power-on: IDLE, LQR\n' ...
 'if status == 1                               %% a complete new command arrived\n' ...
 '    s = double(bitand(data(1), uint8(1)) > 0);\n' ...
 '    e = double(bitand(data(1), uint8(2)) > 0);\n' ...
 '    if data(2) >= 1 && data(2) <= 3, c = double(data(2)); end\n' ...
 'end\n' ...
 'start = s;  estop = double(e > 0 || estop_pin > 0);  ctrl = c;\n']);
A('simulink/Signal Attributes/Rate Transition', 'RT cmd', 'OutPortSampleTime', Ts, 'Position', [400 260 430 290]);
A('simulink/Signal Attributes/Rate Transition', 'RT ctrl', 'OutPortSampleTime', Ts, 'Position', [400 340 430 370]);
L('Commands from dashboard/1', 'Decode commands/1');  L('Commands from dashboard/2', 'Decode commands/2');
L('E-stop pin/1', 'Decode commands/3');
L('Decode commands/1', 'RT cmd/1');  L('Decode commands/3', 'RT ctrl/1');

% --- the shared controller
add_block('Furuta_Controller_Lib/Furuta controller', [mdl '/Furuta controller'], 'Position', [520 60 700 260]);
L('counts to rad (arm)/1', 'Furuta controller/1');
L('+pi (starts hanging)/1', 'Furuta controller/2');
L('RT cmd/1', 'Furuta controller/3');
L('Decode commands/2', 'Furuta controller/4');
L('RT ctrl/1', 'Furuta controller/5');

% --- actuator: torque -> voltage -> L298N (PWM magnitude on ENA, direction on IN1/IN2)
A('simulink/Math Operations/Gain', 'torque to volts (R over Kt)', 'Gain', 'hw.dirm*p.motor.R/p.motor.Kt', 'Position', [780 60 850 90]);
A('simulink/Discontinuities/Dead Zone', 'off below Vmin', 'LowerValue', '-hw.Vmin', 'UpperValue', 'hw.Vmin', ...
  'Position', [860 60 880 90]);    % tiny commands -> motor off (no stalled hum near u = 0)
A('simulink/Math Operations/Abs', '|V|', 'Position', [890 30 920 60]);
% friction compensation: static (breakaway) voltage V0 while the arm is still, the lower
% kinetic voltage V0k once it moves faster than wmove (static vs kinetic friction)
A('simulink/Signal Routing/Selector', 'theta0 dot', 'InputPortWidth', '4', 'Indices', '2', 'Position', [780 -60 820 -30]);
A('simulink/Math Operations/Abs', '|theta0 dot|', 'Position', [840 -60 870 -30]);
A('simulink/Sources/Constant', 'V0k (moving)', 'Value', 'hw.V0k', 'Position', [840 -110 880 -90]);
A('simulink/Sources/Constant', 'V0 (still)', 'Value', 'hw.V0', 'Position', [840 -20 880 0]);
A('simulink/Signal Routing/Switch', 'arm moving?', 'Criteria', 'u2 >= Threshold', 'Threshold', 'hw.wmove', ...
  'Position', [900 -80 930 -20]);
A('simulink/Math Operations/Sum', '+ start voltage V0', 'Inputs', '++', 'Position', [925 30 945 60]);
% V5: the start voltage fades in over the first hw.Vramp volts of |V| (was a full V0 step at every
% zero crossing of the torque = a 2*V0 = 6.6 V jolt each time the command changed sign)
A('simulink/Math Operations/Gain', '|V| over Vramp', 'Gain', '1/hw.Vramp', 'Position', [890 -150 930 -120]);
A('simulink/Discontinuities/Saturation', 'ramp 0..1', 'UpperLimit', '1', 'LowerLimit', '0', 'Position', [945 -150 975 -120]);
A('simulink/Math Operations/Product', 'faded start voltage', 'Position', [990 -100 1020 -60]);
A('simulink/Math Operations/Gain', 'volts to duty (0-255)', 'Gain', '255/p.motor.V', 'Position', [950 30 1020 60]);
A('simulink/Discontinuities/Saturation', '0..255', 'UpperLimit', '255', 'LowerLimit', '0', 'Position', [1050 30 1090 60]);
A('simulink/Signal Attributes/Data Type Conversion', 'to uint8', 'OutDataTypeStr', 'uint8', 'Position', [1110 30 1150 60]);
A('arduinolib/PWM', 'ENA (PWM)', 'pinNumber', num2str(pin.ena), 'Position', [1190 25 1270 65]);
A('simulink/Logic and Bit Operations/Compare To Zero', 'V > 0', 'relop', '>', 'Position', [890 100 930 130]);
A('simulink/Logic and Bit Operations/Compare To Zero', 'V < 0', 'relop', '<', 'Position', [890 160 930 190]);
A('arduinolib/Digital Output', 'IN1', 'pinNumber', num2str(pin.in(1)), 'Position', [1190 95 1270 135]);
A('arduinolib/Digital Output', 'IN2', 'pinNumber', num2str(pin.in(2)), 'Position', [1190 155 1270 195]);
L('Furuta controller/1', 'torque to volts (R over Kt)/1');
L('torque to volts (R over Kt)/1', 'off below Vmin/1');  L('off below Vmin/1', '|V|/1');  L('|V|/1', '+ start voltage V0/1');  L('+ start voltage V0/1', 'volts to duty (0-255)/1');
L('volts to duty (0-255)/1', '0..255/1');  L('0..255/1', 'to uint8/1');  L('to uint8/1', 'ENA (PWM)/1');
L('off below Vmin/1', 'V > 0/1');  L('off below Vmin/1', 'V < 0/1');
L('V > 0/1', 'IN1/1');  L('V < 0/1', 'IN2/1');
L('Furuta controller/3', 'theta0 dot/1');  L('theta0 dot/1', '|theta0 dot|/1');
L('V0k (moving)/1', 'arm moving?/1');  L('|theta0 dot|/1', 'arm moving?/2');  L('V0 (still)/1', 'arm moving?/3');
L('|V|/1', '|V| over Vramp/1');  L('|V| over Vramp/1', 'ramp 0..1/1');
L('arm moving?/1', 'faded start voltage/1');  L('ramp 0..1/1', 'faded start voltage/2');  L('faded start voltage/1', '+ start voltage V0/2');

% --- telemetry to the dashboard: 0xAA 0x55 + single [theta0 theta1 u mode], every 20 ms
A('simulink/Signal Routing/Selector', 'theta0, theta1', 'InputPortWidth', '4', 'Indices', '[1 3]', ...
  'Position', [780 300 820 330]);
A('simulink/Signal Routing/Mux', 'Mux', 'Inputs', '3', 'Position', [860 290 865 380]);
A('simulink/Signal Attributes/Data Type Conversion', 'to single', 'OutDataTypeStr', 'single', 'Position', [900 320 940 350]);
A('simulink/Signal Attributes/Rate Transition', 'RT 50 Hz', 'OutPortSampleTime', '0.02', 'Position', [970 320 1000 350]);
A('arduinolib/Serial Transmit', 'Telemetry to dashboard', 'portNumber', '0', 'sendmode', 'write', ...
  'header', '[170 85]', 'Position', [1040 305 1160 365]);
L('Furuta controller/3', 'theta0, theta1/1');
L('theta0, theta1/1', 'Mux/1');  L('Furuta controller/1', 'Mux/2');  L('Furuta controller/2', 'Mux/3');
L('Mux/1', 'to single/1');  L('to single/1', 'RT 50 Hz/1');  L('RT 50 Hz/1', 'Telemetry to dashboard/1');

note(mdl, ['Furuta_M3_HIL  -  Milestone 3 on the rig: the controller runs ON THE ESP32 (Build, Deploy & Start)\n' ...
           'Switch the rig on with the pendulum HANGING at rest (theta1 = pi) and the arm at its zero. Then open furuta_dashboard, Source = ESP32.'], ...
     [40 -140 1100 -100], 'white');
note(mdl, ['SENSORS: encoder counts -> rad (params.m, section 5: counts/rev, signs hw.dir0/dir1).\n' ...
           'COMMANDS: dashboard sends 0xA5, flags (bit0 start, bit1 e-stop), ctrl. E-stop pin (NC to GND,\n' ...
           'pull-up): open or broken wire = e-stop. The button must ALSO cut the motor supply.'], [40 440 560 500], 'lightBlue');
note(mdl, ['CONTROLLER: the same library block as Furuta_M3_Sim.slx (Stateflow supervisor inside), every 2 ms.'], ...
     [520 -60 1100 -40], 'lightBlue');
note(mdl, ['ACTUATOR: V = (R/Kt)*tau_cmd; L298N: duty = (|V| + V0)/12 V on ENA (0-255), direction on IN1/IN2.\n' ...
           'V0 = measured start voltage of motor + L298N (params.m); V = 0 -> IN1 = IN2 = 0 -> motor off.\n' ...
           'TELEMETRY: 0xAA 0x55 + 4 singles [theta0 theta1 u mode] every 20 ms on the USB serial port (115200).'], ...
     [600 440 1280 490], 'lightBlue');

% the 32-bit counts are written in the encoder interrupts and read every 2 ms;
% a 32-bit read is atomic on the ESP32, so the multitask data-store check is not needed
set_param(mdl, 'MultiTaskDSMMsg', 'none');
set_param(mdl, 'Solver', 'FixedStepDiscrete', ...
          'FixedStep', Ts, 'StopTime', 'inf', 'PreLoadFcn', 'setup_workspace');
cs = getActiveConfigSet(mdl);
codertarget.data.setParameterValue(cs, 'Serial.Serial0_baud_rate', '115200');
save_system(mdl, fullfile(root, [mdl '.slx']));
close_system(mdl, 0);
end

% =========================================================================
function build_controller_lib(root)
% Library with ONE block, "Furuta controller", used by both the simulation
% (Furuta_M3_Sim.slx) and the ESP32 model, so both run exactly the same controller.
lib = 'Furuta_Controller_Lib';
if bdIsLoaded(lib), close_system(lib, 0); end
if isfile(fullfile(root, [lib '.slx'])), delete(fullfile(root, [lib '.slx'])); end
new_system(lib, 'Library');
sys = [lib '/Furuta controller'];
add_block('built-in/Subsystem', sys, 'Position', [100 100 300 260]);
A = @(src, name, varargin) add_block(src, [sys '/' name], varargin{:});
L = @(a, b) add_line(sys, a, b, 'autorouting', 'smart');

ins = {'theta0 [rad]', 'theta1 [rad]', 'start', 'estop', 'ctrl'};
for k = 1:5, A('built-in/Inport', ins{k}, 'Position', [20 40+70*(k-1) 50 54+70*(k-1)]); end
outs = {'tau_cmd [N.m]', 'mode', 'x_hat'};
for k = 1:3, A('built-in/Outport', outs{k}, 'Position', [1260 120+90*(k-1) 1290 134+90*(k-1)]); end

% 1) state estimate: speeds from the encoder angles, theta1 wrapped
A('simulink/User-Defined Functions/MATLAB Function', 'State estimate', 'Position', [140 30 300 130]);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', [sys '/State estimate']);
ch.Script = sprintf([ ...
 'function x = state_estimate(th0, th1, hw)\n' ...
 '%% x = [theta0; theta0''; theta1; theta1''] from the two encoder angles.\n' ...
 '%% Speed = difference of the angle over one sample, low-pass filtered at hw.fc Hz\n' ...
 '%% (the same thing has to be done on the ESP32: encoders give angles only).\n' ...
 '%% theta1 is wrapped to [-pi, pi): one full turn of the pendulum counts as 0.\n' ...
 'persistent p0 p1 w0 w1\n' ...
 'if isempty(p0), p0 = th0; p1 = th1; w0 = 0; w1 = 0; end   %% first sample: speed 0\n' ...
 'a  = exp(-2*pi*hw.fc*hw.Ts);                 %% filter pole\n' ...
 'w0 = a*w0 + (1-a)*(th0 - p0)/hw.Ts;   p0 = th0;\n' ...
 'w1 = a*w1 + (1-a)*(th1 - p1)/hw.Ts;   p1 = th1;\n' ...
 'x  = [th0; w0; mod(th1 + pi, 2*pi) - pi; w1];\n']);
d = ch.find('-isa', 'Stateflow.Data', 'Name', 'hw');  d.Scope = 'Parameter';
set_param([sys '/State estimate'], 'SystemSampleTime', 'hw.Ts');
A('simulink/Signal Routing/Demux', 'Demux', 'Outputs', '4', 'Position', [350 30 355 200]);

% 2) Stateflow supervisor
add_supervisor_chart([sys '/Supervisor (Stateflow)'], [480 160 680 340]);

% 3) balance controllers of Milestone 2, active only in BALANCE (mode 2)
add_balance([sys '/Balance controllers'], [800 40 960 160]);
A('simulink/Logic and Bit Operations/Compare To Constant', 'mode == BALANCE', ...
  'relop', '==', 'const', '2', 'Position', [760 -40 820 -10]);

% 4) torque: balance controller in BALANCE, else the supervisor's torque
A('simulink/Signal Routing/Switch', 'Pick torque', 'Criteria', 'u2 ~= 0', ...
  'Position', [1040 110 1080 210]);
add_torque_limit([sys '/Torque limit'], [1130 110 1220 170]);

L('theta0 [rad]/1', 'State estimate/1');  L('theta1 [rad]/1', 'State estimate/2');
L('State estimate/1', 'Demux/1');
for k = 1:4, L(sprintf('Demux/%d', k), sprintf('Supervisor (Stateflow)/%d', k)); end
L('start/1', 'Supervisor (Stateflow)/5');  L('estop/1', 'Supervisor (Stateflow)/6');
L('State estimate/1', 'Balance controllers/1');
L('Supervisor (Stateflow)/3', 'Balance controllers/2');      % th0_ref
L('ctrl/1', 'Balance controllers/3');
L('Supervisor (Stateflow)/1', 'mode == BALANCE/1');
L('mode == BALANCE/1', 'Balance controllers/Enable');
L('Balance controllers/1', 'Pick torque/1');
L('mode == BALANCE/1', 'Pick torque/2');
L('Supervisor (Stateflow)/2', 'Pick torque/3');              % tau_sw
L('Pick torque/1', 'Torque limit/1');  L('State estimate/1', 'Torque limit/2');
L('Torque limit/1', 'tau_cmd [N.m]/1');
L('Supervisor (Stateflow)/1', 'mode/1');
L('State estimate/1', 'x_hat/1');

note(sys, ['Furuta controller (Milestone 3). The SAME block runs in the simulation and on the ESP32.\n' ...
           'IN: the two encoder angles (theta1 = pi hanging), operator start / e-stop, ctrl (1 PID, 2 PP, 3 LQR).\n' ...
           'OUT: torque command (clipped to +-tau_max (2.0 N.m)), hybrid mode (0 IDLE, 1 SWING_UP, 2 BALANCE, 3 SAFE), state estimate.'], ...
     [20 -140 900 -80], 'white');
note(sys, ['1) STATE ESTIMATE: encoders give angles only, so the speeds are the\n' ...
           'filtered difference of the angle over one sample (25 Hz low-pass).'], [20 400 420 440], 'lightBlue');
note(sys, ['2) SUPERVISOR (Stateflow): decides the mode and computes the swing-up\n' ...
           'torque inside the SWING_UP state. Open it to see states and guards.'], [440 400 860 440], 'lightBlue');
note(sys, ['3) BALANCE: the Milestone 2 controllers, enabled only in BALANCE\n' ...
           '(their states, e.g. the PID integral, reset at every catch).\n' ...
           '4) In BALANCE the balance torque is used, otherwise the supervisor''s.\n' ...
           '5) LIMIT: the torque the arm feels, tau_cmd - b_m*theta0'', is kept within\n' ...
           '+-tau_max (2.0 N.m) (the motor''s own back-EMF braking is not counted).'], [880 400 1300 480], 'lightBlue');
set_param(lib, 'EnableLBRepository', 'on');
save_system(lib, fullfile(root, [lib '.slx']));
close_system(lib, 0);
end

function add_supervisor_chart(blk, pos)
% Hybrid supervisor: IDLE -> RUN{SWING_UP{KICK, PUMP}, BALANCE} -> SAFE
add_block('sflib/Chart', blk, 'Position', pos);
ch = sfroot().find('-isa', 'Stateflow.Chart', 'Path', blk);
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate = 'DISCRETE';  ch.SampleTime = 'hw.Ts';

in = {'th0', 'th0d', 'th1', 'th1d', 'start', 'estop'};
for k = 1:numel(in), d = Stateflow.Data(ch); d.Name = in{k}; d.Scope = 'Input'; end
out = {'mode', 'tau_sw', 'th0_ref'};
for k = 1:numel(out), d = Stateflow.Data(ch); d.Name = out{k}; d.Scope = 'Output'; end
d = Stateflow.Data(ch); d.Name = 'E'; d.Scope = 'Local';
d = Stateflow.Data(ch); d.Name = 'sup'; d.Scope = 'Parameter';
d = Stateflow.Data(ch); d.Name = 'hw';  d.Scope = 'Parameter';

S = @(parent, label, pos) mkstate(parent, label, pos);
idle = S(ch, sprintf('IDLE\nentry: mode = 0;\nduring: tau_sw = 0;'), [30 60 170 90]);
safe = S(ch, sprintf(['SAFE\n%% motor off until the operator\n%% releases e-stop and presses Stop\n' ...
                      'entry: mode = 3;\nduring: tau_sw = 0;']), [30 330 230 110]);
run  = S(ch, 'RUN', [320 30 560 450]);
swing = S(run, sprintf('SWING_UP\nentry: mode = 1;'), [345 70 510 210]);
kick = S(swing, sprintf(['KICK\n%% hanging at rest: no swing\n%% to pump, so give a push\n' ...
                         'entry, during:\ntau_sw = sup.kick_tau;']), [360 125 175 120]);
pump = S(swing, sprintf(['PUMP\n%% energy pumping (same as M2)\nentry, during:\n' ...
     'E = 0.5*sup.Jp*th1d^2 + sup.mgl*(cos(th1)-1);\n' ...
     'tau_sw = sup.kE*(E - sup.E_ref)*th1d*cos(th1) - sup.kp0*th0 - sup.kd*th0d;\n' ...
     'tau_sw = min(max(tau_sw, -sup.tau_swing), sup.tau_swing);\n' ...
     'tau_sw = tau_sw + sup.b_m*th0d; %% cancel back-EMF']), [560 125 280 135]);
bal  = S(run, sprintf(['BALANCE\n%% torque from the Milestone 2 controller (ctrl);\n' ...
                       '%% hold the arm where it caught, then bring it back to 0\n' ...
                       'entry: mode = 2; th0_ref = th0; tau_sw = 0;\n' ...
                       'during: th0_ref = th0_ref*exp(-hw.Ts/sup.T_return);']), [345 330 360 110]);

T = @(src, dst, label, so, do) mktrans(ch, src, dst, label, so, do);
dflt(ch, idle, [115 20]);
dflt(run, swing, [600 50]);
dflt(swing, kick, [447 95]);
T(idle, run,  '[start && ~estop]', 3, 9);
T(idle, safe, '[estop]', 6, 0);
tSafe = T(run, safe, '[estop || abs(th0) > sup.arm_limit]', 7.5, 3);
tStop = T(run, idle, '[~start]', 10, 3.5);
tSafe.ExecutionOrder = 1;  tStop.ExecutionOrder = 2;       % safety is checked first
T(safe, idle, '[~estop && ~start]', 11, 7);
T(kick, pump, 'after(sup.kick_time, sec)', 3, 9);
T(swing, bal, '[abs(th1) < sup.catch_angle && abs(th1d) < sup.catch_rate]', 7, 1);
T(bal, pump, '[abs(th1) > sup.release_angle]', 2, 7);
end

function s = mkstate(parent, label, pos)
s = Stateflow.State(parent);
s.LabelString = label;  s.Position = pos;
end

function dflt(parent, dst, src)
t = Stateflow.Transition(parent);
t.Destination = dst;  t.DestinationOClock = 0;
t.SourceEndpoint = src;  t.MidPoint = [src(1) src(2)+10];
end

function t = mktrans(ch, src, dst, label, so, do)
t = Stateflow.Transition(ch);
t.Source = src;  t.Destination = dst;
t.SourceOClock = so;  t.DestinationOClock = do;
t.LabelString = label;
end

function add_balance(sys, pos)
% The three Milestone 2 controllers on the error from the held arm angle.
% Enabled subsystem: runs only in BALANCE, states reset at every catch.
add_block('built-in/Subsystem', sys, 'Position', pos);
A = @(src, name, varargin) add_block(src, [sys '/' name], varargin{:});
L = @(a, b) add_line(sys, a, b, 'autorouting', 'smart');
A('built-in/EnablePort', 'Enable', 'StatesWhenEnabling', 'reset', 'Position', [400 -60 420 -40]);
A('built-in/Inport', 'x_hat', 'Position', [20 43 50 57]);
A('built-in/Inport', 'th0_ref', 'Position', [20 113 50 127]);
A('built-in/Inport', 'ctrl', 'Position', [20 -37 50 -23]);
A('simulink/Math Operations/Gain', '[1;0;0;0]', 'Gain', '[1;0;0;0]', 'Position', [80 105 130 135]);
A('simulink/Math Operations/Sum', 'error from held arm', 'Inputs', '+-', 'Position', [170 40 200 130]);
A('simulink/Math Operations/Gain', 'e = theta1 - theta1_ref', 'Gain', 'c.pid.Cz', ...
  'Multiplication', 'Matrix(K*u)', 'Position', [240 10 320 40]);
A('simulink/Signal Routing/Selector', 'theta1_dot', 'InputPortWidth', '4', 'Indices', '4', 'Position', [260 80 300 110]);
A('simulink/Discrete/Discrete-Time Integrator', 'Integral', 'SampleTime', '-1', 'Position', [340 10 370 40]);
A('simulink/Math Operations/Gain', 'Kp', 'Gain', 'c.pid.Kp', 'Position', [420 -30 470 0]);
A('simulink/Math Operations/Gain', 'Ki', 'Gain', 'c.pid.Ki', 'Position', [420 10 470 40]);
A('simulink/Math Operations/Gain', 'Kd', 'Gain', 'c.pid.Kd', 'Position', [420 80 470 110]);
A('simulink/Math Operations/Sum', 'PID', 'Inputs', '+++', 'Position', [520 0 550 100]);
A('simulink/Math Operations/Gain', 'Pole placement  -Kpp*x', 'Gain', '-c.pp.K', ...
  'Multiplication', 'Matrix(K*u)', 'Position', [420 150 520 190]);
A('simulink/Math Operations/Gain', 'LQR  -Klqr*x', 'Gain', '-c.lqr.K', ...
  'Multiplication', 'Matrix(K*u)', 'Position', [420 220 520 260]);
A('simulink/Signal Routing/Multiport Switch', 'Controller select', 'Inputs', '3', 'Position', [620 -40 660 270]);
A('built-in/Outport', 'u_bal', 'Position', [710 113 740 127]);
% Extra low-pass on the two SPEEDS, used only while balancing (hw.fcb). The encoder speeds are
% noisy (one count = a jump of ~1.3 rad/s at 500 Hz); the gains turned that noise into torque
% chatter on the rig. The swing-up keeps the 25 Hz speeds: it needs them fast to catch.
A('simulink/Discrete/Discrete Filter', 'speed low-pass (balance)', 'Numerator', '1-exp(-2*pi*hw.fcb*hw.Ts)', ...
  'Denominator', '[1 -exp(-2*pi*hw.fcb*hw.Ts)]', 'SampleTime', 'hw.Ts', 'Position', [-120 120 -40 160]);
A('simulink/Math Operations/Gain', 'angles', 'Gain', 'diag([1 0 1 0])', 'Multiplication', 'Matrix(K*u)', 'Position', [-120 20 -60 50]);
A('simulink/Math Operations/Gain', 'filtered speeds', 'Gain', 'diag([0 1 0 1])', 'Multiplication', 'Matrix(K*u)', 'Position', [0 120 60 160]);
A('simulink/Math Operations/Sum', 'x for balance', 'Inputs', '++', 'Position', [100 40 120 100]);
set_param([sys '/x_hat'], 'Position', [-200 43 -170 57]);
L('x_hat/1', 'angles/1');  L('x_hat/1', 'speed low-pass (balance)/1');
L('speed low-pass (balance)/1', 'filtered speeds/1');
L('angles/1', 'x for balance/1');  L('filtered speeds/1', 'x for balance/2');
L('th0_ref/1', '[1;0;0;0]/1');
L('x for balance/1', 'error from held arm/1');  L('[1;0;0;0]/1', 'error from held arm/2');
L('error from held arm/1', 'e = theta1 - theta1_ref/1');  L('error from held arm/1', 'theta1_dot/1');
L('e = theta1 - theta1_ref/1', 'Kp/1');  L('e = theta1 - theta1_ref/1', 'Integral/1');  L('Integral/1', 'Ki/1');  L('theta1_dot/1', 'Kd/1');
L('Kp/1', 'PID/1');  L('Ki/1', 'PID/2');  L('Kd/1', 'PID/3');
L('error from held arm/1', 'Pole placement  -Kpp*x/1');
L('error from held arm/1', 'LQR  -Klqr*x/1');
L('ctrl/1', 'Controller select/1');
L('PID/1', 'Controller select/2');
L('Pole placement  -Kpp*x/1', 'Controller select/3');
L('LQR  -Klqr*x/1', 'Controller select/4');
L('Controller select/1', 'u_bal/1');
note(sys, ['The Milestone 2 controllers (gains from controllers.m), on the error from the arm angle\n' ...
           'held at the catch (th0_ref). 1) cascade PID (e = Cz*x = theta1 - Ka*theta0 - Kb*theta0'')\n' ...
           '2) -Kpp*x  3) -Klqr*x.  ctrl picks one.\n' ...
           'Enabled only in BALANCE; the PID integral restarts from 0 at every catch.'], [20 300 640 350], 'lightBlue');
end

% =========================================================================
function build_m3_sim(root)
% Milestone 3 simulation: the shared controller block on the motor + CAD plant,
% with encoders (quantised, sampled) between them, like the real rig.
mdl = 'Furuta_M3_Sim';
new_model(mdl);
L = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');
load_system(fullfile(root, 'Furuta_Controller_Lib.slx'));
add_block('Furuta_Controller_Lib/Furuta controller', [mdl '/Furuta controller'], 'Position', [420 80 600 260]);
add_block('simulink/Sources/Constant', [mdl '/start (dashboard)'], 'Value', 'cmd_start', 'Position', [250 170 300 190]);
add_block('simulink/Sources/Constant', [mdl '/e-stop (dashboard)'], 'Value', 'cmd_estop', 'Position', [250 205 300 225]);
add_block('simulink/Sources/Constant', [mdl '/ctrl (1 PID, 2 PP, 3 LQR)'], 'Value', 'ctrl', 'Position', [250 240 300 260]);
add_motor([mdl '/DC motor GA25-370'], [700 120 820 200], true);   % + the ESP32 actuator and motor friction
add_simscape_plant([mdl '/Furuta pendulum (Simscape)'], [900 120 1070 220], 'x0_m3', true, '0');   % bearing: Coulomb, below
add_block('simulink/Sources/Pulse Generator', [mdl '/push on the pendulum'], 'PulseType', 'Time based', ...
  'Amplitude', 'push.amp', 'Period', '1e6', 'PulseWidth', '100*push.dur/1e6', 'PhaseDelay', 'push.t0', ...
  'Position', [760 260 810 290]);
add_encoders([mdl '/Encoders'], [1150 120 1260 220]);

L('start (dashboard)/1', 'Furuta controller/3');
L('e-stop (dashboard)/1', 'Furuta controller/4');
L('ctrl (1 PID, 2 PP, 3 LQR)/1', 'Furuta controller/5');
L('Furuta controller/1', 'DC motor GA25-370/1');
L('DC motor GA25-370/1', 'Furuta pendulum (Simscape)/1');
add_block('simulink/Sources/Constant', [mdl '/push (dashboard)'], 'Value', '0', 'Position', [760 305 810 325]);
add_block('simulink/Math Operations/Sum', [mdl '/push sum'], 'Inputs', '+++', 'Position', [840 270 860 320], 'ShowName', 'off');
L('push on the pendulum/1', 'push sum/1');  L('push (dashboard)/1', 'push sum/2');
% pendulum bearing as measured (free decay nearly linear = Coulomb): -Tc*sign(theta1'), smoothed with tanh
add_block('simulink/User-Defined Functions/Fcn', [mdl '/pendulum bearing (Coulomb)'], 'Expression', '-p.b1c*tanh(u(4)/0.05)', 'Position', [760 340 830 370]);
L('Furuta pendulum (Simscape)/1', 'pendulum bearing (Coulomb)/1');  L('pendulum bearing (Coulomb)/1', 'push sum/3');
L('push sum/1', 'Furuta pendulum (Simscape)/2');
L('Furuta pendulum (Simscape)/1', 'DC motor GA25-370/2');
L('Furuta pendulum (Simscape)/1', 'Encoders/1');
L('Encoders/1', 'Furuta controller/1');
L('Encoders/2', 'Furuta controller/2');

% logs, scopes and the signal the dashboard reads
add_block('simulink/Sinks/To Workspace', [mdl '/log x'], 'VariableName', 'x', 'SaveFormat', 'Structure With Time', ...
  'Position', [1350 40 1410 60]);
add_block('simulink/Sinks/To Workspace', [mdl '/log u'], 'VariableName', 'u', 'SaveFormat', 'Structure With Time', ...
  'Position', [700 20 760 40]);
add_block('simulink/Sinks/To Workspace', [mdl '/log mode'], 'VariableName', 'mode', 'SaveFormat', 'Structure With Time', ...
  'Position', [700 330 760 350]);
add_block('simulink/Sinks/To Workspace', [mdl '/log V'], 'VariableName', 'V', 'SaveFormat', 'Structure With Time', ...
  'Position', [880 20 940 40]);
add_block('simulink/Sinks/Scope', [mdl '/mode (0 idle 1 swing 2 balance 3 safe)'], 'Position', [800 325 830 355]);
add_block('simulink/Sinks/Scope', [mdl '/tau_cmd [N.m]'], 'Position', [800 -20 830 10]);
L('Furuta pendulum (Simscape)/1', 'log x/1');
L('Furuta controller/1', 'log u/1');   L('Furuta controller/1', 'tau_cmd [N.m]/1');
L('Furuta controller/2', 'log mode/1'); L('Furuta controller/2', 'mode (0 idle 1 swing 2 balance 3 safe)/1');
L('DC motor GA25-370/2', 'log V/1');
add_block('simulink/Signal Routing/Selector', [mdl '/theta0, theta1'], 'InputPortWidth', '4', ...
  'Indices', '[1 3]', 'Position', [660 400 700 430]);
add_block('simulink/Signal Routing/Mux', [mdl '/Mux'], 'Inputs', '3', 'Position', [760 395 765 455]);
add_block('simulink/Signal Attributes/Signal Conversion', [mdl '/To dashboard'], ...
  'ConversionOutput', 'Contiguous copy', 'Position', [820 410 880 440]);
add_block('simulink/Sinks/Terminator', [mdl '/T'], 'Position', [920 418 935 432]);
L('Furuta controller/3', 'theta0, theta1/1');
L('theta0, theta1/1', 'Mux/1');  L('Furuta controller/1', 'Mux/2');  L('Furuta controller/2', 'Mux/3');
L('Mux/1', 'To dashboard/1');  L('To dashboard/1', 'T/1');

note(mdl, ['Furuta_M3_Sim  -  Milestone 3: hybrid (Stateflow) swing-up + balance, simulated like the real rig\n' ...
           'Variables come from setup_workspace.m (PreLoadFcn). Starts hanging at rest (x0_m3). Run it alone, or from furuta_dashboard.'], ...
     [200 -140 1100 -100], 'white');
note(mdl, ['CONTROLLER: the library block Furuta_Controller_Lib/Furuta controller, the same one\n' ...
           'that runs on the ESP32. It samples every 2 ms. Inputs start / e-stop are changed live by the dashboard.'], ...
     [200 480 700 520], 'lightBlue');
note(mdl, ['ACTUATOR, PLANT: the GA25-370 motor and the CAD Simscape plant of Milestone 2.\n' ...
           '"push on the pendulum" applies a short torque on the pendulum joint (disturbance test).\n' ...
           'ENCODERS: angles rounded to whole encoder counts and sampled every 2 ms.'], [740 480 1300 530], 'lightBlue');
note(mdl, ['DASHBOARD SIGNAL: [theta0, theta1, tau_cmd, mode] in "To dashboard";\n' ...
           'furuta_dashboard.m reads it while the model runs.'], [960 395 1350 430], 'lightBlue');
set_param(mdl, 'EnablePacing', 'off', 'BlockReduction', 'off');   % keep "To dashboard" for the listener
finish_model(mdl, root, 15);
end

function add_encoders(sys, pos)
% x (4x1) -> theta0, theta1 as the encoders give them: whole counts, sampled every Ts
add_block('built-in/Subsystem', sys, 'Position', pos);
A = @(src, name, varargin) add_block(src, [sys '/' name], varargin{:});
L = @(a, b) add_line(sys, a, b, 'autorouting', 'smart');
A('built-in/Inport', 'x', 'Position', [20 73 50 87]);
A('simulink/Signal Routing/Demux', 'Demux', 'Outputs', '4', 'Position', [90 20 95 140]);
A('simulink/Sinks/Terminator', 'T2', 'Position', [140 50 155 65]);
A('simulink/Sinks/Terminator', 'T4', 'Position', [140 115 155 130]);
A('simulink/Discontinuities/Quantizer', 'arm encoder counts', 'QuantizationInterval', '2*pi/hw.cpr0', ...
  'Position', [180 15 240 45]);
A('simulink/Discontinuities/Quantizer', 'pendulum encoder counts', 'QuantizationInterval', '2*pi/hw.cpr1', ...
  'Position', [180 80 240 110]);
A('simulink/Discrete/Zero-Order Hold', 'sample theta0', 'SampleTime', 'hw.Ts', 'Position', [290 15 330 45]);
A('simulink/Discrete/Zero-Order Hold', 'sample theta1', 'SampleTime', 'hw.Ts', 'Position', [290 80 330 110]);
A('built-in/Outport', 'theta0', 'Position', [380 23 410 37]);
A('built-in/Outport', 'theta1', 'Position', [380 88 410 102]);
L('x/1', 'Demux/1');  L('Demux/2', 'T2/1');  L('Demux/4', 'T4/1');
L('Demux/1', 'arm encoder counts/1');  L('Demux/3', 'pendulum encoder counts/1');
L('arm encoder counts/1', 'sample theta0/1');  L('pendulum encoder counts/1', 'sample theta1/1');
L('sample theta0/1', 'theta0/1');  L('sample theta1/1', 'theta1/1');
note(sys, ['Encoders: the controller only gets the two angles, rounded to whole counts\n' ...
           '(2877 counts/rev on the arm, 2400 on the pendulum, params.m section 5)\n' ...
           'and sampled every 2 ms. The speeds are NOT measured.'], [20 170 420 220], 'lightBlue');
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
add_torque_limit([mdl '/Torque limit'], [600 150 660 210]);
add_motor([mdl '/DC motor GA25-370'], [700 150 820 230]);
add_simscape_plant([mdl '/Furuta pendulum (Simscape)'], [880 150 1050 230]);

L('ctrl (1 PID, 2 PP, 3 LQR)/1', 'Controller select/1');
L('PID on theta1/1', 'Controller select/2');
L('Pole placement  -Kpp*x/1', 'Controller select/3');
L('LQR  -Klqr*x/1', 'Controller select/4');
L('Controller select/1', 'Torque limit/1');
L('Furuta pendulum (Simscape)/1', 'Torque limit/2');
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
           '1) cascade PID (PID on theta1 + outer arm loop)   2) pole placement  u = -Kpp*x   3) LQR  u = -Klqr*x.\n' ...
           'ctrl (1, 2 or 3) picks which one drives the motor.'], [0 380 520 440], 'lightBlue');
note(mdl, ['ACTUATOR: the command is clipped to +-tau_max (2.0 N.m) (Torque limit), then the\n' ...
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
function add_quad_encoder(mdl, name, pins, ds, Ts, pos)
% Quadrature encoder on any two ESP32 pins: an interrupt on every edge of A or B
% runs a x4 decoder that adds +-1 to a 32-bit count (data store ds).
% "name" = Data Store Read block that gives the count every Ts.
A = @(src, n, varargin) add_block(src, [mdl '/' n], varargin{:});
[x, y] = deal(pos(1), pos(2));
A('arduinolib/External Interrupt', [name ' A int'], 'Pin', num2str(pins(1)), 'Mode', 'CHANGE', 'PullUp', 'on', ...
  'Position', [x-20 y-160 x+40 y-130]);
A('arduinolib/External Interrupt', [name ' B int'], 'Pin', num2str(pins(2)), 'Mode', 'CHANGE', 'PullUp', 'on', ...
  'Position', [x-20 y-120 x+40 y-90]);
A('simulink/Signal Routing/Mux', [name ' edges'], 'Inputs', '2', 'Position', [x+70 y-160 x+75 y-90]);
s = [mdl '/' name ' decoder'];
add_block('simulink/Ports & Subsystems/Function-Call Subsystem', s, 'Position', [x+110 y-150 x+200 y-100]);
delete_line(s, 'In1/1', 'Out1/1');  delete_block([s '/In1']);  delete_block([s '/Out1']);
add_block('simulink/User-Defined Functions/MATLAB Function', [s '/x4 decoder'], 'Position', [100 40 220 100]);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', [s '/x4 decoder']);
ch.Script = sprintf([ ...
 'function count = decode()\n' ...
 '%% Runs on every edge of A or B. State = 2*A + B; going 0->1->3->2->0 is one way\n' ...
 '%% (-1 per edge), the reverse is the other way (+1). Both pins changing at once = 0.\n' ...
 'persistent c prev\n' ...
 'if isempty(c), c = int32(0); prev = 0; end\n' ...
 'a = int32(0);  b = int32(0);\n' ...
 'if coder.target(''Rtw'')            %% on the ESP32: read the two pins\n' ...
 '    a = coder.ceval(''digitalRead'', uint8(%d));\n' ...
 '    b = coder.ceval(''digitalRead'', uint8(%d));\n' ...
 'end\n' ...
 'Q = [0 -1 1 0; 1 0 0 -1; -1 0 0 1; 0 1 -1 0];   %% Q(previous+1, new+1)\n' ...
 'n = 2*double(a) + double(b);\n' ...
 'c = c + int32(Q(prev+1, n+1));  prev = n;\n' ...
 'count = c;\n'], pins(1), pins(2));
add_block('simulink/Signal Routing/Data Store Write', [s '/write count'], 'DataStoreName', ds, 'Position', [280 55 360 85]);
add_line(s, 'x4 decoder/1', 'write count/1');
A('simulink/Signal Routing/Data Store Memory', [name ' count'], 'DataStoreName', ds, ...
  'OutDataTypeStr', 'int32', 'InitialValue', '0', 'Position', [x+220 y-150 x+290 y-110]);
A('simulink/Signal Routing/Data Store Read', name, 'DataStoreName', ds, 'SampleTime', Ts, ...
  'Position', pos);
add_line(mdl, [name ' A int/1'], [name ' edges/1']);
add_line(mdl, [name ' B int/1'], [name ' edges/2']);
add_line(mdl, [name ' edges/1'], [name ' decoder/Trigger']);
end

% =========================================================================
function add_torque_limit(sys, pos)
% in: tau_cmd, x   out: tau_cmd limited so that the torque the arm FEELS,
% tau_cmd - b_m*theta0' (the motor's back-EMF braking taken off), stays within +-tau_max.
add_block('built-in/Subsystem', sys, 'Position', pos);
A = @(src, name, varargin) add_block(src, [sys '/' name], varargin{:});
L = @(a, b) add_line(sys, a, b, 'autorouting', 'smart');
A('built-in/Inport', 'tau_cmd', 'Position', [20 43 50 57]);
A('built-in/Inport', 'x', 'Position', [20 133 50 147]);
A('simulink/Signal Routing/Selector', 'theta0_dot', 'InputPortWidth', '4', 'Indices', '2', 'Position', [80 125 120 155]);
A('simulink/Math Operations/Gain', 'motor braking b_m', 'Gain', 'p.motor.b', 'Position', [150 125 210 155]);
A('simulink/Math Operations/Sum', 'shaft torque', 'Inputs', '+-', 'Position', [250 35 270 75]);
A('simulink/Discontinuities/Saturation', 'Limit +-tau_max', 'UpperLimit', 'p.tau_max', ...
  'LowerLimit', '-p.tau_max', 'Position', [310 40 360 70]);
A('simulink/Math Operations/Sum', 'back to command', 'Inputs', '++', 'Position', [400 35 420 75]);
A('built-in/Outport', 'tau_cmd_lim', 'Position', [470 48 500 62]);
L('tau_cmd/1', 'shaft torque/1');  L('x/1', 'theta0_dot/1');  L('theta0_dot/1', 'motor braking b_m/1');
L('motor braking b_m/1', 'shaft torque/2');  L('shaft torque/1', 'Limit +-tau_max/1');
L('Limit +-tau_max/1', 'back to command/1');  L('motor braking b_m/1', 'back to command/2');
L('back to command/1', 'tau_cmd_lim/1');
note(sys, ['Torque limit on what the arm FEELS: the motor gives tau = tau_cmd - b_m*theta0''.\n' ...
           'So limit (tau_cmd - b_m*theta0'') to +-tau_max (2.0 N.m), then add b_m*theta0'' back.\n' ...
           'The motor''s own back-EMF braking is not counted against the limit.\n' ...
           '(With the measured motor b_m = 0.29 N.m.s/rad: a plain limit on tau_cmd\n' ...
           'would be eaten by the braking and the pendulum falls.)'], [20 180 520 260], 'lightBlue');
end

function add_motor(sys, pos, rig)
% GA25-370 DC motor + driver.  in: tau_cmd [N.m], x (for theta0')   out: tau [N.m], V [V]
%   V   = R/Kt*tau_cmd, limited to +-12 V        (driver)
%   tau = Kt*(V - Ke*theta0')/R                   (motor, at the gearbox output)
% rig = true (Furuta_M3_Sim): also the HIL actuator (off below Vmin, + start voltage V0/V0k)
%   and the motor's friction voltage Vc, so the simulation drives the arm like the ESP32 does.
if nargin < 3, rig = false; end
if rig
    add_motor(sys, pos);                       % the plain motor, then insert the rig parts
    A = @(lib, name, varargin) add_block(lib, [sys '/' name], varargin{:});
    L = @(a, b) add_line(sys, a, b, 'autorouting', 'smart');
    delete_line(sys, 'Driver: torque to volts/1', 'Supply +-12 V/1');
    delete_line(sys, 'Back-EMF Ke/1', 'V - Ke*w/2');
    A('simulink/Discontinuities/Dead Zone', 'off below Vmin', 'LowerValue', '-hw.Vmin', 'UpperValue', 'hw.Vmin', 'Position', [90 -60 140 -30]);
    A('simulink/Math Operations/Gain', 'V over Vramp', 'Gain', '1/hw.Vramp', 'Position', [120 -100 150 -70]);
    A('simulink/Discontinuities/Saturation', 'sign V', 'UpperLimit', '1', 'LowerLimit', '-1', 'Position', [170 -100 200 -70]);  % V5: faded sign (hw.Vramp)
    A('simulink/Math Operations/Abs', '|theta0 dot|', 'Position', [170 200 200 230]);
    A('simulink/Sources/Constant', 'V0k (moving)', 'Value', 'hw.V0k', 'Position', [170 -170 230 -150]);
    A('simulink/Sources/Constant', 'V0 (still)', 'Value', 'hw.V0', 'Position', [170 -130 230 -110]);
    A('simulink/Signal Routing/Switch', 'arm moving?', 'Criteria', 'u2 >= Threshold', 'Threshold', 'hw.wmove', 'Position', [260 -170 290 -110]);
    A('simulink/Math Operations/Product', 'start voltage', 'Position', [320 -120 350 -80]);
    A('simulink/Math Operations/Sum', '+ start voltage V0', 'Inputs', '++', 'Position', [380 -70 400 -30], 'ShowName', 'on');
    A('simulink/User-Defined Functions/Fcn', 'friction Vc', 'Expression', 'p.motor.Vc*tanh(u/0.05)', 'Position', [170 250 240 280]);
    A('simulink/Math Operations/Sum', 'Ke*w + Vc', 'Inputs', '++', 'Position', [250 150 270 190], 'ShowName', 'off');
    set_param([sys '/Supply +-12 V'], 'Position', [430 -65 480 -35]);
    L('Driver: torque to volts/1', 'off below Vmin/1');  L('off below Vmin/1', 'V over Vramp/1');  L('V over Vramp/1', 'sign V/1');
    L('off below Vmin/1', '+ start voltage V0/1');
    L('theta0_dot/1', '|theta0 dot|/1');  L('|theta0 dot|/1', 'arm moving?/2');
    L('V0k (moving)/1', 'arm moving?/1');  L('V0 (still)/1', 'arm moving?/3');
    L('arm moving?/1', 'start voltage/1');  L('sign V/1', 'start voltage/2');
    L('start voltage/1', '+ start voltage V0/2');  L('+ start voltage V0/1', 'Supply +-12 V/1');
    set_param([sys '/Back-EMF Ke'], 'Gain', 'p.motor.kb*p.motor.Ke');   % braking measured on the rig (params.m)
    L('Back-EMF Ke/1', 'Ke*w + Vc/1');  L('theta0_dot/1', 'friction Vc/1');  L('friction Vc/1', 'Ke*w + Vc/2');
    L('Ke*w + Vc/1', 'V - Ke*w/2');
    set_param([sys '/|theta0 dot|'], 'SampleTime', 'hw.Ts');    % the ESP32 decides "moving?" every 2 ms
    for b = {'off below Vmin', 'sign V', '|theta0 dot|', 'arm moving?'}
        set_param([sys '/' b{1}], 'ZeroCross', 'off');
    end
    note(sys, ['RIG ACTUATOR (as on the ESP32, Furuta_M3_HIL): |V| < Vmin -> 0, else |V| + V0 (arm still) or V0k (moving), faded in over the first Vramp volts.\n' ...
               'MOTOR FRICTION: Vc*sign(theta0'') volts (measured 0.7 V, motor_id_fit.m), smoothed with tanh.\n' ...
               'BACK-EMF BRAKING: kb*Ke*theta0'' (kb = 0.65, fitted on the rig runs, params.m).'], ...
         [20 300 600 340], 'lightBlue');
    return
end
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
A('simulink/Math Operations/Gain', 'e = theta1 - theta1_ref', 'Gain', 'c.pid.Cz', ...
  'Multiplication', 'Matrix(K*u)', 'Position', [80 50 160 80]);
A('simulink/Signal Routing/Selector', 'theta1_dot', 'InputPortWidth', '4', 'Indices', '4', 'Position', [100 170 140 200]);
A('simulink/Continuous/Integrator', 'Integral', 'Position', [200 110 230 140]);
A('simulink/Math Operations/Gain', 'Kp', 'Gain', 'c.pid.Kp', 'Position', [290 50 340 80]);
A('simulink/Math Operations/Gain', 'Ki', 'Gain', 'c.pid.Ki', 'Position', [290 110 340 140]);
A('simulink/Math Operations/Gain', 'Kd', 'Gain', 'c.pid.Kd', 'Position', [290 170 340 200]);
A('simulink/Math Operations/Sum', 'Sum', 'Inputs', '+++', 'Position', [400 100 430 150]);
A('built-in/Outport', 'tau', 'Position', [480 118 510 132]);
L('x/1', 'e = theta1 - theta1_ref/1'); L('x/1', 'theta1_dot/1');
L('e = theta1 - theta1_ref/1', 'Kp/1'); L('e = theta1 - theta1_ref/1', 'Integral/1'); L('Integral/1', 'Ki/1');
L('theta1_dot/1', 'Kd/1');
L('Kp/1', 'Sum/1'); L('Ki/1', 'Sum/2'); L('Kd/1', 'Sum/3'); L('Sum/1', 'tau/1');
note(sys, ['Cascade PID.  Outer arm loop: theta1_ref = Ka*theta0 + Kb*theta0''  (leans the pendulum to bring the arm home)\n' ...
           'Inner PID on the pendulum:  e = theta1 - theta1_ref,  tau = Kp*e + Ki*integral(e) + Kd*theta1''\n' ...
           'e = Cz*x with Cz = [-Ka -Kb 1 0]. theta1'' is measured, so no derivative block. Gains: controllers.m, section 1.'], ...
     [20 230 620 290], 'lightBlue');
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
function add_simscape_plant(sys, pos, x0name, withPush, b1name)
if nargin < 5, b1name = 'p.b1'; end         % viscous pendulum bearing ('0' in Furuta_M3_Sim: Coulomb there)
if nargin < 3, x0name = 'x0'; end            % workspace variable with the initial state
if nargin < 4, withPush = false; end         % true: 2nd input = disturbance torque on the pendulum joint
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
set_param([sys '/Arm joint (theta0)'], 'DampingCoefficient', 'p.b0', 'DampingCoefficientUnits', 'N*m/(rad/s)');   % bearing friction
A(RT, 'URDF arm origin', 'TranslationMethod', 'Cartesian', ...
  'TranslationCartesianOffset', 'p.cad.arm_xyz', 'TranslationCartesianOffsetUnits', 'm', ...
  'RotationMethod', 'RotationSequence', 'RotationSequenceAxes', 'BaseAxes', 'RotationSequence', 'XYZ', ...
  'RotationSequenceAngles', 'p.cad.arm_rpy', 'RotationSequenceAnglesUnits', 'rad', ...
  'Position', [430 100 470 140]);
FS('Arm L1 (CAD)', 'cad/meshes/L1.STL', 'p.arm', '[0.2 0.4 0.8]', [530 100 570 140]);
% motor rotor seen through the gearbox (measured, params.m section 3): an inertia on the
% motor shaft, centred on its axis. Only its moment about the (vertical) shaft matters.
A('sm_lib/Body Elements/Inertia', 'Motor rotor (Jm)', 'InertiaType', 'Custom', 'Mass', '1e-3', ...
  'CenterOfMass', '[0 0 0]', 'MomentsOfInertia', '[1 1 1]*p.motor.Jm', 'ProductsOfInertia', '[0 0 0]', ...
  'Position', [430 260 470 300]);
% pendulum joint at the pivot hole, about the arm's long axis (L1 z axis), 0 = upright
A(RT, 'To pendulum pivot', 'TranslationMethod', 'Cartesian', ...
  'TranslationCartesianOffset', 'p.pivot', 'TranslationCartesianOffsetUnits', 'm', ...
  'Position', [530 200 570 240]);
A('sm_lib/Joints/Revolute Joint', 'Pendulum joint (theta1)', 'Position', [640 340 700 420]);
config_joint([sys '/Pendulum joint (theta1)'], [x0name '(3)'], [x0name '(4)'], withPush);
set_param([sys '/Pendulum joint (theta1)'], 'DampingCoefficient', b1name, 'DampingCoefficientUnits', 'N*m/(rad/s)');   % bearing friction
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
pl(ja.RConn(1), frame('Motor rotor (Jm)'));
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
if withPush
    A('built-in/Inport', 'push', 'Position', [20 403 50 417]);
    A('nesl_utility/Simulink-PS Converter', 'push to PS', 'Unit', 'N*m', 'Position', [100 402 120 418]);
    cv = P('push to PS');  pl(cv.RConn(1), jp.LConn(2));
    add_line(sys, 'push/1', 'push to PS/1');
end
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
