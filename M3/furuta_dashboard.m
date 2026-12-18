function furuta_dashboard()
%FURUTA_DASHBOARD  Milestone 3 dashboard: live signals + digital twin in one window.
%
%   Shows live theta1, theta0, the control signal u and the active hybrid state
%   (IDLE / SWING_UP / BALANCE / SAFE), next to a 3D digital twin built from our
%   CAD meshes and moved by the SAME measured angles.
%
%   Source "Simulation": runs Furuta_M3_Sim.slx in real time and reads its
%                        "To dashboard" signal [theta0, theta1, u, mode].
%   Source "ESP32":      reads the same 4 numbers from the board over USB serial
%                        (packets sent by Furuta_M3_HIL.slx), and sends the
%                        Start / Stop / E-stop / controller commands back.
%
%   Buttons: START (swing up and balance), STOP (motor off, back to IDLE; after an
%   E-STOP it releases it, then START again), E-STOP (SAFE state), PUSH (simulation
%   only: tap the pendulum),
%   RECORD (press to start, press again to save the run to recordings/*.mat,
%   for compare_sim_exp.m).

here = fileparts(mfilename('fullpath'));
cd(here);
evalin('base', 'setup_workspace');
p   = evalin('base', 'p');
mdl = 'Furuta_M3_Sim';
modeNames  = {'IDLE', 'SWING UP', 'BALANCE', 'SAFE'};
modeColors = [0.6 0.6 0.6; 1 0.6 0.1; 0.2 0.7 0.3; 0.85 0.15 0.15];
win = 10;                                  % seconds shown in the plots
src = [];  serialBuf = uint8([]);  lastDraw = -inf;  started = false;  estop = 0;
rec = zeros(0, 5);                         % recording: [t theta0 theta1 u mode]
buf = zeros(0, 4);                         % samples not drawn yet: [t theta1_deg theta0_deg u]

%% ---- window ---------------------------------------------------------------
fig = uifigure('Name', 'Furuta pendulum - dashboard and digital twin', 'Position', [60 60 1400 780], ...
               'Color', 'w', 'CloseRequestFcn', @onClose);
g = uigridlayout(fig, [2 2], 'RowHeight', {70, '1x'}, 'ColumnWidth', {'1.1x', '1x'});

% top bar: source, controller, buttons, mode lamp
bar = uigridlayout(g, [1 11], 'ColumnWidth', {90, 120, 80, 120, 90, 90, 90, 90, 90, '1x', 200}, 'Padding', [5 5 5 5]);
bar.Layout.Column = [1 2];
uilabel(bar, 'Text', 'Source', 'HorizontalAlignment', 'right');
ddSrc  = uidropdown(bar, 'Items', {'Simulation', 'ESP32'});
ports = serialportlist("available"); if isempty(ports) || any(ports == "COM4"), ports = "COM4"; end   % the board moves port when replugged
efPort = uieditfield(bar, 'Value', char(ports(1)), 'Tooltip', 'Serial port of the ESP32');
ddCtrl = uidropdown(bar, 'Items', {'1  PID', '2  Pole placement', '3  LQR'}, 'Value', '3  LQR', ...
                    'ValueChangedFcn', @(~, ~) sendCommand());
uibutton(bar, 'Text', 'START', 'BackgroundColor', [0.2 0.65 0.3], 'FontColor', 'w', 'FontWeight', 'bold', ...
         'ButtonPushedFcn', @onStart);
uibutton(bar, 'Text', 'STOP', 'ButtonPushedFcn', @onStop);
uibutton(bar, 'Text', 'E-STOP', 'BackgroundColor', [0.95 0.3 0.3], 'FontColor', 'w', 'FontWeight', 'bold', ...
         'ButtonPushedFcn', @onEstop);
btnPush = uibutton(bar, 'Text', 'PUSH', 'ButtonPushedFcn', @onPush, 'Tooltip', 'Simulation: short torque on the pendulum');
btnRec  = uibutton(bar, 'state', 'Text', 'RECORD', 'ValueChangedFcn', @onRecord, ...
                  'Tooltip', 'Press to record, press again to save to recordings/');
recColor = btnRec.BackgroundColor;
lblStatus = uilabel(bar, 'Text', 'STOP = connect, motor off;  START = run', 'FontColor', [0.3 0.3 0.3]);
lblMode = uilabel(bar, 'Text', 'IDLE', 'FontSize', 22, 'FontWeight', 'bold', 'HorizontalAlignment', 'center', ...
                  'BackgroundColor', modeColors(1, :), 'FontColor', 'w');

% left: digital twin (CAD meshes, same frames as the Simscape model)
axT = uiaxes(g);  axT.Layout.Row = 2;  axT.Layout.Column = 1;
title(axT, 'Digital twin (CAD, driven by the measured angles)');
twin = makeTwin(axT, p);

% right: live signals
right = uigridlayout(g, [3 1]);  right.Layout.Row = 2;  right.Layout.Column = 2;
[ax1, ln1] = strip(right, '\theta_1 pendulum [deg]  (0 = upright)', [-200 200]);
[ax0, ln0] = strip(right, '\theta_0 arm [deg]', [-200 200]);
[axU, lnU] = strip(right, 'u = torque command [N\cdotm]', [-1.1 1.1]);   % tau_max = 1.04 N.m (250 rpm motor)
xlabel(axU, 't [s]');

%% ---- buttons --------------------------------------------------------------
    function onStart(~, ~)
        estop = 0;
        if ~started, startSource(); end
        sendCommand(1);
    end
    function onStop(~, ~)   % also releases the dashboard e-stop: SAFE -> IDLE
        estop = 0;
        if ~started, startSource(); end   % connect and show live angles without starting the motor
        sendCommand(0);
    end
    function onEstop(~, ~), estop = 1; sendCommand(0); end
    function onPush(~, ~)
        if strcmp(ddSrc.Value, 'Simulation') && started
            set_param([mdl '/push (dashboard)'], 'Value', '0.005');      % 0.005 N.m for ~50 ms (as in M3_hybrid.m)
            t = timer('StartDelay', 0.05, 'TimerFcn', @(~, ~) endPush(), 'StopFcn', @(tm, ~) delete(tm));
            start(t);
        end
    end
    function endPush()
        if bdIsLoaded(mdl), set_param([mdl '/push (dashboard)'], 'Value', '0'); end
    end

    function onRecord(b, ~)
        if b.Value                              % start a new recording
            rec = zeros(0, 5);  b.Text = 'SAVE';  b.BackgroundColor = [0.85 0.15 0.15];   % red while recording
            return
        end
        b.Text = 'RECORD';  b.BackgroundColor = recColor;
        if size(rec, 1) < 2, return; end
        r.t = rec(:,1) - rec(1,1);  r.th0 = rec(:,2);  r.th1 = rec(:,3);  r.u = rec(:,4);  r.mode = rec(:,5);
        r.ctrl = str2double(ddCtrl.Value(1));  r.source = ddSrc.Value;  r.date = datetime('now');
        if ~isfolder('recordings'), mkdir('recordings'); end
        file = fullfile('recordings', sprintf('%s_ctrl%d_%s.mat', r.source, r.ctrl, ...
                        char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'))));
        save(file, '-struct', 'r');
        lblStatus.Text = ['Saved ' file];
    end

    function sendCommand(startCmd)
        % start / e-stop / controller to the simulation or to the ESP32
        persistent lastStart
        if nargin < 1, if isempty(lastStart), lastStart = 0; end, startCmd = lastStart; end
        lastStart = startCmd;
        ctrl = str2double(ddCtrl.Value(1));
        if ~started, return; end
        if strcmp(ddSrc.Value, 'Simulation')
            set_param([mdl '/start (dashboard)'], 'Value', num2str(startCmd));
            set_param([mdl '/e-stop (dashboard)'], 'Value', num2str(estop));
            set_param([mdl '/ctrl (1 PID, 2 PP, 3 LQR)'], 'Value', num2str(ctrl));
        else
            write(src, uint8([165, startCmd + 2*estop, ctrl]), 'uint8');   % 0xA5, flags, ctrl
        end
    end

%% ---- data sources ---------------------------------------------------------
    function startSource()
        clearpoints(ln1); clearpoints(ln0); clearpoints(lnU);  lastDraw = -inf;  buf = zeros(0, 4);
        if strcmp(ddSrc.Value, 'Simulation')
            load_system(mdl);
            set_param(mdl, 'StopTime', 'inf', 'EnablePacing', 'on', 'PacingRate', '1');  % run in real time
            set_param([mdl '/start (dashboard)'], 'Value', '0');
            set_param([mdl '/e-stop (dashboard)'], 'Value', '0');
            set_param(mdl, 'SimulationCommand', 'start');
            t0 = tic;
            while ~strcmp(get_param(mdl, 'SimulationStatus'), 'running') && toc(t0) < 60, pause(0.05); end
            src = add_exec_event_listener([mdl '/To dashboard'], 'PostOutputs', @onSimSample);
            lblStatus.Text = 'Simulation running (real time)';
        else
            src = serialport(efPort.Value, 115200);
            configureCallback(src, 'byte', 18, @onSerial);
            btnPush.Enable = 'off';
            lblStatus.Text = ['ESP32 on ' efPort.Value];
        end
        started = true;
    end

    function onSimSample(blk, ~)
        % every 20 ms, like the ESP32 telemetry: all 500 samples/s slow the simulation below real
        % time and the buttons stop responding
        persistent tLast
        if isempty(tLast) || blk.CurrentTime < tLast, tLast = -inf; end
        if blk.CurrentTime - tLast < 0.02 - 1e-9, return; end
        tLast = blk.CurrentTime;
        d = blk.OutputPort(1).Data;            % [theta0, theta1, u, mode]
        newSample(blk.CurrentTime, d(1), d(2), d(3), d(4));
    end

    function onSerial(s, ~)
        % packet (18 bytes, sent by Furuta_M3_HIL.slx every 20 ms):
        %   0xAA 0x55, then 4 x single (little endian): theta0, theta1, u, mode
        persistent t0
        if isempty(t0), t0 = tic; end
        serialBuf = [serialBuf, read(s, s.NumBytesAvailable, 'uint8')];
        k = strfind(serialBuf, uint8([170 85]));
        while ~isempty(k) && numel(serialBuf) >= k(1) + 17
            v = double(typecast(serialBuf(k(1)+2 : k(1)+17), 'single'));
            newSample(toc(t0), v(1), v(2), v(3), v(4));
            serialBuf(1 : k(1)+17) = [];
            k = strfind(serialBuf, uint8([170 85]));
        end
    end

    function newSample(t, th0, th1, u, mode)
        % plots are only touched at a redraw: every graphics change costs a screen update
        buf(end+1, :) = [t, rad2deg(mod(th1 + pi, 2*pi) - pi), rad2deg(th0), u];
        if btnRec.Value, rec(end+1, :) = [t th0 th1 u mode]; end
        if t - lastDraw < 0.1, return; end       % redraw at 10 frames/s (faster redraws slow the simulation below real time)
        lastDraw = t;
        addpoints(ln1, buf(:,1), buf(:,2));  addpoints(ln0, buf(:,1), buf(:,3));  addpoints(lnU, buf(:,1), buf(:,4));
        buf = zeros(0, 4);
        xl = [max(0, ceil(t) - win), max(win, ceil(t))];     % scroll in 1 s steps: each XLim change is slow
        if ~isequal(ax1.XLim, xl), for ax = [ax1 ax0 axU], ax.XLim = xl; end, end
        twin.arm.Matrix  = armT(th0, p);
        twin.pend.Matrix = armT(th0, p) *makehgtform('translate', p.pivot) * makehgtform('zrotate', th1);
        mode = round(mode);
        if mode >= 0 && mode <= 3 && ~strcmp(lblMode.Text, modeNames{mode + 1})
            lblMode.Text = modeNames{mode + 1};  lblMode.BackgroundColor = modeColors(mode + 1, :);
        end
        drawnow limitrate
    end

    function onClose(~, ~)
        try
            if strcmp(ddSrc.Value, 'Simulation') && bdIsLoaded(mdl)
                set_param(mdl, 'SimulationCommand', 'stop');
            elseif ~isempty(src)
                write(src, uint8([165, 0, 3]), 'uint8');      % motor off before closing
            end
        catch
        end
        delete(src);  delete(fig);
    end
end

% =============================================================================
function T = armT(th0, p)
% motor joint about world z, then the URDF origin of the arm link (as in the Simscape model)
r = p.cad.arm_rpy;
T = makehgtform('zrotate', th0) * makehgtform('translate', p.cad.arm_xyz) * ...
    makehgtform('zrotate', r(3)) * makehgtform('yrotate', r(2)) * makehgtform('xrotate', r(1));
end

function twin = makeTwin(ax, p)
% CAD meshes in hgtransforms: the dashboard only changes the two transform matrices
hold(ax, 'on');  axis(ax, 'equal');  view(ax, 35, 20);  grid(ax, 'on');
ax.XLim = [-0.15 0.15];  ax.YLim = [-0.1 0.2];  ax.ZLim = [-0.03 0.25];   % box top at z = 0
mesh = @(file, parent, col, n) patch(ax, reducepatch(stl2fv(file), n), 'Parent', parent, ...
    'FaceColor', col, 'EdgeColor', 'none', 'FaceLighting', 'gouraud');
mesh('cad/meshes/base_link.STL', ax, [0.8 0.8 0.8], 4000);
twin.arm  = hgtransform(ax);  twin.pend = hgtransform(ax);
mesh('cad/meshes/L1.STL', twin.arm,  [0.2 0.4 0.8], 4000);
mesh('cad/meshes/L2.STL', twin.pend, [0.85 0.2 0.2], 1);
camlight(ax, 'headlight');  xlabel(ax, 'x');  ylabel(ax, 'y');  zlabel(ax, 'z');
twin.arm.Matrix  = armT(0, p);
twin.pend.Matrix = armT(0, p) *makehgtform('translate', p.pivot) * makehgtform('zrotate', pi);
end

function fv = stl2fv(file)
tr = stlread(file);
fv = struct('vertices', tr.Points, 'faces', tr.ConnectivityList);
end

function [ax, ln] = strip(parent, ttl, yl)
ax = uiaxes(parent);  grid(ax, 'on');  title(ax, ttl);  ax.YLim = yl;  ax.XLim = [0 10];
ln = animatedline(ax, 'LineWidth', 1.5, 'MaximumNumPoints', 600);   % 12 s at 50 samples/s
end
