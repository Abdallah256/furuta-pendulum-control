function p = params()
%PARAMS  Physical parameters of the Furuta pendulum, taken from the CAD model
%   (cad/furuta.urdf = corrected SolidWorks export).
%
%   theta0 = arm angle, theta1 = pendulum angle (0 = upright), tau = motor torque
%
%   MATERIALS: the arm is 3D printed in PLA, the pendulum rod is aluminium.
%   The CAD export had no material (SolidWorks default density 1000 kg/m^3), so
%   every mass and inertia below is multiplied by (density/1000).
%   Other values: PETG 1270, ABS 1040, steel 7850 kg/m^3. If a part is weighed:
%   density = 1000 * measured mass / CAD mass at 1000 kg/m^3.

%% 0) Materials
p.rho_arm  = 1240;            % arm: PLA, solid print (100% infill)   [kg/m^3]
p.rho_pend = 2700;            % pendulum rod: aluminium                [kg/m^3]
sa = p.rho_arm/1000;          % scale factors from the CAD export (1000 kg/m^3)
sp = p.rho_pend/1000;

%% 1) Raw numbers from the CAD export (at 1000 kg/m^3), scaled to the real materials
% Arm (link L1). Motor axis = y axis of the L1 frame, the arm points along -z.
p.arm.m   = sa * 0.0930097;                                   % mass               [kg]
p.arm.com =      [8.396e-07  0.0072539  -0.0514268];          % centre of mass     [m]
p.arm.I   = sa * [5.74735e-05  5.98950e-05  1.89402e-05];     % Ixx Iyy Izz at COM [kg.m^2]
p.arm.P   = sa * [5.21314e-06 -9.27277e-10  6.07027e-10];     % Iyz Izx Ixy at COM [kg.m^2]

% Pendulum (link L2). Origin = pivot hole, y = along the pendulum, z = pivot axis.
p.pend.m   = sp * 0.00442402;                                 % mass               [kg]
p.pend.com =      [-3.8818e-05  0.0498505  0.0075];           % centre of mass     [m]
p.pend.I   = sp * [7.45177e-06  4.62331e-08  7.44253e-06];    % Ixx Iyy Izz at COM [kg.m^2]
p.pend.P   = sp * [-6.5488e-13  1.0002e-13 -8.56065e-09];     % Iyz Izx Ixy at COM [kg.m^2]

p.pivot = [0  0.016490  -0.101801];   % pendulum pivot in the arm frame [m]

%% 2) The parameters of the TA model
p.m1 = p.pend.m;                          % pendulum mass
p.l1 = p.pend.com(2);                     % pivot -> pendulum centre of mass (along the pendulum)
p.J1 = p.pend.I(3);                       % pendulum inertia about its COM, about the pivot axis
p.L0 = -p.pivot(3) - p.pend.com(3);       % motor axis -> pendulum centre of mass (along the arm)
p.J0 = p.arm.I(2) + p.arm.m*(p.arm.com(1)^2 + p.arm.com(3)^2);  % arm about motor axis (parallel axis)
p.g  = 9.81;                              % gravity                       [m/s^2]
p.tau_max = 0.20;                         % torque limit we allow the controller [N.m]
% Motor GA25-370 12 V 250 rpm (datasheet): rated 0.42 N.m, stall 0.74-0.88 N.m.
% 0.2 N.m is about half the rated torque: a safe limit with margin.

%% 3) Motor and gearbox constants (GA25-370, 12 V, 130 rpm version)
% The rig has the 130 rpm version. It is the same motor as the 250 rpm datasheet
% with a bigger gear ratio, so at the output shaft: speed x130/250, Kt and Ke x250/130.
% R (the winding) does not change. Replace with the 130 rpm datasheet values if available.
% Used in Milestone 2 and the swing-up (Milestone 1 checks the mechanics alone).
% The controller asks for a torque tau_cmd; the motor driver turns it into a voltage
% and the motor gives back a torque (all at the gearbox OUTPUT shaft):
%   V   = R/Kt * tau_cmd                (driver, limited to +-12 V)
%   tau = Kt*(V - Ke*theta0') / R  =  tau_cmd - b_m*theta0'
% The back-EMF term b_m = Kt*Ke/R acts like friction on the arm.
% The winding inductance is not in the datasheet; for a motor this size L/R is
% typically under 1 ms (much faster than the pendulum), so it is neglected.
gr = 250/130;                     % gear ratio of the 130 rpm version / the 250 rpm one
p.motor.N  = 34*gr;               % gear ratio (~65; 34 for 250 rpm)           [-]
p.motor.V  = 12;                  % supply voltage = driver limit (datasheet)  [V]
p.motor.R  = 12/1.5;              % R = V / stall current (1.2-1.8 A)          [Ohm]
p.motor.Kt = gr*0.81/1.5;         % Kt = stall torque / stall current          [N.m/A]
p.motor.Ke = 12/(130*2*pi/60);    % Ke = V / no-load speed (130 rpm)           [V.s/rad]
p.motor.b  = p.motor.Kt*p.motor.Ke/p.motor.R;   % back-EMF damping on the arm [N.m.s/rad]

%% 4) Friction (viscous)
% Assumed zero in the model: the arm and pendulum turn on ball bearings, and no
% hardware exists yet to measure it. On the prototype: b1 from the decay of a free
% pendulum swing, b0 from the arm coasting down after the motor is switched off.
p.b0 = 0;                         % arm joint      [N.m.s/rad]  (not in furuta_eom.m)
p.b1 = 0;                         % pendulum joint [N.m.s/rad]  (not in furuta_eom.m)

%% 5) Hardware (Milestone 3: controller on the ESP32). CHECK THESE ON THE RIG.
p.hw.Ts   = 0.002;            % controller sample time on the ESP32 (500 Hz)            [s]
p.hw.cpr0 = round(11*4*p.motor.N);  % arm: GA25-370 motor encoder, 11 pulses/rev x4 (quadrature) x gearbox
                                    %      = ~2877 counts per arm revolution
p.hw.cpr1 = 600*4;            % pendulum: 600 ppr optical encoder x4 = 2400 counts/rev (rubric: >= 360 ppr)
p.hw.fc   = 25;               % cut-off of the speed filter (filtered difference of the encoder angle) [Hz]
% ESP32 pins (Furuta_M3_HIL.slx). Defaults: change them to the real wiring,
% then run make_models('M3') so the HIL model picks them up.
p.hw.pin.enc0 = [32 33];      % arm (motor) encoder A, B
p.hw.pin.enc1 = [25 26];      % pendulum encoder A, B
p.hw.pin.ena  = 27;           % L298N ENA  (PWM = motor voltage magnitude, 1 kHz)
p.hw.pin.in   = [18 19];      % L298N IN1, IN2 (direction)
p.hw.pin.estop = 13;          % e-stop contact to GND (normally closed); the e-stop must ALSO cut motor power
p.hw.dir0 = 1;  p.hw.dir1 = 1;  p.hw.dirm = 1;   % +1/-1: make encoder and motor signs match the model
                                                 % (check by hand with furuta_dashboard, motor off)

% short names used in the TA model
p.I0 = p.J0 + p.m1*p.L0^2;   % total inertia about the motor axis
p.Jp = p.J1 + p.m1*p.l1^2;   % pendulum inertia about its pivot
p.h  = p.m1*p.L0*p.l1;       % coupling term m1*L0*l1
end
