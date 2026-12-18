function p = params()
%PARAMS  Physical parameters of the Furuta pendulum, taken from the CAD model
%   (cad/furuta.urdf, made from the SolidWorks export by tools/fix_urdf_v2.m).
%
%   theta0 = arm angle, theta1 = pendulum angle (0 = upright), tau = motor torque
%
%   RIG V2: the motor stands vertical, the arm is the printed encoder holder on the
%   motor shaft (brass coupler), the pendulum is a 5 mm steel Allen key in a blue
%   aluminium coupler on the encoder shaft.
%   MASSES WEIGHED (2026-12-06, kitchen scale, 1 g steps): holder + brass coupler 23 g,
%   encoder 82 g, Allen key 24 g, blue coupler 9 g. Allen key measured: legs 118.15 x 33.4 mm
%   (the CAD key was 87.6 x 28.3, so fix_urdf_v2.m stretches it). Each part's mass is spread
%   over its CAD shape (uniform density), so the inertias follow the real masses.

%% 1) Link numbers from the CAD (cad/furuta.urdf)
% Arm (link L1). Motor axis = y axis of the L1 frame, the arm points along -z.
p.arm.m   = 0.105;                                            % mass               [kg]
p.arm.com = [-1.48495e-05  -0.00638752  0.000710973];         % centre of mass     [m]
p.arm.I   = [3.88015e-05  2.21438e-05  3.40043e-05];          % Ixx Iyy Izz at COM [kg.m^2]
p.arm.P   = [-4.4019e-07  2.59702e-09  6.95274e-09];          % Iyz Izx Ixy at COM [kg.m^2]

% Pendulum (link L2). Origin = on the pivot axis, level with the centre of mass,
% y = along the pendulum (upright), z = pivot axis.
p.pend.m   = 0.033;                                           % mass               [kg]
p.pend.com = [0  0.0319686  0];                               % centre of mass     [m]
p.pend.I   = [5.26164e-05  8.66164e-06  4.42995e-05];         % Ixx Iyy Izz at COM [kg.m^2]
p.pend.P   = [1.37014e-05  1.327e-09  -9.04243e-09];          % Iyz Izx Ixy at COM [kg.m^2]

p.pivot = [-1.63712e-05  -1.4674e-06  -0.059737];   % pendulum pivot in the arm frame [m]
% where the arm frame sits on the base (URDF joint theta0 origin): base z = up
p.cad.arm_xyz = [0 0 0.1174487];   % motor axis point level with the pendulum axis, above the box top [m] (bracket raised 35 mm)
p.cad.arm_rpy = [pi/2 0 0];        % roll-pitch-yaw: arm frame y = base z (vertical)

%% 2) The parameters of the TA model
p.m1 = p.pend.m;                          % pendulum mass
p.l1 = p.pend.com(2);                     % pivot -> pendulum centre of mass (along the pendulum)
p.J1 = p.pend.I(3);                       % pendulum inertia about its COM, about the pivot axis
p.L0 = -p.pivot(3) - p.pend.com(3);       % motor axis -> pendulum centre of mass (along the arm)
p.J0 = p.arm.I(2) + p.arm.m*(p.arm.com(1)^2 + p.arm.com(3)^2);  % arm about motor axis (parallel axis)
p.g  = 9.81;                              % gravity                       [m/s^2]
p.tau_max = 2.0;                          % torque limit we allow the controller [N.m]
% Measured motor (section 3): stall torque = 12 V * Kt/R = 2.5 N.m at the output shaft.
% 2.0 N.m = 80 % of it (1.2 N.m, half, let PID and pole placement swing the arm past 35 deg
% once the rotor fit raised Jm to 0.025). At speed the 12 V limit cuts it further (back-EMF).
% (Was 0.2 N.m with the datasheet motor; with the measured heavy rotor 0.2 N.m cannot
%  catch the pendulum from 10 deg: M2_control.m failed every requirement.)

%% 3) Motor and gearbox constants (GA25-370, 12 V, 130 rpm version) - MEASURED 2026-12-07
% motor_id_fit.m + tools/motor_id/motor_id.ino (recordings/motor_id_20261207_005036.mat):
% voltage steps 5-12 V both ways on the arm alone (Allen key removed), V = COMMANDED volts
% (duty x 12 V, the same as the HIL model), so the L298N losses are inside these numbers.
%   steady speed vs V -> Ke = 1.39 V.s/rad (datasheet-scaled value was 0.88), no-load 78 rpm (not 130)
%   multimeter        -> R  = 6.6 Ohm (datasheet estimate was 8)
%   time constant T = 0.035 s (fits 0.017-0.052) -> J = T*b_m = 1.0e-2 kg.m^2 about the motor axis;
%   a fit on a swing-up run gave 2.5e-2 (used, see Jm below). Either way it is >60x the arm +
%   pendulum: the motor's rotor seen through the ~65:1 gearbox (x N^2).
% Used in Milestone 2 and the swing-up (Milestone 1 checks the mechanics alone).
% The controller asks for a torque tau_cmd; the motor driver turns it into a voltage
% and the motor gives back a torque (all at the gearbox OUTPUT shaft):
%   V   = R/Kt * tau_cmd                (driver, limited to +-12 V)
%   tau = Kt*(V - Ke*theta0') / R  =  tau_cmd - b_m*theta0'
% The back-EMF term b_m = Kt*Ke/R acts like friction on the arm.
% The winding inductance is not in the datasheet; for a motor this size L/R is
% typically under 1 ms (much faster than the pendulum), so it is neglected.
p.motor.rpm = 250;                % FITTED MOTOR: 250 (GA25-370 12V 250RPM, since 2026-12-18) or 130 (the old one,
                                  % all numbers above/below were measured on it; it had play in the gearbox).
N130 = 34*250/130;                % the 130 rpm version's gear ratio (the 250 rpm one has 34, same motor)
p.motor.N  = 34*250/p.motor.rpm;  % gear ratio [-]
r = p.motor.N/N130;               % shortcut: the 250 rpm values are the 130 rpm ones scaled by the gear ratio
                                  % (Ke, Kt x r; Jm x r^2). Re-measure with motor_id.ino / motor_id_fit.m.
p.tau_max = 2.0*r;                % torque limit scales with Kt: 80 % of stall (2.0 N.m -> 1.04 N.m)
p.motor.V  = 12;                  % supply voltage = driver limit              [V]
p.motor.R  = 6.6;                 % winding resistance (multimeter)            [Ohm]
p.motor.Ke = 1.39*r;              % back-EMF constant at the output shaft      [V.s/rad]
p.motor.Kt = p.motor.Ke;          % torque constant = Ke in SI units           [N.m/A]
p.motor.b  = p.motor.Kt*p.motor.Ke/p.motor.R;   % back-EMF damping on the arm = 0.29 [N.m.s/rad]
p.motor.Jm = 2.5e-2*r^2;          % rotor inertia at the output shaft [kg.m^2]. Fitted on the rig run of
                                  % 2026-12-07 (run17): arm acceleration vs torque command and arm speed while
                                  % swinging, th0'' = 39.4*u - 9.4*th0' (R^2 0.84) -> I0 = 0.025, b_m = 0.24.
                                  % (The step test's time constant, 0.017-0.052 s, gave only 1.0e-2.)
p.motor.kb = 0.65;                % back-EMF BRAKING in closed loop on the rig = kb*Ke (only in Furuta_M3_Sim).
                                  % Three rig checks agree on 0.5-0.67: least squares on run17/19 (0.67), replaying
                                  % run19's commands into the model (0.5-0.6), and the arm run-away of run16 when the
                                  % swing-up cancelled the full b_m. With 0.65 Furuta_M3_Sim repeats the rig: E_ref 0.30
                                  % spins over the top at 8.1 rad/s (rig 8.6), E_ref 0.03 catches at 1.70 s (rig 1.78).
                                  % (Steady speed vs voltage still gives Ke = 1.39: the reason is not known - likely the
                                  % L298N's PWM switching. The controllers keep the full b_m, M2 covers the error.)
p.motor.Vc = 0.7;                % friction voltage at steady speed (step test) [V]. Only in Furuta_M3_Sim,
                                  % together with the HIL's start-voltage compensation V0/V0k (section 5);
                                  % the linear model and M2 leave both out.

%% 4) Friction (viscous)
% Used by the Simscape joints, furuta_eom.m and linear_model.m.
% b1 is an ESTIMATE (encoder bearings): a free swing dies out with time constant
% 2*Jp/b1 = 3 s. Without it the pendulum swings forever after STOP. MEASURE IT on the rig:
% let the pendulum swing freely, fit the amplitude decay exp(-t/T), then b1 = 2*Jp/T.
% b0 = 0: the motor's back-EMF (b_m, section 3) brakes the arm far more than its bearing.
p.b0 = 0;                         % arm joint      [N.m.s/rad]
p.b1 = 7.3e-5;                    % pendulum joint [N.m.s/rad]  MEASURED 2026-12-07 (was the estimate 5e-5):
                                  % free swing from ~85 deg, 25 peaks, fit exp(-t/T) -> T = 2.15 s, b1 = 2*Jp/T.
                                  % The decay is closer to linear (Coulomb, ~2.5e-4 N.m: -2.7 deg per half swing),
                                  % so this viscous b1 is the equivalent value. Period 0.560 s (model 0.546 s).
p.b1c = 2.5e-4;                   % the same bearing as Coulomb friction [N.m] (2.7 deg lost per half swing).
                                  % Used instead of b1 in Furuta_M3_Sim: at swing-up speeds (~10 rad/s) the
                                  % viscous b1 takes ~3x too much energy and the simulated swing-up stalled
                                  % at ~145 deg while the rig reached the top.

%% 5) Hardware (Milestone 3: controller on the ESP32). CHECK THESE ON THE RIG.
p.hw.Ts   = 0.002;            % controller sample time on the ESP32 (500 Hz)            [s]
p.hw.cpr0 = round(11*4*p.motor.N);  % arm: GA25-370 motor encoder, 11 pulses/rev x4 (quadrature) x gearbox
                                    %      = ~2877 counts per arm revolution
p.hw.cpr1 = 600*4;            % pendulum: 600 ppr optical encoder x4 = 2400 counts/rev (rubric: >= 360 ppr)
p.hw.fc   = 25;               % cut-off of the speed filter (filtered difference of the encoder angle) [Hz]
p.hw.fcb  = 1e6;              % 2026-12-13 rig A/B: OFF (15 Hz cut torque jumps ~1/3 but raised theta1 sway 3.3 -> 5.5 deg). extra speed low-pass used ONLY while balancing [Hz] (1e6 = off). Added 2026-12-12
                              % after the TA saw the rig vibrate: the encoder-speed noise times the gains made
                              % the torque flip between about +-2 N.m every sample. Simulation: torque jumps -89 %.
% ESP32 pins (Furuta_M3_HIL.slx). Defaults: change them to the real wiring,
% then run make_models('M3') so the HIL model picks them up.
p.hw.pin.enc0 = [32 33];      % arm (motor) encoder A, B
p.hw.pin.enc1 = [25 26];      % pendulum encoder A, B
p.hw.pin.ena  = 27;           % L298N ENA  (PWM = motor voltage magnitude, 1 kHz)
p.hw.pin.in   = [18 19];      % L298N IN1, IN2 (direction)
p.hw.pin.estop = 13;          % e-stop contact to GND (normally closed); the e-stop must ALSO cut motor power
p.hw.dir0 = -1;  p.hw.dir1 = -1;  p.hw.dirm = -1; % +1/-1: make encoder and motor signs match the model
                                                  % dirm: the kick (u = +0.1) moved the arm to theta0 = -10 deg -> flipped
                                                  % (checked by hand on the rig 2026-12-06: both encoders were reversed vs the twin)
p.hw.V0 = 3.3;                % start voltage: the motor + L298N need ~2.9-3.6 V (duty x 12 V) before the arm moves
                              % (ramp test 2026-12-06: 2.87/3.11 V one way, 3.15/3.58 V the other). The HIL model adds
                              % V0 to every |V| above Vmin (dead-zone compensation). 2.8 V was too low: the motor
                              % stalled and beeped (PWM whine) during the swing-up; 3.3 V = mean breakaway.
p.hw.V0k  = 0.7;              % kinetic friction voltage, used instead of V0 once the arm moves = the friction
                              % voltage Vc of the motor test (section 3). It was 2.0-2.9 V, tuned by hand on the rig
                              % while the model still had the datasheet motor (its torques were ~70x too small).
p.hw.wmove = 0.5;             % arm speed above which it counts as moving [rad/s]. With V0 also while moving the rig
                              % arm was over-driven (swung to +-125 deg and hit the 180 deg limit, 2026-12-07).
p.hw.Vmin = 0.05;            % |V| below this -> motor off, so a near-zero command does not stall-hum at V0
p.hw.Vramp = 0.5;            % V5 (2026-12-13): V0/V0k fade in linearly over the first Vramp volts of |V| instead of
                              % a step. The step gave a 6.6 V jolt at every torque zero crossing (rig shaking while balancing).
                              % 0.5 V = 0.1 N*m: swing-up commands (~1 N*m) still get full V0. Sim: 1.0 V lost the catch with PID; 0.5 V all pass.

% short names used in the TA model
% The Allen key is BENT (short leg along the pivot axis), not a thin straight rod, so
% three terms of its inertia that a thin rod does not have are added (Iyy, Ixx - Izz,
% and the product Iyz). For a thin rod they are 0 and this is exactly the TA model.
% Checked in M1_model.m: Simscape and the equations agree to ~1e-5 rad with them
% (1 rad apart without).
p.I0 = p.J0 + p.motor.Jm + p.m1*p.L0^2 + p.pend.I(2);  % total inertia about the motor axis
                                            % (arm + motor rotor + pendulum, + Iyy of the key)
p.Jp = p.J1 + p.m1*p.l1^2;                  % pendulum inertia about its pivot
p.h  = p.m1*p.L0*p.l1 + p.pend.P(1);        % coupling term m1*L0*l1 (+ Iyz of the bent key)
p.Ja = p.m1*p.l1^2 + p.pend.I(1) - p.pend.I(2);  % arm inertia added by a leaning pendulum, x sin^2(theta1)
                                            % (thin rod: = Jp; only in the nonlinear equations)
end
