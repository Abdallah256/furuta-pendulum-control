# Furuta Pendulum – Presentation Guide in MATLAB (V2)

This is a screen-by-screen script for presenting the project **live in MATLAB**. Every screenshot below was taken from this project in MATLAB R2025b.

For each screen there are three parts:
- **Open / Do**: what to open or click.
- The screenshot of what you will see.
- **Say**: the explanation for the TA.

The full derivations are in `EXPLANATION.pdf`. This guide is for the live demo.

**Our plant:** arm 3D printed in PLA (115 g), pendulum rod in aluminium (11.9 g), and a GA25-370 DC motor (12 V, 250 rpm) modelled from its datasheet in Milestone 2. The controllers' torque command is limited to 0.2 N·m, about half the motor's rated 0.42 N·m.

---

## Before the TA arrives

1. **Restart MATLAB.** A fresh session avoids leftover variables and temporary files.
2. Go to the `V2` folder (Current Folder bar) and type `clc` in the Command Window.
3. Open these files in the editor tabs: `params.m`, `cad/furuta.urdf`, `furuta_eom.m`, `linear_model.m`, `controllers.m`, `setup_workspace.m`, `M1_model.m`, `M2_control.m`, `demo_balance.m`.
4. **Layout tip.** Drag the line between the editor and the Command Window:
   - make the **editor** tall when you show code;
   - make the **Command Window** tall when you show results.
5. Optional: type `format compact` so the outputs fit on screen. The screenshots below use it.
6. **Run sections with Ctrl+Enter:** put the cursor inside a `%%` section and press Ctrl+Enter. This runs only that section.

The order of the talk:
1. CAD and parameters
2. Equations
3. Simscape model
4. Milestone 1
5. Controllers
6. Milestone 2
7. 3D demo: each controller balancing (`demo_balance.m`)

---

# Part 1 — From the CAD to the parameters

## 1.1 The project and the parameters file

**Open:** `params.m` (scroll to the top).

![params.m – top of the file](guide/A01_params_top.png)

**Say:**
- "On the left are the project files:
  - `cad` holds the CAD model;
  - `figures` holds all the results;
  - `tools` holds the script that builds the Simulink models;
  - the `.m` files are the theory, and the `.slx` files are the Simulink models."
- "`params.m` is the **only place where numbers are typed**. Every other file reads them from here."
- "Our CAD was exported from SolidWorks with **no material**, so SolidWorks used 1000 kg/m³ for everything. We correct this with the real materials: **PLA, 1240 kg/m³** for the 3D-printed arm, and **aluminium, 2700 kg/m³** for the pendulum rod."

## 1.2 Raw CAD numbers, then the TA parameters

**Do:** scroll down to section 1.

![params.m – CAD numbers and TA parameters](guide/A02_params_values.png)

Below that (the screenshot still shows the older τmax comment), the file now ends with the torque limit, the motor constants and the friction:

```matlab
p.g  = 9.81;                              % gravity                       [m/s^2]
p.tau_max = 0.20;                         % torque limit we allow the controller [N.m]
% Motor GA25-370 12 V 250 rpm (datasheet): rated 0.42 N.m, stall 0.74-0.88 N.m.
% 0.2 N.m is about half the rated torque: a safe limit with margin.

%% 3) Motor and gearbox constants (GA25-370 datasheet, 12 V, 250 rpm)
% Used in Milestone 2 and the swing-up (Milestone 1 checks the mechanics alone).
% The controller asks for a torque tau_cmd; the motor driver turns it into a voltage
% and the motor gives back a torque (all at the gearbox OUTPUT shaft):
%   V   = R/Kt * tau_cmd                (driver, limited to +-12 V)
%   tau = Kt*(V - Ke*theta0') / R  =  tau_cmd - b_m*theta0'
% The back-EMF term b_m = Kt*Ke/R acts like friction on the arm.
% The winding inductance is not in the datasheet; for a motor this size L/R is
% typically under 1 ms (much faster than the pendulum), so it is neglected.
p.motor.N  = 34;                  % gear ratio (datasheet)                     [-]
p.motor.V  = 12;                  % supply voltage = driver limit (datasheet)  [V]
p.motor.R  = 12/1.5;              % R = V / stall current (1.2-1.8 A)          [Ohm]
p.motor.Kt = 0.81/1.5;            % Kt = stall torque / stall current          [N.m/A]
p.motor.Ke = 12/(250*2*pi/60);    % Ke = V / no-load speed (250 rpm)           [V.s/rad]
p.motor.b  = p.motor.Kt*p.motor.Ke/p.motor.R;   % back-EMF damping on the arm [N.m.s/rad]

%% 4) Friction (viscous)
% Assumed zero in the model: the arm and pendulum turn on ball bearings, and no
% hardware exists yet to measure it. On the prototype: b1 from the decay of a free
% pendulum swing, b0 from the arm coasting down after the motor is switched off.
p.b0 = 0;                         % arm joint      [N.m.s/rad]  (not in furuta_eom.m)
p.b1 = 0;                         % pendulum joint [N.m.s/rad]  (not in furuta_eom.m)
```

**Say:**
- **Section 0:** the two densities, and the scale factors `sa = 1.24` and `sp = 2.70`.
  - Mass = density × volume, and inertia = ∫ r² dm, so both are proportional to the density.
  - The centres of mass do **not** change, which is why the `com` lines have no `sa` or `sp`.
- **Section 1:** these are the raw numbers from the URDF file, for each link:
  - the mass, the centre of mass, the moments of inertia (Ixx Iyy Izz), and the products of inertia;
  - all of them are about the centre of mass, in that link's own frame.
- **Section 2** computes the TA model parameters from them:
  - `m1` = pendulum mass = **11.9 g**;
  - `l1` = pivot → pendulum centre of mass = **49.9 mm**;
  - `J1` = Izz of the pendulum (about the axis parallel to the pivot axis) = 2.01e-5 kg·m²;
  - `L0` = motor axis → pendulum centre of mass along the arm = 101.8 − 7.5 = **94.3 mm**. The 7.5 mm is half the rod thickness;
  - `J0` = arm inertia about the motor axis, using the **parallel axis theorem**: Iyy + m·d², where d is the distance of the centre of mass from the motor axis. J0 = 3.79e-4 kg·m².
- Below that are the short names used in the TA model:
  - I0 = J0 + m1·L0²
  - Jp = J1 + m1·l1²
  - h = m1·L0·l1
- **Section 3, the motor** (GA25-370 datasheet): gear ratio 34 (printed in the datasheet), and calculated from it: R = 12 V / 1.5 A = 8 Ω, Kt = 0.81 N·m / 1.5 A = 0.54 N·m/A, Ke = 12 V / 26.2 rad/s = 0.46 V·s/rad.
  - "The controller asks for a torque. The driver turns it into a voltage, V = (R/Kt)·τ, and the motor gives the torque back **minus a braking term** b_m·θ0', from the back-EMF. b_m = Kt·Ke/R = 0.031 N·m·s/rad."
  - "Milestone 1 checks the mechanics alone, so there the motor is an ideal torque source. Milestone 2 and the swing-up include this motor model."
- **Section 4, friction:** b0 = b1 = 0, **assumed** (ball bearings, no hardware yet).
  - "On the prototype we measure b1 from how fast a free pendulum swing dies out, and b0 from the arm coasting down."

## 1.3 The corrected URDF

**Open:** the `furuta.urdf` tab and scroll to the joints.

![furuta.urdf – the two joints](guide/A03_urdf.png)

**Say:**

**What a URDF is:**
- An XML description of a robot: **links**, which are bodies with mass and inertia, connected by **joints**.

**What was wrong in the SolidWorks export:**
- Both joints were **`fixed` with axis 0 0 0**, so the robot could not move. The export log says the joint creation failed.
- The pendulum was attached to the **base** instead of to the arm.
- No material was set.

**How we fixed it:**
- `theta0` (the motor) is `continuous`: base → arm, turning about **L1's y axis**. After the 90° roll in `rpy`, that axis is vertical: the motor shaft.
- `theta1` (the pendulum) is `continuous`: arm → pendulum.
  - Its origin is the **pivot hole**. We measured the hole in the STL mesh: 101.8 mm along the arm and 16.5 mm up.
  - Its axis is **L1's z axis**, the arm's long axis.
- `rpy = 0 0 0` on the pendulum joint means **joint angle 0 = upright**, the same as the TA model.
- The masses and inertias in the URDF are scaled to PLA and aluminium, the same as in `params.m`.
- MATLAB's `importrobot` and `smimport` both read the file as a 2-joint chain.

---

# Part 2 — The equations

## 2.1 Nonlinear equations of motion

**Open:** `furuta_eom.m`

![furuta_eom.m](guide/A04_eom.png)

**Say:**
- "We wrote the kinetic and potential energy and applied **Lagrange's equation** to each angle. The result is a 2×2 system: **M(θ1)·[θ0''; θ1''] = rhs**."
- The **mass matrix** is `[I0 + Jp·sin²θ1, h·cosθ1; h·cosθ1, Jp]`.
  - The off-diagonal term `h·cosθ1` is the **coupling**: moving the arm moves the pendulum.
- The **right-hand side** has three kinds of terms:
  - the motor torque τ;
  - centrifugal and Coriolis terms, which contain speed²;
  - **gravity**, `m1·g·l1·sin θ1`.
- `M \ rhs` solves for the two accelerations, and the function returns the state derivative. `ode45` integrates it.

## 2.2 The TA linear model

**Open:** `linear_model.m`

```matlab
function [A, B, C, D] = linear_model(p, eq)
%LINEAR_MODEL  TA state-space model of the Furuta pendulum.
%
%   [A,B,C,D] = linear_model(p)          about the UPRIGHT equilibrium (theta1 = 0)
%   [A,B,C,D] = linear_model(p, 'down')  about the HANGING equilibrium (theta1 = pi)
%
%   x = [theta0; theta0_dot; theta1; theta1_dot],  u = tau,  y = [theta0; theta1]
%   (for 'down' the third state is the deviation theta1 - pi)
%
%   TA equations of motion (linearised about theta1 = 0):
%       I0*theta0'' + h*theta1''             = tau
%       h *theta0'' + Jp*theta1'' - m1*g*l1*theta1 = 0
%
%   In matrix form  [I0 h; h Jp] * [theta0''; theta1''] = [tau; m1*g*l1*theta1]
%   so we just multiply by the inverse of the 2x2 matrix (determinant Delta).
%
%   Hanging: theta1 = pi + d, so sin(theta1) = -d and cos(theta1) = -1.
%   Then h -> -h and gravity pulls back:  [I0 -h; -h Jp] * [theta0''; d''] = [tau; -m1*g*l1*d]

if nargin < 2, eq = 'up'; end
Delta = p.I0*p.Jp - p.h^2;
mgl   = p.m1*p.g*p.l1;

switch eq
    case 'up'
        a23 = -p.h*mgl / Delta;      % = -m1^2*g*L0*l1^2 / Delta
        a43 =  p.I0*mgl / Delta;     % > 0  -> poles +-sqrt(a43): unstable
        b2  =  p.Jp / Delta;
        b4  = -p.h  / Delta;
    case 'down'
        a23 = -p.h*mgl / Delta;
        a43 = -p.I0*mgl / Delta;     % < 0  -> poles +-j*sqrt(-a43): oscillates
        b2  =  p.Jp / Delta;
        b4  =  p.h  / Delta;
    otherwise
        error('eq must be ''up'' or ''down''');
end

A = [0 1  0  0;
     0 0 a23 0;
     0 0  0  1;
     0 0 a43 0];
B = [0; b2; 0; b4];
C = [1 0 0 0;
     0 0 1 0];
D = [0; 0];
end
```

**Say:**

**Where it comes from:**
- Near upright: sin θ1 ≈ θ1, cos θ1 ≈ 1, and products of speeds ≈ 0. The equations become the TA's:
  `[I0 h; h Jp]·[θ0''; θ1''] = [τ; m1·g·l1·θ1]`
- We multiply by the inverse of that matrix. Its determinant is **Δ = I0·Jp − h²**. That gives:
  `a23 = −h·m1·g·l1/Δ`, `a43 = I0·m1·g·l1/Δ`, `b2 = Jp/Δ`, `b4 = −h/Δ`.

**What the matrices mean:**
- State x = [θ0, θ0', θ1, θ1'].
- C picks out θ0 and θ1: we have two encoders.

**About the TA slide:**
- Its **b2 and b4 match** ours.
- Its **a23 and a43 do not follow from its own equations**. Inverting the 2×2 matrix proves ours.

**The hanging equilibrium** (`linear_model(p, 'down')`, the second case in the file):
- θ1 = π + d, so sin θ1 ≈ −d and cos θ1 ≈ −1. h and the gravity term change sign.
- a43 and b4 flip sign, so the poles become **±11.6j** instead of ±11.6: hanging is stable.

**The motor** (`linear_model(p, eq, true)`, the last lines of the file):
```matlab
if motor
    A(:, 2) = A(:, 2) - B*p.motor.b;     % back-EMF: tau = tau_cmd - b_m*theta0'
end
```
- "The motor gives τ = τ_cmd − b_m·θ0'. Putting that into x' = A·x + B·τ only changes the θ0' column of A. B stays the same."
- "Milestone 1 uses the model without the motor; Milestone 2 designs every controller on the model **with** it." 

---

# Part 3 — The Simscape model

## 3.1 Open-loop model (Milestone 1)

**Open:** `Furuta_OpenLoop.slx`

![Furuta_OpenLoop.slx](figures/model_open_loop.png)

**Say:**
- "**Motor torque tau** is a constant input, `tau_in`, which is 0 in our tests. It goes into the **Simscape plant**."
- "The plant outputs the state **x** = [θ0, θ0', θ1, θ1']."
- "**log x** (To Workspace) saves x so the script can compare it with the equations."
- "**rad to deg** (Gain 180/π) and the **Demux** feed the two scopes. T2 and T4 terminate the two speed signals we don't plot."

## 3.2 Inside the plant – built from our CAD

**Do:** double-click **Furuta pendulum (Simscape)**.

![Inside the Simscape plant](figures/model_simscape_plant_CAD.png)

**Say:** "Simscape does **not** use our equations. We describe the machine, and Simscape builds the equations itself. That is why it is an independent check. Following the frame lines:"

1. **World:** the fixed ground, with z pointing up.
   - **Mechanism Configuration** sets gravity.
   - The **Solver Configuration** (f(x)=0) is needed by every Simscape network.
2. **Base (CAD):** the base and motor STL, fixed to the world. It is only for the picture.
3. **Arm joint (θ0):** a revolute joint about the vertical axis. This is the motor.
4. **URDF arm origin:** moves to the arm's CAD frame. These are the same numbers as the URDF joint origin.
5. **Arm L1 (CAD):** the arm's STL with our PLA mass and inertia.
6. **To pendulum pivot:** moves to the pivot hole (`p.pivot`).
7. **Pendulum joint (θ1):** the free pivot. It has no motor, which is what makes the system **under-actuated**.
8. **Pendulum L2 (CAD):** the aluminium rod.

- The thin red lines are **physical signals**:
  - **tau to PS** converts the Simulink torque into a physical torque in N·m;
  - the joints' measured angle **q** and speed **w** go out through the four **PS→SL** converters to the **Mux**, which forms x.

## 3.3 The motor joint settings

**Do:** double-click **Arm joint (θ0)**.

![Revolute Joint dialog](guide/B03_joint.png)

**Say:**
- **State Targets.** The initial angle and speed are `x0(1)` and `x0(2)`, read from the workspace, with **High priority** so they are applied exactly.
- **Actuation.**
  - **Torque: Provided by Input**: this is where the motor torque enters.
  - **Motion: Automatically Computed**: the motion results from the forces; nothing is prescribed.
- **Sensing.** **Position** and **Velocity** are ticked. These are our encoders, and they give θ0 and θ0'.
- **The pendulum joint** has the same settings with `x0(3)`, `x0(4)`, but **Torque = None**: nothing drives it.

## 3.4 The CAD body with our inertia

**Do:** double-click **Arm L1 (CAD)**.

![File Solid dialog](guide/B04_filesolid.png)

**Say:**
- "**Geometry**: the shape is our STL file `cad/meshes/L1.STL`, in metres."
- "**Inertia → Type: Custom**: we type the mass properties ourselves. They are `p.arm.m`, `p.arm.com`, `p.arm.I` and `p.arm.P` from `params.m`."
- "We don't let Simscape compute them from the shape, because the real part is PLA and the encoder sits inside the arm. Using our own numbers keeps Simscape and the equations on the **same parameters**."
- The pendulum block is identical but uses `p.pend.*` (aluminium).

## 3.5 Frames copied from the URDF

**Do:** double-click **URDF arm origin**.

![Rigid Transform dialog](guide/B05_transform.png)

**Say:**
- "This is exactly the URDF joint origin: rotation X-Y-Z about the base axes by [1.5708 0 0.83085] rad, and translation [0 0 0.141] m."
- The **90° roll** makes the arm's y axis vertical. That is the motor axis.
- The **47.6° yaw** is the arm's direction in the CAD, so θ0 = 0 is the CAD pose.
- The 0.141 m translation is the arm's height above the base.

## 3.6 Gravity

**Do:** double-click **Mechanism Configuration**.

![Mechanism Configuration dialog](guide/B06_gravity.png)

**Say:** "Gravity is `[0 0 −p.g]` = [0 0 −9.81] m/s², straight down along the world z axis. That is the same direction as the base frame in the CAD."

---

# Part 4 — Milestone 1, run live

## 4.1 The Milestone 1 script

**Open:** `M1_model.m`

![M1_model.m](guide/A08_M1_script.png)

**Say:** "We compare three versions of the same plant:
1. **Simscape**, built from the CAD;
2. **our nonlinear equations**;
3. **the linear TA model**.

If 1 and 2 agree, our equations are right. If 3 agrees with 2 for small angles, the linearisation is valid."

## 4.2 Section 1 — the state-space model and its poles

**Do:** click in the first section (`clear; close all; ...`), press **Ctrl+Enter**. Then click in **section 1** and press **Ctrl+Enter**.

![Output of section 1](guide/C01_M1_poles.png)

**Say:**
- "These are A, B, C and D with our numbers: **a23 = −15.61, a43 = 134.95, b2 = 2369, b4 = −2672**."
- "The open-loop poles are **0, 0, +11.6, −11.6 rad/s**:
  - **+11.6** is in the right half plane, so the upright pendulum is **unstable**. It falls with a time constant of 1/11.6 ≈ 0.09 s.
  - **0, 0**: no equation contains θ0, because nothing pulls the arm back to a particular angle, so the arm is a double integrator.
  - **−11.6** is the stable mirror pole."
- The Workspace panel now shows A, B, C, D and `p`.

## 4.3 Section 2 — Test 1: Simscape vs our equations

**Do:** click in **section 2**, then press **Ctrl+Enter**. It takes about 10 s.

![Test 1 figure](guide/C02_M1_test1_figure.png)

**Say:**
- "The pendulum starts 30° from hanging, with no torque, for 4 s.
  - Blue is Simscape. Red dashed is our equations.
  - They lie on top of each other, for the arm (top) and for the pendulum (bottom)."
- "The arm swings too, even though there is no torque. That is the **coupling** term h·cos θ1: the swinging pendulum pushes the arm."

## 4.4 Section 3 — Test 2: falling from upright

**Do:** click in **section 3**, then press **Ctrl+Enter**.

![Test 2 figure](guide/C04_M1_test2_figure.png)

![Command Window after Tests 1 and 2](guide/C03_M1_tests.png)

**Say:**
- "The pendulum starts **2° from upright** and falls. This is the instability, shown in time."
- "All three curves agree while the angle is small. The **linear model** (black dotted) starts drifting at about **38°**, because sin θ ≈ θ no longer holds. So the TA linear model is valid **near upright**, which is where the controller works."
- Command Window: "Test 1 difference is **2.4e-3 rad (0.14°)**. Test 2 is larger only because the pendulum falls to over 90°."
- **Why not exactly zero?**
  - Simscape uses the real 3D CAD body. Its centre of mass is 0.04 mm off the rod's centre line, and it has small product-of-inertia terms.
  - Our equations assume an ideal thin rod.
  - When we give Simscape an ideal rod, the difference drops to **8e-6 rad**.
  - So the equations and the frames are correct; the 0.14° is real CAD detail.

---

# Part 5 — The controllers

## 5.1 The design file

**Open:** `controllers.m`

```matlab
function c = controllers(p)
%CONTROLLERS  Design the three Milestone 2 controllers.
%
%   c.pid  : PID on the pendulum angle     tau = Kp*th1 + Ki*int(th1) + Kd*th1'
%   c.pp   : pole placement                tau = -K*x
%   c.lqr  : LQR                           tau = -K*x
%   tau is the torque command sent to the motor driver (see params.m, section 3).
%   All designs use the linear model WITH the motor's back-EMF.

[A, B] = linear_model(p, 'up', true);    % upright, with the GA25-370 motor
p_motor = min(real(eig(A)));             % -73.5 rad/s: the arm speed, braked by the motor's back-EMF.
% Both pole-placement designs below keep this fast pole where it is: moving it
% would mean fighting the motor (bigger gains, much smaller phase margin).

%% 0) Control requirements (step 2 of the standard design procedure)
% Test: pendulum released 10 deg from upright, and a tap on the pendulum.
c.req.Ts_max   = 1.0;       % R1: theta1 settles (2% band) in less than 1 s
c.req.zeta_min = 0.7;       % R2: dominant closed-loop poles damped, zeta >= 0.7
c.req.PM_min   = 45;        % R3: phase margin >= 45 deg (loop broken at the motor input)
c.req.tau_max  = p.tau_max; % R4: |tau| <= 0.2 N.m (brief saturation allowed)
c.req.arm_max  = 30;        % R5: arm stays within +-30 deg and returns to 0
                            %     (state feedback only: the PID cannot see the arm)

%% 1) PID (tuned by pole placement on the pendulum loop)
% With the motor, the pendulum angle responds to the torque command as
%   theta1/tau = b4*s / (s^3 + a2*s^2 + a1*s + a0)
%   a2 = b_m*b2,  a1 = -a43,  a0 = -b_m*m1*g*l1/Delta      (b_m = 0 gives the TA model)
% With tau = Kp*th1 + Ki*int(th1) + Kd*th1' the closed-loop polynomial is
%   s^3 + (a2 - b4*Kd) s^2 + (a1 - b4*Kp) s + (a0 - b4*Ki)
% We pick 3 poles and solve for Kp, Ki, Kd (b4 < 0, so all gains come out positive).
a43 = A(4,3);  b4 = B(4);  b2 = B(2);
a2 = p.motor.b*b2;
a1 = -a43;
a0 = -p.motor.b*p.m1*p.g*p.l1/(p.I0*p.Jp - p.h^2);
c.pid.poles = [-10+10j, -10-10j, p_motor]; % zeta = 0.707, wn = 14 rad/s: faster than the 10.9 rad/s instability,
                                            % + the motor's own fast pole, left in place
cp = real(poly(c.pid.poles));              % [1 c2 c1 c0]
c.pid.Kd = (cp(2) - a2) / (-b4);
c.pid.Kp = (cp(3) - a1) / (-b4);
c.pid.Ki = (cp(4) - a0) / (-b4);

%% 2) Pole placement (full state feedback)
% Dominant pair: zeta = 0.707, wn = 7.07 rad/s  ->  settling time ~ 4/(zeta*wn) = 0.8 s
% Two fast real poles so the dominant pair really dominates: -15, and the motor pole.
c.pp.poles = [-5+5j, -5-5j, -15, p_motor];
c.pp.K = place(A, B, c.pp.poles);

%% 3) LQR (Bryson's rule: weight = 1 / (largest acceptable value)^2)
th0_max = deg2rad(15);                     % arm may move up to 15 deg
th1_max = deg2rad(10);                     % pendulum may lean up to 10 deg
w1_max  = deg2rad(200);                    % pendulum may turn at up to 200 deg/s
% Without the speed weight the LQR is faster but goes unstable if l1 is 20 % longer
% than in the CAD (M2_control.m section 9); this weight makes it robust.
c.lqr.Q = diag([1/th0_max^2, 0, 1/th1_max^2, 1/w1_max^2]);
c.lqr.R = 1/p.tau_max^2;                   % torque up to tau_max
c.lqr.K = lqr(A, B, c.lqr.Q, c.lqr.R);
c.lqr.poles = eig(A - B*c.lqr.K).';
```

(Section 4 of the file holds the swing-up settings.)

**Say:** all three controllers are designed on the **linear model with the motor**, then tested on the **nonlinear Simscape** plant with the motor model.

- `p_motor` = **−73.5**: the motor's own fast pole (the arm speed, braked by the back-EMF). "Both pole-placement designs leave it where it is. Moving it means fighting the motor: bigger gains and a much smaller phase margin."
- "The motor matters: the pole-placement gain we had designed without it would be **unstable** with the real motor."

### 1) PID on θ1

- With the motor, θ1 responds to the torque command as `θ1/τ = b4·s / (s³ + a2·s² + a1·s + a0)`, with a2 = b_m·b2 = 73.3, a1 = −a43 = −135.0 and a0 = −b_m·m1·g·l1/Δ = −8600. (With b_m = 0 it is the TA model's pendulum row.)
- With τ = Kp·θ1 + Ki·∫θ1 + Kd·θ1', the closed loop is
  `s³ + (a2 − b4·Kd)·s² + (a1 − b4·Kp)·s + (a0 − b4·Ki) = 0`.
- We chose poles **−10 ± 10j** (ζ = 0.707, ωn = 14 rad/s, **faster than the 10.9 rad/s instability**) and **−73.5**, the motor's pole, left in place.
- The desired polynomial is (s² + 20s + 200)(s + 73.5) = s³ + 93.5s² + 1670s + 14706. Matching coefficients (−b4 = 2672):
  - **Kd = (93.5 − 73.3)/2672 = 0.0076**
  - **Kp = (1670 + 135.0)/2672 = 0.6757**
  - **Ki = (14706 + 8600)/2672 = 8.72**
- All three gains are positive because b4 < 0. Physically: if the pendulum leans one way, push the arm the same way to get under it.

### 2) Pole placement

- τ = −K·x, using all 4 states.
- Poles **−5 ± 5j**: ζ = 0.707, settling ≈ 4/(ζ·ωn) = 0.8 s.
- Poles **−15** and **−73.5** (the motor's pole): faster, so the dominant pair sets the response.
- `K = place(A, B, poles)`.

### 3) LQR

- **Bryson's rule**: weight = 1/(largest acceptable value)².
- The limits are arm 15°, pendulum 10°, **pendulum speed 200°/s** and torque 0.2 N·m.
- `K = lqr(A, B, Q, R)`. "LQR needs no pole choice, so it takes the motor into account by itself."
- "Without the speed limit the LQR went unstable when l1 was 20 % longer than in the CAD. With it, the LQR is stable for every model error we tried (section 9 of `M2_control.m`)."

### 0) The requirements (top of the file)

**Say:** "Before designing, we set the requirements (step 2 of the standard design procedure in the project description):"
- R1: θ1 settles in **less than 1 s**;
- R2: dominant poles with **ζ ≥ 0.7**;
- R3: **phase margin ≥ 45°**;
- R4: **|τ| ≤ 0.2 N·m**;
- R5: the arm stays within **±30°** and returns to 0.

## 5.2 What the models read: `setup_workspace.m`

**Open:** `setup_workspace.m`

```matlab
%% setup_workspace  -  Variables the Simulink models need.
%  Runs automatically when a model is opened (model PreLoadFcn).
%  Change x0 / ctrl here (or in the Command Window) and press Run.

p  = params();
c  = controllers(p);

x0 = [0; 0; deg2rad(10); 0];   % initial state [theta0; theta0'; theta1; theta1']
tau_in = 0;                    % open-loop model: constant motor torque [N.m]

ctrl = 3;                      % closed-loop model: 1 = PID, 2 = pole placement, 3 = LQR

% swing-up model (Furuta_SwingUp.slx)
x0_swing = [0; 0; deg2rad(179); 0];   % hanging, 1 deg off so the swing can start
sw = c.swing;                         % swing-up settings (controllers.m, section 4)
```

**Say:**
- "This runs **automatically when a model is opened**: it is the model's PreLoadFcn. It creates every variable the blocks need:
  - `p` (parameters);
  - `c` (controllers);
  - `x0` (initial state, 10°);
  - `tau_in`;
  - `ctrl` (which controller: 1 = PID, 2 = pole placement, 3 = LQR)."
- To try another case, type in the Command Window and press Run:
  - `ctrl = 1` for PID, `ctrl = 2` for pole placement, `ctrl = 3` for LQR;
  - `x0 = [0;0;deg2rad(20);0]` for a different start.

## 5.3 Closed-loop model

**Open:** `Furuta_ClosedLoop.slx`

![Furuta_ClosedLoop.slx](figures/model_closed_loop.png)

**Say:**
- "Every model has **comment notes** (the light-blue boxes) that say what each part does: controllers, actuator, plant and data logging. The text at the top says where the variables come from."
- "The state x from the plant feeds back to **all three** controllers. This feedback line is the closed loop:
  - **PID on theta1** is a subsystem;
  - **Pole placement −Kpp\*x** and **LQR −Klqr\*x** are Gain blocks in matrix mode, which compute −K·x with `c.pp.K` and `c.lqr.K`."
- "**ctrl** picks the controller in the **Multiport Switch** (Controller select): 1 = PID, 2 = pole placement, 3 = LQR."
- "**Torque limit** (Saturation, ±0.2 N·m) clips the command to our safe motor limit."
- "**DC motor GA25-370** turns the torque command into a voltage, and the voltage into the shaft torque (next screen). It also needs x, for the arm speed."
- "**log u**, **log V** and **log x** save the motor torque, the voltage and the state; the scopes show θ0, θ1, τ and V."

**Do:** double-click **DC motor GA25-370**.

![Inside the motor subsystem](figures/model_motor.png)

**Say:**
- "**Driver: torque to volts** multiplies the command by R/Kt = 14.8 V per N·m. **Supply ±12 V** is the driver's limit; with our 0.2 N·m limit we never need more than 3 V."
- "The spinning motor generates a back-EMF, **Ke·θ0'**, which is subtracted from the voltage. What is left drives the current through the winding, **i = (V − Ke·θ0')/R** (Ohm's law), and the torque is **Kt·i**."
- "So the shaft torque is the command minus b_m·θ0': the motor brakes the arm." 

## 5.4 Inside the PID

**Do:** double-click **PID on theta1**.

![PID subsystem](figures/model_pid.png)

**Say:**
- "Two **Selectors** pick θ1 (element 3) and θ1' (element 4) out of x."
- "θ1 goes to **Kp**, and through the **Integrator (1/s)** to **Ki**. θ1' goes to **Kd**. The **Sum** adds the three terms to give τ."
- "We use the measured speed θ1' directly, so no derivative block (and no noise filter) is needed."
- "The reference is θ1 = 0, so the error is just θ1. There is no subtraction block."

---

# Part 6 — Milestone 2, run live

## 6.1 The Milestone 2 script

**Open:** `M2_control.m`

The section titles of `M2_control.m`:

```matlab
%% 1) Equilibrium points and open-loop stability
%% 2) Controllability and observability (upright)
%% 3) Requirements, controller design and closed-loop poles (see controllers.m)
%% 4) Gain and phase margins (loop broken at the motor input)
%% 5) Simulate the three controllers on the Simscape model (two tests)
%% 6) Plots
%% 7) Performance tables (Section 4.7 metrics)
%% 8) Requirements check (Test A + margins + poles)
%% 9) Robustness: model errors (gains designed on the nominal model)
```

**Say:** "The plant in this script is the **motor + pendulum** (`linear_model(p, 'up', true)`). The script has 9 sections:
1. eigenvalues of **both equilibria**;
2. controllability and observability;
3. requirements, the three designs and their closed-loop poles;
4. **gain and phase margins**;
5. two tests on Simscape: a **10° release** and a **tap** on the pendulum;
6. the plots;
7. the project's **performance metrics**;
8. the **requirements check**;
9. **robustness** to model errors."

## 6.2 Sections 1–2 — stability, controllability, observability

**Do:** run the first section, then **section 1**, then **section 2**, each with Ctrl+Enter.

The Command Window shows:

```text
poles_upright =

         0
  -73.5321
  -10.6930
   10.9378

poles_hanging =

   0.0000 + 0.0000i
 -73.0515 + 0.0000i
  -0.1179 +10.8496i
  -0.1179 -10.8496i

rank_controllability =

     4

rank_observability =

     4
```

**Say:**
- "**Upright:** poles 0, −73.5, −10.7 and **+10.9**. The pole at +10.9 is in the right half plane, so upright is **unstable** and must be controlled."
- "**Hanging:** poles 0, −73.1 and **−0.12 ± 10.85j**. All in the left half plane, so hanging is **stable**: the swing slowly dies out, because the motor brakes the arm."
- "The pole at 0 is the arm angle: nothing holds the arm at a particular angle. The pole near −73 is the arm speed, braked by the motor's back-EMF."
- "Without the motor (Milestone 1) these were 0, 0, ±11.6 and 0, 0, ±11.6j."
- "**rank(ctrb(A,B)) = 4** (full): the single motor torque can reach every state, so we can place all 4 poles where we want."
- "**rank(obsv(A,C)) = 4** (full): measuring θ0 and θ1 is enough to know the whole state."

## 6.3 Section 3 — requirements, gains and closed-loop poles

**Do:** run **section 3**.

The Command Window shows:

```text
Motor: b_m = Kt*Ke/R = 0.0309 N.m.s/rad,  driver gives 14.8 V per N.m
Requirements: Ts < 1.0 s, zeta >= 0.7, PM >= 45 deg, |tau| <= 0.2 N.m, arm within 30 deg

PID on theta1:   Kp = 0.6757   Ki = 8.7225   Kd = 0.0076
Pole placement:  K = [-0.1984  -0.0865  -0.9892  -0.0862]
LQR:             K = [-0.7639  -0.2419  -3.0145  -0.2630]

Closed-loop poles:
PID (pendulum loop):

         Pole              Damping       Frequency       Time Constant
                                       (rad/TimeUnit)     (TimeUnit)

 -1.00e+01 + 1.00e+01i     7.07e-01       1.41e+01          1.00e-01
 -1.00e+01 - 1.00e+01i     7.07e-01       1.41e+01          1.00e-01
 -7.35e+01                 1.00e+00       7.35e+01          1.36e-02
Pole placement:

         Pole              Damping       Frequency       Time Constant
                                       (rad/TimeUnit)     (TimeUnit)

 -7.35e+01                 1.00e+00       7.35e+01          1.36e-02
 -1.50e+01                 1.00e+00       1.50e+01          6.67e-02
 -5.00e+00 + 5.00e+00i     7.07e-01       7.07e+00          2.00e-01
 -5.00e+00 - 5.00e+00i     7.07e-01       7.07e+00          2.00e-01
LQR:

         Pole              Damping       Frequency       Time Constant
                                       (rad/TimeUnit)     (TimeUnit)

 -1.69e+02                 1.00e+00       1.69e+02          5.91e-03
 -2.06e+01                 1.00e+00       2.06e+01          4.85e-02
 -6.75e+00 + 3.92e+00i     8.65e-01       7.80e+00          1.48e-01
 -6.75e+00 - 3.92e+00i     8.65e-01       7.80e+00          1.48e-01
```

**Say:**
- **Gains:**
  - Motor: b_m = 0.031 N·m·s/rad; the driver gives 14.8 V per N·m.
  - PID: Kp = 0.676, Ki = 8.72, Kd = 0.0076.
  - Pole placement: K = [−0.198 −0.087 −0.989 −0.086].
  - LQR: K = [−0.764 −0.242 −3.015 −0.263].
- **Closed-loop poles** (`damp` lists damping, frequency and time constant):
  - PID: −10 ± 10j (ζ = 0.707) and −73.5, exactly as designed (plus the arm's pole at 0, which the PID cannot move).
  - Pole placement: −5 ± 5j (ζ = 0.707), −15 and −73.5, exactly as designed.
  - LQR: −169, −20.6 and **−6.75 ± 3.92j (ζ = 0.86)**. LQR picked these from Bryson's weights; they are well damped.
- "**All poles are in the left half plane, so all three closed loops are stable.**"

## 6.4 Section 4 — gain and phase margins

**Do:** run **section 4**.

The Command Window shows:

```text
margins =

  3×4 table

                      GainReduction_dB    PhaseMargin_deg    DelayMargin_ms    ClosedLoopStable
                      ________________    _______________    ______________    ________________

    PID                   -8.6595             51.239             44.976             true
    Pole placement         -6.656             58.737             45.717             true
    LQR                   -14.612             99.072             15.267             true
```

![Bode plots with margins](figures/M2_margins.png)

**Say:**
- "The loop is broken at the motor input. The phase margins are **51°** (PID), **59°** (pole placement) and **99°** (LQR), all above our 45° requirement."
- "The open loop is **unstable**, so the gain margin is negative in dB: it tells how much the gain can be **reduced** (8.7, 6.7 and 14.6 dB) before the loop goes unstable. Raising the gain is always fine."
- "The delay margins are 45, 46 and 15 ms: even the smallest is 15 times our 1 ms sample time."
- "The Nyquist test (`ClosedLoopStable`) confirms that all three closed loops are stable."

## 6.5 Sections 5–7 — two tests on Simscape and the metrics

**Do:** run **section 5** (about 1 minute, six Simscape runs), then **section 6** and **section 7**.

![Test A – 10° release](figures/M2_controller_comparison.png)

![Test B – tap on the pendulum](figures/M2_disturbance.png)

MATLAB prints `resultsA` and `resultsB`, 15 columns each (all of them are in `EXPLANATION` section 12 and in `figures/M2_results*.csv`). The main numbers:

**Say:**
- "Both tests run on the **nonlinear Simscape CAD plant with the motor model**, with the torque command limited to ±0.2 N·m."
- "**Test A:** the pendulum is released **10° from upright**."
- "**Test B:** a **tap** on the upright pendulum, an impulse of 1e-4 N·m·s. An impulse changes the speeds instantly, so the test starts with the speeds the tap gives (M·Δq' = [0; J])."
- "The tables have every metric the project asks for: rise time, peak time, overshoot, settling time, steady-state errors, IAE/ISE/ITAE, peak and RMS torque, saturation, and the peak motor voltage."

Test A (10° release):

| | Settling (s) | Overshoot | Max arm (°) | Final arm (°) | IAE | Peak / RMS τ (N·m) | Sat | Peak V |
|---|---|---|---|---|---|---|---|---|
| PID | 0.35 | 25 % | 66.5 | 66.5 (turning) | 0.016 | 0.118 / 0.006 | 0 % | 1.7 |
| Pole placement | 0.82 | 45 % | 16.5 | 0.2 | 0.026 | 0.173 / 0.008 | 0 % | 2.6 |
| LQR | 0.72 | 49 % | 15.5 | 0.2 | 0.022 | 0.200 / 0.011 | 0.8 % | 3.0 |

Test B (tap):

| | Max θ1 (°) | Recovery (s) | Max arm (°) | Final arm (°) | Peak τ (N·m) |
|---|---|---|---|---|---|
| PID | 3.7 | 0.30 | 528 | 528 (spinning) | 0.026 |
| Pole placement | 6.9 | 0.83 | 16.6 | 0.2 | 0.184 |
| LQR | 8.2 | 0.73 | 15.1 | 0.2 | 0.208 |

- **PID:**
  - Balances the pendulum fastest.
  - **It never measures θ0**, so the arm **keeps turning** at a constant speed: 28°/s after the release and 190°/s after the tap. The integral term holds the torque that the motor's braking needs to keep it turning.
- **Pole placement:**
  - Brings both angles back.
  - Settles in 0.82 s, close to the 0.8 s design.
- **LQR:**
  - Brings both back with the smallest arm motion.
  - Its command reaches the 0.2 N·m limit for a moment (under 1 % of the time), because Bryson's rule allowed it. The shaft torque can be slightly higher (0.208) when the arm moves against the command, because the back-EMF then adds to it.
- "The motor is far from its limits: at most 3 V of the 12 V supply, and at most 51 rpm of its 250 rpm."
- "The **overshoot** looks large because, to bring the arm back, the controller first leans the pendulum the other way. That is normal for under-actuated balancing; the poles still have ζ ≥ 0.7."
- "The final arm and pendulum angles are not exactly 0 (θ1 = −0.045°). That is the CAD centre-of-mass offset: the real balance point is 0.045° from the geometric vertical."

## 6.6 Sections 8–9 — requirements check and robustness

**Do:** run **section 8**, then **section 9**.

The Command Window shows:

```text
requirements =

  3×5 table

                      R1_settling    R2_damping    R3_phase    R4_torque    R5_arm
                      ___________    __________    ________    _________    ______

    PID                  true          true         true         true       false
    Pole placement       true          true         true         true       true
    LQR                  true          true         true         true       true

robustness =

  3×2 table

                      Worst_pole_real_part    Stable_plants_of_36
                      ____________________    ___________________

    PID                     -5.2985                   36
    Pole placement           -4.307                   36
    LQR                     -5.8466                   36
```

**Say:**
- "**Pole placement and LQR meet all five requirements.** The PID meets R1–R4 but **fails R5**, because it cannot see the arm. That is why the project asks for state feedback."
- "**Robustness:** we keep the gains and change the plant: m1 and l1 by ±20 %, and J0 from 0.8× to 3× (the encoder and gearbox are not in the CAD). That is 36 plants."
  - "All three are stable for **all 36**. The motor's braking helps: a heavier arm is no longer a problem."
  - "LQR keeps the largest distance from instability (−5.85)."
- "LQR has the best margins and robustness and meets every requirement, so we will use **LQR** on the hardware."
- "A simulation gives the same numbers every time, so repeating each test twice is done on the hardware in Phase 3."

---

# Part 7 — The 3D demo: each controller balancing

## 7.1 The demo script

**Open:** `demo_balance.m`

```matlab
%% 0) Open the closed-loop model (this also loads p, c, x0, ctrl)
open_system('Furuta_ClosedLoop');
set_param('Furuta_ClosedLoop', 'EnablePacing', 'on', 'PacingRate', 1);  % real time (0.5 = slow motion)
start_deg = 20;                          % pendulum released this far from upright [deg]
                                         % (all three catch it up to 25 deg; at 26 the 0.2 N.m limit is too small)
sim_time  = 10;                          % length of each run [s]
x0 = [0; 0; deg2rad(start_deg); 0];
set_param('Furuta_ClosedLoop', 'StopTime', num2str(sim_time));

%% 1) PID on theta1: balances the pendulum, but the arm drifts away
ctrl = 1;
out  = run_model('Furuta_ClosedLoop');   % = pressing Run in the model
show_run(out, 'PID on \theta_1');

%% 2) Pole placement: balances AND brings the arm back to 0
ctrl = 2;
...
%% 3) LQR: balances AND brings the arm back, with the best margins
ctrl = 3;
...
%% 4) (optional) Tap the balanced pendulum instead of a release
```

**Say:** "Same model, same motor, same start for all three: the rod is released **20° from upright** and we watch for **10 s**. Only `ctrl` changes."

`run_model` (at the bottom of the file) does exactly what the **Run** button does: it starts the model, waits until it stops, and returns `out`. All three controllers catch the rod from any start up to **25°** from upright (`start_deg`); at 26° pole placement and LQR lose it, because the 0.2 N·m torque limit is too small. 20° leaves a safe margin. `sim_time` sets the run length; `M2_control.m` always uses 3 s for its tables.

**Do:**
1. Click in **section 0** and press **Ctrl+Enter**. The block diagram opens.
2. Click in **section 1** and press **Ctrl+Enter**. The **Multibody Explorer** opens and plays the run in real time (10 s). Press **Iso**, then **Fit**, if the view is too small. A plot of the run appears afterwards.
3. Do the same for **section 2** and **section 3**.
4. To replay a run slowly: the ⏮ and ▶ buttons at the bottom of the Multibody Explorer replay the last run; the speed box sets the playback speed (try 0.25×).

![Multibody Explorer at t = 0 (pendulum 10° from upright)](guide/B09_explorer.png)

**Say** (at the start of any run): "This is our CAD: grey base and motor, blue PLA arm with the encoder, red aluminium rod. At t = 0 the pendulum leans 20°." (The picture shows the older 10° start.)

## 7.2 PID (`ctrl = 1`)

![PID run](guide/F01_demo_ctrl1.png)

**Say:** "The arm swings under the pendulum and catches it in 0.5 s, the fastest of the three. But **look at the arm: it never stops**. It is at 84° after 1 s, 377° after 5 s, and 911° (two and a half turns) after 10 s. The PID only measures θ1, so nothing brings the arm back."

## 7.3 Pole placement (`ctrl = 2`)

![Pole placement run](guide/F02_demo_ctrl2.png)

**Say:** "Now the controller uses all four states. The pendulum is caught, then it leans the other way (−13°) for a moment: that is how the controller brings the **arm back to 0**. The arm swings out at most 44°, and everything settles in about 0.9 s. For the remaining 9 s it just stays balanced."

## 7.4 LQR (`ctrl = 3`)

![LQR run](guide/F03_demo_ctrl3.png)

**Say:** "The same: settled in about 0.9 s, the arm swings out 45° and comes back to 0. The torque starts at the 0.2 N·m limit, reverses briefly, then goes to almost zero: once balanced, holding it costs almost no torque."

## 7.5 Optional: a tap

**Do:** run **section 4**. It starts upright, with the speeds a tap of 1e-4 N·m·s gives. Change `ctrl` in that section to 1 or 2 to compare.

**Say:** "A disturbance: LQR and pole placement reject it and bring the arm back. The PID keeps the pendulum up, but the arm ends up spinning."

**Without the script:** open `Furuta_ClosedLoop.slx`, type `ctrl = 1` (or 2, 3) in the Command Window, and press **Run**. The Multibody Explorer opens in the same way.

---

# Part 8 — Swing-up from the bottom (bonus)

## 8.1 The swing-up model

**Open:** `Furuta_SwingUp.slx`

![Furuta_SwingUp.slx](figures/model_swingup.png)

**Say:**
- "The loop is the same as before, but the controller is a **MATLAB Function block**, *Swing-up + LQR*, running every 1 ms. Its code is `swingup_controller.m`."
- "After it come the same **Torque limit** and **DC motor GA25-370** blocks as in the closed-loop model."
- "The plant is the same CAD Simscape plant, but it starts **hanging** (`x0_swing`, θ1 = 179°)."

## 8.2 Run it and watch

**Do:** press **Run**. In the Multibody Explorer, press **Iso**, **Fit**, ⏮, then ▶.

![Swing-up in the Multibody Explorer](guide/E01_swingup_explorer.png)

![Swing-up result](figures/swingup.png)

**Say:**

The test starts with the pendulum **hanging** at 179°. It is 1° off the bottom, because at exactly 180° with no speed there is no swing to pump.

**Swing-up (energy pumping)**
- The pendulum energy is E = ½·Jp·θ1'² + m1·g·l1·(cos θ1 − 1). It is 0 at rest upright, and −2·m1·g·l1 at rest hanging.
- The equations of motion give dE/dt ≈ −h·cos θ1·θ1'·θ0''.
- So the controller pushes the arm with **τ = kE·E·θ1'·cos θ1**. Then dE/dt ≈ −kE·E·(…)², which is positive while E < 0.
- Every swing therefore adds energy, until E = 0: the pendulum just reaches the top.
- A small arm-damping term −kd·θ0' stops the arm from spinning up.
- The torque is limited to 0.015 N·m, so the pumping is gentle and visible.
- **Motor:** the back-EMF brakes the arm, and with it the pendulum never gets above 26° from the bottom. So while swinging, the controller adds **+b_m·θ0'** to its command, which cancels the braking (back-EMF compensation, as a motor driver does).

**Catch (LQR)**
- Within 20° of upright, the controller switches to the **Milestone 2 LQR**.
- It holds the arm at the angle where it caught the pendulum.
- If the pendulum ever falls past 45°, it goes back to swinging.

**The controller block**
- It is a **MATLAB Function block** that runs every **1 ms (1 kHz)**, like a microcontroller.
- Its code is `swingup_controller.m`, and its gains are `c.swing` in `controllers.m`, section 4.

**Result on the motor + CAD Simscape plant**
- **Three swings, upright for good after 1.8 s.** It just misses the top on the second swing, then catches it on the far side, at 360° (also upright).
- The arm swings within a range of 143°. The motor needs at most 3 V.
- The final angle is −0.045°, the same CAD balance point as before.

---

# Quick answers if the TA asks

| Question | Answer |
|---|---|
| Why is upright unstable? | a43 > 0 gives a pole at +√a43 = +11.6 rad/s (+10.9 with the motor). Gravity pulls the pendulum further away once it leans. |
| Why two poles at 0? | Nothing pulls the arm to a particular angle, so θ0 does not appear in the equations: a double integrator. With the motor, the back-EMF brakes the arm speed, so one of them moves to −73.5. |
| Why are your a23/a43 different from the slide? | Invert [I0 h; h Jp]. The slide's b2/b4 agree with ours; its a23/a43 don't follow from its own equations. |
| How do you know the equations are right? | Simscape builds its own equations from the CAD bodies and joints. Ours match it to 8e-6 rad with an ideal rod, and 0.14° with the real CAD shape. |
| Why does the PID let the arm turn? | It only feeds back θ1. The arm's pole at 0 stays uncontrolled, and the integral term keeps the arm turning against the motor's braking. |
| What did the materials change? | Mass and inertia scale with density. PLA arm ×1.24, aluminium rod ×2.70. Because the two parts scale differently, the pole moved from 11.2 to 11.6 rad/s. |
| What is Bryson's rule? | Weight = 1/(largest acceptable value)², so each variable is judged against its own physical limit. |
| Is the hanging position stable? | Yes. Without the motor its poles are ±11.6j (it swings forever without friction). With the motor they are −0.12 ± 10.85j: the swing dies out. Upright is unstable either way. |
| Gain and phase margins? | PM = 51° / 59° / 99° (PID / PP / LQR). The open loop is unstable, so the gain may only be reduced, by 8.7 / 6.7 / 14.6 dB. |
| Why the pendulum-speed weight in the LQR? | Without it the LQR went unstable with l1 20 % longer than the CAD. With it, it is stable for all 36 perturbed plants. |
| Motor constants? | GA25-370 datasheet: gear 34 (printed); R ≈ 8 Ω, Kt ≈ 0.54 N·m/A, Ke ≈ 0.46 V·s/rad at the output shaft, calculated from the stall current, stall torque and no-load speed. Used in Milestone 2: V = (R/Kt)·τ_cmd, and τ = τ_cmd − b_m·θ0' with b_m = 0.031. |
| Does the motor change the design? | Yes. Its back-EMF moves an arm pole to −73.5. A pole-placement gain designed without the motor is unstable with it, so all three are designed on the model with the motor, keeping the −73.5 pole. |
| How do you show each controller? | `demo_balance.m`: one section per controller, 3D view in real time, then a plot. |
| Friction? | Assumed 0 (ball bearings). Measured on the prototype from free-swing decay (b1) and arm coast-down (b0). |
| What would change on real hardware? | Weigh the parts. Measure the motor's R and Ke, and the friction. Filter or estimate the speeds. Run the controller at a fixed sample time. Add swing-up (Milestone 3). |

---

# Appendix — What every variable in the Workspace means

These are the names you will see in the **Workspace** panel during the demo. `EXPLANATION` section 15 lists every variable, including those inside the functions.

| Variable | Meaning |
|---|---|
| `p` | all physical parameters (`params.m`). Double-click it to see the fields: `m1`, `l1`, `J1`, `L0`, `J0`, `I0`, `Jp`, `h`, `g`, `tau_max`, the motor `motor` (N, V, R, Kt, Ke, b), and the raw CAD data `arm`, `pend`, `pivot`. |
| `c` | all controller designs (`controllers.m`): `c.pid` (Kp, Ki, Kd), `c.pp.K`, `c.lqr.K` (+ Q, R, poles), `c.swing` (swing-up settings) |
| `x0` | initial state [θ0; θ0'; θ1; θ1'] in rad and rad/s (θ1 = 0 upright, π hanging) |
| `x0_swing` | initial state of the swing-up model: hanging at 179° |
| `tau_in` | constant torque of the open-loop model (0) |
| `ctrl` | controller of `Furuta_ClosedLoop`: 1 = PID, 2 = pole placement, 3 = LQR |
| `sw` | swing-up settings used by `Furuta_SwingUp` (= `c.swing`) |
| `A`, `B`, `C`, `D` | the TA linear model x' = A·x + B·τ, y = C·x (in M2: with the motor) |
| `open_loop_poles` | M1: eig(A) = 0, 0, ±11.62 rad/s |
| `Ad`, `Bd`, `poles_upright`, `poles_hanging` | M2: hanging model, and the eigenvalues of both equilibria |
| `t`, `x_sim`, `x_eom`, `x_lin` | M1 test results: time, Simscape, nonlinear equations, linear model (each row = [θ0 θ0' θ1 θ1']) |
| `rank_controllability`, `rank_observability` | both 4 (full rank) |
| `res` | M2 results: `res(i,k).t`, `.x`, `.u`, `.V` for test i (1 = release, 2 = tap) and k = 1 PID, 2 pole placement, 3 LQR |
| `margins` | gain, phase and delay margins of the three loops |
| `resultsA`, `resultsB` | the metric tables of the two tests |
| `requirements`, `robustness` | pass/fail of R1–R5, and the 36-plant robustness check |
| `J_tap`, `dq` | the tap impulse and the speeds it gives |
| `names`, `col`, `in`, `out`, `f`, `k`, `i_out`, `th1` | helper variables of the scripts: names, plot colours, simulation input and output, figure, loop counter |

