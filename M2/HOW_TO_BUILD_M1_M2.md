# How to Build Milestones 1 & 2 from Scratch – Furuta Pendulum in MATLAB

This guide shows how to build the whole project **yourself, step by step**, starting from an empty folder. It assumes **you have never used MATLAB**. Every step says:
- **what** to click or type;
- **why** we do it that way;
- **what you should see**, with a screenshot from this project in MATLAB R2025b.

**What you will have at the end:**

| Milestone | What is required | What we build |
|---|---|---|
| **M1** | A MATLAB model of the pendulum (Simscape preferred) + open-loop validation | The equations of motion, the TA linear model, a Simscape model built from our CAD, and tests showing they agree |
| **M2** | Stability analysis + PID, pole placement and LQR controllers, with simulations and justified closed-loop poles | Eigenvalues, controllability/observability, three controllers, a closed-loop Simulink model, and a comparison table |

![The finished CAD model](figures/cad_assembly_upright.png)

> **Short version:** all the finished files are in the `V2` folder. You can open them and run them. This guide explains how each one was made, so that you could make them again and explain every part.

---

# Part A — MATLAB basics (read this first)

## A.1 What you need installed

MATLAB comes in "toolboxes", which are add-on packages. This project needs:

| Toolbox | Why we need it |
|---|---|
| **MATLAB** | the language, the editor and the Command Window |
| **Simulink** | block diagrams that simulate systems over time |
| **Simscape** + **Simscape Multibody** | build a mechanical model from bodies and joints. Simscape Multibody writes the equations itself, which is how we check our own equations. |
| **Control System Toolbox** | `ss`, `eig`, `ctrb`, `obsv`, `place`, `lqr`, `damp`, `initial` |
| Robotics System Toolbox (optional) | only to check the URDF with `importrobot` |

**How to check:** type `ver` in the Command Window and press Enter. Every installed toolbox is listed.

## A.2 The MATLAB window

When MATLAB opens you see this:

![The MATLAB desktop, HOME tab](guide/N01_home_tab.png)

| Area | What it is | Why it matters |
|---|---|---|
| **Toolstrip** (top: HOME, PLOTS, APPS, EDITOR…) | buttons, grouped in tabs | **HOME → New Script**, **Open**, **Simulink** |
| **Address bar** (`D: > ASU > … > V2`) | the **Current Folder** | MATLAB only finds your files if they are in the current folder (or on the path) |
| **Files** (left, bottom) | the files in the current folder | double-click a file to open it |
| **Workspace** (left, top) | every variable that exists right now | double-click one to look inside it |
| **Editor** (middle) | where you write `.m` files | one tab per file |
| **Command Window** (bottom) | type a command, press Enter, see the answer | quick tests and results |

> **Layout tip:** drag the line between the Editor and the Command Window to make either one taller.

## A.3 Make the project folder and set it as the Current Folder

1. In Windows, create a folder, for example `D:\...\Project\V2`.
2. In MATLAB, click the folder icon left of the address bar, or click the address bar itself, and choose that folder.
3. Inside it, create two subfolders: `cad` and `figures`. On the HOME tab, use **New → Folder**, or right-click in the Files panel and choose **New → Folder**.

**Why:**
- When you type a name such as `params`, MATLAB looks for `params.m` **in the current folder first**. If you are in the wrong folder you get *"Unrecognized function or variable"*.
- The Simulink model loads the CAD meshes with relative paths such as `cad/meshes/L1.STL`. Those paths only work when the current folder is `V2`.

## A.4 Scripts, functions, sections, and how to run code

There are two kinds of `.m` file:

- **Script:** a list of commands, run from top to bottom. Its variables stay in the Workspace afterwards. To create one: **HOME → New Script**.
- **Function:** starts with `function out = name(in)`. It takes inputs and returns outputs, and its internal variables are deleted when it finishes. To create one: **HOME → New ▾ → Function**.
  - **The file name must equal the function name.** `function p = params()` must be saved as `params.m`.

Ways to run code:

| How | What it runs | When to use |
|---|---|---|
| Type in the Command Window + **Enter** | one line | quick tests: `p = params()` |
| **F5** or the **Run** button | the whole script | run everything |
| **Ctrl+Enter** or **Run Section** | only the current **section** | step by step, while presenting |

A **section** starts with a line that begins with `%%`. The editor draws a line above it, and the section under the cursor is highlighted.

Small rules you will meet everywhere:

| Write | Meaning |
|---|---|
| `% text` | a comment; MATLAB ignores it |
| `a = 5;` | the `;` hides the output. Without it, MATLAB prints the result. |
| `[1; 2; 3]` | a **column** vector (`;` means new row) |
| `[1 2 3]` | a **row** vector |
| `x(3)` | the 3rd element of `x`. MATLAB counts from **1**, not 0. |
| `A(4,3)` | the element in row 4, column 3 of matrix `A` |
| `p.m1` | the field `m1` inside the **structure** `p`, which is a container of named values |
| `x.'` or `x'` | transpose |
| `deg2rad(10)` | converts 10 degrees to radians. MATLAB always works in **radians**. |

---

# Part B — The CAD model (URDF)

The CAD model gives us the masses, centres of mass, inertias and the 3D shapes.

1. In SolidWorks, the URDF exporter saves `body.urdf` plus STL meshes.
2. That export was **broken**:
   - both joints were `fixed` with axis `0 0 0`;
   - the pendulum was attached to the base;
   - no material was set.
3. We corrected it into `cad/furuta.urdf` and copied the meshes into `cad/meshes/`.
   - Everything is explained in `EXPLANATION`, section 3.
   - The corrected file is also in `furuta_urdf.zip`.

![The corrected URDF: the two joints](guide/A03_urdf.png)

**Why we don't just "import" the URDF:** `smimport('furuta.urdf')` does build a Simscape model. But that model has no torque input, no sensors and no link to our parameter file. We build the plant ourselves, block by block, using the **same numbers** as the URDF, so that:
- every number comes from one file, `params.m`;
- the motor torque can go in, and the angles can come out to the controller;
- you can explain every block.

---

# Part C — Write the model files

## C.1 `params.m` – every physical number in one place

**Create:** HOME → New ▾ → **Function**. Replace the template with the code below, then **Save as `params.m`** in `V2`.

```matlab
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

% short names used in the TA model
p.I0 = p.J0 + p.m1*p.L0^2;   % total inertia about the motor axis
p.Jp = p.J1 + p.m1*p.l1^2;   % pendulum inertia about its pivot
p.h  = p.m1*p.L0*p.l1;       % coupling term m1*L0*l1
end
```

![params.m in the editor (older τmax comment; the code above is current)](guide/A02_params_values.png)

**Why it is written this way:**
- **One source of truth.** Every other file and block reads `p.something`. If you weigh the real parts, you change one line here and everything updates.
- **Raw CAD numbers first, TA parameters second.** The TA can check each TA symbol against its CAD origin.
- **Materials as density factors.** The CAD export assumed 1000 kg/m³. Mass and inertia are proportional to density, so we multiply by `rho/1000`: PLA arm × 1.24, aluminium rod × 2.70.
- **Parallel axis theorem for J0.** The CAD gives the arm's inertia about its own centre of mass. The motor turns it about the motor axis, so J0 = Iyy + m·d².
- **Motor constants and friction.** The project asks for them. The motor constants come from the GA25-370 datasheet: N = 34 is printed, and R = V/stall current, Kt = stall torque/stall current, Ke = V/no-load speed are calculated from it. Milestone 2 uses them in a DC-motor model: the back-EMF brakes the arm with b_m = Kt·Ke/R. Friction is assumed 0 until the prototype exists.

**Test it:**
1. Type `p = params()` in the Command Window and press Enter.
2. Double-click `p` in the Workspace. You should see this:

![Looking inside p (Variables editor)](guide/N02_variable_p.png)

## C.2 `furuta_eom.m` – the nonlinear equations of motion

These come from Lagrange's method (full derivation: `EXPLANATION`, section 5). Create a new **Function**, paste the code, and save it as `furuta_eom.m`:

```matlab
function dx = furuta_eom(x, tau, p)
%FURUTA_EOM  Full nonlinear equations of motion (Lagrange), no friction.
%
%   x = [theta0; theta0_dot; theta1; theta1_dot],  theta1 = 0 upright
%
%   [I0 + Jp*sin^2(th1)   h*cos(th1)] [th0'']   [tau + h*sin(th1)*th1'^2 - 2*Jp*sin*cos*th0'*th1']
%   [h*cos(th1)           Jp        ] [th1''] = [Jp*sin*cos*th0'^2 + m1*g*l1*sin(th1)          ]
%
%   For small th1 (sin = th1, cos = 1, squared speeds = 0) this becomes the TA model.

th0d = x(2);  th1 = x(3);  th1d = x(4);
s = sin(th1);  c = cos(th1);

M   = [p.I0 + p.Jp*s^2,  p.h*c;
       p.h*c,            p.Jp ];
rhs = [tau + p.h*s*th1d^2 - 2*p.Jp*s*c*th0d*th1d;
       p.Jp*s*c*th0d^2 + p.m1*p.g*p.l1*s];

acc = M \ rhs;                       % [theta0''; theta1'']
dx  = [th0d; acc(1); th1d; acc(2)];
end
```

**Why:**
- `ode45` needs a function of the form `dx = f(t, x)`. This file gives the state derivative for any state and torque.
- `M \ rhs` solves the 2×2 system. It is faster and more accurate than `inv(M)*rhs`.

**Test it:** `furuta_eom([0;0;0.1;0], 0, p)`. The pendulum is 0.1 rad from upright with no torque, so the 4th number (θ1'') comes out **positive**: it starts to fall.

## C.3 `linear_model.m` – the TA state-space model

```matlab
function [A, B, C, D] = linear_model(p, eq, motor)
%LINEAR_MODEL  TA state-space model of the Furuta pendulum.
%
%   [A,B,C,D] = linear_model(p)          about the UPRIGHT equilibrium (theta1 = 0)
%   [A,B,C,D] = linear_model(p, 'down')  about the HANGING equilibrium (theta1 = pi)
%   [A,B,C,D] = linear_model(p, eq, true) with the GA25-370 motor in front (Milestone 2)
%
%   x = [theta0; theta0_dot; theta1; theta1_dot],  u = tau,  y = [theta0; theta1]
%   (with the motor, u = tau_cmd: the torque the controller asks the driver for)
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
%
%   Motor: the shaft torque is  tau = tau_cmd - b_m*theta0'  (back-EMF, params.m section 3),
%   so A gets the extra term  -B*b_m  in the theta0' column. B stays the same.

if nargin < 2, eq = 'up'; end
if nargin < 3, motor = false; end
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
if motor
    A(:, 2) = A(:, 2) - B*p.motor.b;     % back-EMF: tau = tau_cmd - b_m*theta0'
end
C = [1 0 0 0;
     0 0 1 0];
D = [0; 0];
end
```

**Why:**
- Controllers such as `place` and `lqr` need a **linear** model x' = A·x + B·τ. This is the TA's model from Sheet 2, Q4, linearised about upright.
- We get a23, a43, b2 and b4 by inverting the 2×2 matrix [I0 h; h Jp]. The slide's b2 and b4 agree with ours; its a23 and a43 do not follow from its own equations.

- The optional second input `'down'` gives the model about the **hanging** position: h and the gravity term change sign, so a43 and b4 flip sign.

**Test it:** `[A,B] = linear_model(p); eig(A)` gives **0, 0, +11.62, −11.62**: the positive pole means upright is unstable. `[Ad,Bd] = linear_model(p,'down'); eig(Ad)` gives **0, 0, ±11.62j**: hanging is stable. With the motor, `eig(linear_model(p,'up',true))` gives **0, −73.5, −10.7, +10.9**: the back-EMF brakes the arm speed (−73.5), and upright is still unstable.

---

# Part D — Build the Simscape model in Simulink (Milestone 1)

> **Shortcut:** `tools/make_models.m` builds all the models from code in a few seconds: run `run tools/make_models.m`. Building one model by hand, as below, is how you learn what every block does. Do it at least once.

## D.1 Start Simulink and create a blank model

1. Click **HOME → Simulink** (or type `simulink`). The **Start Page** opens.

![Simulink Start Page](guide/N03_simulink_start.png)

2. Click **Blank Model**. An empty canvas opens.

![A blank model](guide/N04_blank_model.png)

3. **Save it now**: press Ctrl+S and save it as `Furuta_OpenLoop.slx` in `V2`.

**Why save first:** the model name is fixed at the first save, and later steps (callbacks, scripts) refer to it by name.

## D.2 Solver settings

Go to **MODELING → Model Settings** (or press Ctrl+E) and select **Solver**:

![Configuration Parameters → Solver](guide/N08_solver_settings.png)

| Setting | Value | Why |
|---|---|---|
| Stop time | 4 | the open-loop tests last up to 4 s |
| Type / Solver | Variable-step / **ode45** | accurate. It is also the solver we use for our own equations, so the comparison is fair. |
| Max step size | 1e-3 | at least 1000 points per second, so the plots are smooth |
| Relative / Absolute tolerance | **1e-8 / 1e-10** | very tight, so any difference between Simscape and our equations is physics, not numerical error |

## D.3 Make the model load its variables automatically (PreLoadFcn)

Every block will contain names such as `p.arm.m` or `x0(1)`. Those variables must exist in the Workspace **before** the model runs.

1. Create a **script** called `setup_workspace.m` with this code:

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

2. Hook it into the model: **MODELING → Model Settings ▾ → Model Properties → Callbacks → PreLoadFcn**, and type `setup_workspace`:

![Model Properties → Callbacks → PreLoadFcn](guide/N09_model_properties.png)

**Why:** now, whenever anyone opens the model, `setup_workspace` runs first. It creates `p`, `c`, `x0` and the rest. Without it you would get *"Unrecognized variable p"* every time MATLAB restarts.

> `setup_workspace` calls `controllers.m`, which you write in Part F. Until then, either write `controllers.m` first or comment out that line.

## D.4 How to add a block

There are two ways:

**1. Library Browser** (SIMULATION tab → **Library Browser**). Navigate the tree, then drag a block onto the canvas.

![Library Browser](guide/N05_library_browser.png)

**2. Quick Insert (faster).** Double-click on an empty part of the canvas, type part of the block name, and press Enter.

![Quick Insert: typing "Revolute"](guide/N07_quick_insert.png)

The library path is shown under each result. That is how you know you picked the right block: here, *Simscape/Multibody/Joints*.

**Other basic moves:**
- **Connect two blocks:** drag from an output port (the arrow on the right) to an input port.
- **Branch a line:** start dragging from an existing line, or Ctrl+drag.
- **Rename a block:** double-click its name.
- **Open its settings:** double-click the block.

## D.5 The Simscape plant (inside a subsystem)

We put the whole mechanism inside one **Subsystem** block, so the top level looks simple: torque in, state out.

1. Add a **Subsystem** (Simulink › Ports & Subsystems). Rename it `Furuta pendulum (Simscape)`. Double-click it to go inside.
2. Inside there is a default In1 → Out1 line. Delete the line. Rename **In1** to `tau` and **Out1** to `x`.
3. Add these blocks:

| Block (rename to) | Library | Settings | Why |
|---|---|---|---|
| **World Frame** (`World`) | Simscape › Multibody › Frames and Transforms | none | the fixed ground; z points up |
| **Mechanism Configuration** | Simscape › Multibody › Utilities | Gravity `[0 0 -p.g]` | gravity points down along z |
| **Solver Configuration** | Simscape › Utilities | default | every Simscape network needs exactly one |
| **File Solid** (`Base (CAD)`) | Simscape › Multibody › Body Elements | File `cad/meshes/base_link.STL`, Unit Type **Custom**, Unit **m**, Inertia **Point Mass** 0.3 | only for the picture: it is fixed to the world |
| **Revolute Joint** (`Arm joint (theta0)`) | Simscape › Multibody › Joints | see the dialog below | the **motor** axis |
| **Rigid Transform** (`URDF arm origin`) | Simscape › Multibody › Frames and Transforms | Rotation: Rotation Sequence, Base Axes, X-Y-Z, `[1.5708 0 0.83085]` rad. Translation: Cartesian `[0 0 0.141]` m | the arm's frame exactly as in the URDF |
| **File Solid** (`Arm L1 (CAD)`) | Body Elements | File `cad/meshes/L1.STL`, units m, Inertia **Custom**: `p.arm.m`, `p.arm.com`, `p.arm.I`, `p.arm.P` | arm shape + our PLA mass properties |
| **Rigid Transform** (`To pendulum pivot`) | Frames and Transforms | Translation: Cartesian `p.pivot` | moves to the pivot hole |
| **Revolute Joint** (`Pendulum joint (theta1)`) | Joints | like the arm joint, but **Torque: None**, and `x0(3)`, `x0(4)` | the free pendulum pivot |
| **File Solid** (`Pendulum L2 (CAD)`) | Body Elements | File `cad/meshes/L2.STL`, Inertia Custom `p.pend.*` | the aluminium rod |
| **Simulink-PS Converter** (`tau to PS`) | Simscape › Utilities | Input signal unit `N*m` | Simulink number → physical torque |
| 4 × **PS-Simulink Converter** | Simscape › Utilities | units `rad`, `rad/s`, `rad`, `rad/s` | measured angle/speed → Simulink numbers |
| **Mux** | Simulink › Signal Routing | Number of inputs 4 | combine into one vector x |

### The arm joint (motor)

![Revolute Joint: Arm joint](guide/B03_joint.png)

- **State Targets → Position** `x0(1)`, **Velocity** `x0(2)`, both with **High** priority. The initial state comes from the Workspace.
- **Actuation → Torque: Provided by Input.** This adds a **t** port, where the motor torque enters.
- **Actuation → Motion: Automatically Computed.** The motion comes from the forces, not from a prescribed trajectory.
- **Sensing → Position and Velocity.** This adds the **q** and **w** output ports. These are our encoders.

### The pendulum joint

![Revolute Joint: Pendulum joint](guide/N21_pendulum_joint.png)

- **Torque: None.** Nothing drives the pendulum, which is what makes the system **under-actuated**.
- Sensing q and w are on, so θ1 and θ1' are measured.

### The CAD bodies

![File Solid with custom inertia](guide/B04_filesolid.png)

**Why Custom inertia and not "Calculate from Geometry":** we want the exact URDF numbers, scaled for PLA and aluminium, and we want our equations to use the **same** numbers. That makes the Simscape-vs-equations test a fair comparison.

### The frame transform and gravity

![Rigid Transform: URDF arm origin](guide/B05_transform.png)

![Mechanism Configuration: gravity](guide/B06_gravity.png)

### The converters

![Simulink-PS Converter](guide/N13_sl_to_ps.png)

![PS-Simulink Converter](guide/N14_ps_to_sl.png)

**Why converters:** Simscape blocks carry **physical signals**, which have units (the red lines). Ordinary Simulink blocks carry plain numbers. A converter is needed at every boundary between the two.

### Wiring

Connect the frame ports. **B** is the base side of a block and **F** is the follower side.

```
World ─┬─ Mechanism Configuration
       ├─ Solver Configuration
       ├─ Base (CAD)
       └─ B: Arm joint :F ── B: URDF arm origin :F ─┬─ Arm L1 (CAD)
                                                     └─ B: To pendulum pivot :F ── B: Pendulum joint :F ── Pendulum L2 (CAD)
tau ── tau to PS ── t (Arm joint)
Arm joint q, w  ── th0 to SL, th0d to SL ─┐
Pendulum joint q, w ── th1 to SL, th1d to SL ┴─ Mux ── x
```

The finished subsystem:

![Inside the Simscape plant](guide/B02_plant.png)

## D.6 The top level of the open-loop model

Click the up-arrow (or the model name in the address bar) to go back to the top level. Add these blocks:

| Block (name) | Library | Setting | Why |
|---|---|---|---|
| **Constant** (`Motor torque tau`) | Simulink › Sources | Value `tau_in` | the motor torque. It is 0 for the free-motion tests. |
| **To Workspace** (`log x`) | Simulink › Sinks | Variable `x`, Save format **Array** | saves the state so the script can compare it with the equations |
| **Gain** (`rad to deg`) | Simulink › Math Operations | `180/pi` | so the scopes show degrees |
| **Demux** | Simulink › Signal Routing | 4 outputs | splits x into θ0, θ0', θ1, θ1' |
| 2 × **Scope** | Simulink › Sinks | | live plots of θ0 and θ1 |
| 2 × **Terminator** | Simulink › Sinks | | ends the two speed outputs we don't plot, so there are no warnings |

![Constant block: tau_in](guide/N10_constant_tau_in.png)

![To Workspace: log x](guide/N11_to_workspace.png)

![Gain: rad to deg](guide/N12_gain_rad2deg.png)

The finished top level:

![Furuta_OpenLoop.slx](guide/B01_openloop_model.png)

## D.7 Run it

1. In the Command Window, type `x0 = [0;0;pi-deg2rad(30);0];`. This starts the pendulum 30° from hanging.
2. Press **Run**. The **Multibody Explorer** opens with the 3D animation, and the scopes show the swing.
3. If you get an error, see Part J (Troubleshooting).

---

# Part E — Milestone 1: the validation script

Create a **script** called `M1_model.m`:

```matlab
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
% -> 0, 0, +11.6, -11.6 rad/s : the pole at +11.6 means the upright
%    pendulum is UNSTABLE (it falls with time constant 1/11.6 = 0.09 s)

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
```

![M1_model.m](guide/A08_M1_script.png)

**How it is organised:**
- Each `%%` is a step you can run on its own with **Ctrl+Enter**.
- The function at the bottom, `run_open_loop`, runs the Simscape model with `sim` and the equations with `ode45`, at the same time points.
- `Simulink.SimulationInput` lets the script change `x0` for one run **without** changing the Workspace.

**Run it section by section. You should see:**

1. **Section 1:** A, B, C, D and the open-loop poles 0, 0, ±11.62. That is the stability result.

![Section 1 output](guide/C01_M1_poles.png)

2. **Section 2, Test 1:** the pendulum starts 30° from hanging. Simscape (blue) and the equations (red) lie on top of each other.

![Test 1](guide/C02_M1_test1_figure.png)

3. **Section 3, Test 2:** the pendulum starts 2° from upright and falls. The linear model agrees until about 38°.

![Test 2](guide/C04_M1_test2_figure.png)

![Test differences printed](guide/C03_M1_tests.png)

**Why these two tests:**
- **Test 1** checks the **whole nonlinear model**: large angles, coupling and energy. It is an independent check, because Simscape built its own equations.
- **Test 2** shows the instability, and **where the linear model is valid**. That matters because the controllers are designed on the linear model.

**Milestone 1 is complete:** you have a model (Simscape + equations + TA linear model) and an open-loop validation (Tests 1 and 2).

---

# Part F — The controllers

Create the **function** `controllers.m`:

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

%% 4) Swing-up + catch (used by Furuta_SwingUp.slx, see swingup_controller.m)
c.swing.K = c.lqr.K;                       % catch with the LQR above
c.swing.Jp = p.Jp;  c.swing.mgl = p.m1*p.g*p.l1;    % for the pendulum energy E
c.swing.kE = 10;                           % energy-pumping gain
c.swing.kd = 0.01;                         % arm damping while swinging
c.swing.b_m = p.motor.b;                   % motor back-EMF, cancelled while swinging
c.swing.tau_swing = 0.015;                 % gentle torque while swinging -> ~5 swings [N.m]
c.swing.catch_angle   = deg2rad(20);       % switch to LQR within 20 deg of upright
c.swing.release_angle = deg2rad(45);       % back to swinging if it falls past 45 deg
end
```

**Why each design choice:**

| Controller | How we chose it |
|---|---|
| **The model** | All designs use `linear_model(p, 'up', true)`: the plant **with the motor**. Its fast pole `p_motor` = −73.5 (the arm speed, braked by the back-EMF) is kept by both pole-placement designs: moving it means fighting the motor, with bigger gains and less phase margin. |
| **PID on θ1** | With the motor, θ1/τ = b4·s/(s³ + a2·s² + a1·s + a0). With PID, the closed loop is a 3rd-order polynomial. We choose poles **−10 ± 10j** (ζ = 0.707, ωn = 14 rad/s, **faster than the 10.9 rad/s instability**) and **−73.5**, then solve for Kp, Ki and Kd by matching coefficients, by hand. |
| **Pole placement** | Full state feedback τ = −K·x. Dominant poles **−5 ± 5j**: ζ = 0.707 gives about 4% overshoot, and Ts ≈ 4/(ζωn) = 0.8 s. Two fast poles at **−15 and −73.5** so the dominant pair sets the response. |
| **Requirements** (section 0) | Settling < 1 s, ζ ≥ 0.7, phase margin ≥ 45°, \|τ\| ≤ 0.2 N·m, arm within ±30° and back to 0. Every design is checked against them in `M2_control.m`. |
| **LQR** | Instead of guessing poles, we state limits using **Bryson's rule**: weight = 1/(largest allowed)². Arm 15°, pendulum 10°, pendulum speed 200°/s, torque 0.2 N·m. `lqr` finds the best K. The speed limit makes it robust: without it, the LQR went unstable when l1 was 20 % longer. |
| **Swing-up** (bonus) | energy pumping, then catch with the LQR. See Part K. |

---

# Part G — The closed-loop model (Milestone 2)

## G.1 Start from the open-loop model

Open `Furuta_OpenLoop.slx`, then use **SIMULATION → Save ▾ → Save As** and name it `Furuta_ClosedLoop.slx`. Set the Stop time to **3**. Delete the `Motor torque tau` Constant.

**Why copy it:** the plant subsystem, the logging and the scopes are identical. Only the controller is new.

## G.2 The PID subsystem

1. Add a **Subsystem** and name it `PID on theta1`. Go inside, and name the input `x` and the output `tau`.
2. Add these blocks inside:

| Block | Setting | Why |
|---|---|---|
| **Selector** (`theta1`) | Index **3**, Input port size **4** | picks θ1 out of x |
| **Selector** (`theta1_dot`) | Index **4**, Input port size **4** | picks θ1' out of x. We use the measured speed, so no derivative block is needed. |
| **Integrator** (`Integral`) | default | ∫θ1 dt for the I term |
| **Gain** ×3 (`Kp`, `Ki`, `Kd`) | `c.pid.Kp`, `c.pid.Ki`, `c.pid.Kd` | the PID gains from `controllers.m` |
| **Sum** | List of signs `+++` | τ = Kp·θ1 + Ki·∫θ1 + Kd·θ1' |

![Selector: theta1 (index 3)](guide/N19_selector_theta1.png)

![Gain: Kp](guide/N20_gain_Kp.png)

![Inside the PID](guide/B08_pid.png)

**Why there is no "error = reference − θ1" block:** the reference is θ1 = 0, so the error is simply θ1.

## G.3 State feedback, the controller switch and the torque limit

| Block (name) | Library | Setting | Why |
|---|---|---|---|
| **Gain** (`Pole placement  -Kpp*x`) | Math Operations | Gain `-c.pp.K`, **Multiplication: Matrix(K\*u)** | K is 1×4 and x is 4×1. The matrix mode computes the product −K·x as one number. Element-wise mode would give 4 numbers. |
| **Gain** (`LQR  -Klqr*x`) | Math Operations | Gain `-c.lqr.K`, **Multiplication: Matrix(K\*u)** | the same, with the LQR gain |
| **Constant** (`ctrl (1 PID, 2 PP, 3 LQR)`) | Sources | `ctrl` | choose the controller from the Workspace |
| **Multiport Switch** (`Controller select`) | Signal Routing | **3** data ports, one-based | input 1 picks: ctrl = 1 → PID, 2 → pole placement, 3 → LQR |
| **Saturation** (`Torque limit`) | Discontinuities | Upper `p.tau_max`, Lower `-p.tau_max` | our safe limit for the motor, 0.2 N·m |

![Saturation: torque limit](guide/N17_saturation.png)

![Constant: ctrl](guide/N18_constant_ctrl.png)

## G.4 The DC motor subsystem

Add a **Subsystem** named `DC motor GA25-370` with **two inputs**, `tau_cmd` and `x`, and **two outputs**, `tau` and `V`. Inside:

| Block (name) | Setting | Why |
|---|---|---|
| **Gain** (`Driver: torque to volts`) | `p.motor.R/p.motor.Kt` | the driver turns the torque command into a voltage, V = (R/Kt)·τ_cmd |
| **Saturation** (`Supply +-12 V`) | Upper `p.motor.V`, Lower `-p.motor.V` | the driver cannot give more than the supply |
| **Selector** (`theta0_dot`) | Index **2**, Input port size **4** | the arm speed θ0' |
| **Gain** (`Back-EMF Ke`) | `p.motor.Ke` | the voltage the spinning motor generates |
| **Sum** (`V - Ke*w`) | List of signs `+-` | the voltage left to drive current |
| **Gain** (`Current (Ohm law)`) | `1/p.motor.R` | i = (V − Ke·θ0')/R |
| **Gain** (`Torque Kt`) | `p.motor.Kt` | τ = Kt·i, the torque on the arm |

Connect the saturated voltage to both the Sum and the `V` output.

![Inside the motor subsystem](figures/model_motor.png)

At the top level, add **To Workspace** (`log u`, variable `u`, Array) and a **Scope** (`tau [N.m]`) on the motor's `tau` output, and **To Workspace** (`log V`, variable `V`, Array) and a **Scope** (`motor voltage [V]`) on its `V` output.

## G.5 Wire the feedback loop

The chain is: controllers → Controller select → Torque limit → DC motor → plant. The plant output **x** goes back to the input of **all three** controllers and to the motor's `x` input. That line is the feedback, the "closed loop".

![Furuta_ClosedLoop.slx](figures/model_closed_loop.png)

## G.6 Add comment notes

The project asks for "clearly named, commented subsystems". **Double-click an empty spot** of the canvas and type a note, for example *"CONTROLLERS: each reads x and outputs a torque command; ctrl picks one."* Do the same for the actuator, the plant and the logging, and put a short title note at the top. Right-click a note → **Format → Background Color** to make it stand out. Our notes look like this:

![Furuta_ClosedLoop.slx with its notes](figures/model_closed_loop.png)

## G.7 Run it

Press **Run**. The pendulum starts 10° from upright (`x0` from `setup_workspace`), and the LQR (`ctrl = 3`) brings it back.

![3D view at t = 0](guide/B09_explorer.png)

![LQR run](guide/F03_demo_ctrl3.png)

To try the other controllers, type `ctrl = 1` (PID) or `ctrl = 2` (pole placement), then press Run again. Or create `demo_balance.m`, which runs all three in turn with the 3D view in real time:

```matlab
%% Demo for the TA: watch the CAD model balance with each controller
%  Run ONE section at a time: click in the section, then press Ctrl+Enter.
%  Each run is the same as pressing Run in Furuta_ClosedLoop.slx: the 3D view
%  (Multibody Explorer) opens and plays in real time, then a plot of the run appears.
%  Same model, same motor, same start for all three: only "ctrl" changes.
%  Each run lasts sim_time seconds (10 s), starting start_deg (20 deg) from upright.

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
out  = run_model('Furuta_ClosedLoop');
show_run(out, 'PID on \theta_1');

%% 2) Pole placement: balances AND brings the arm back to 0
ctrl = 2;
out  = run_model('Furuta_ClosedLoop');
show_run(out, 'Pole placement');

%% 3) LQR: balances AND brings the arm back, with the best margins
ctrl = 3;
out  = run_model('Furuta_ClosedLoop');
show_run(out, 'LQR');

%% 4) (optional) Tap the balanced pendulum instead of a release
%  A tap = an impulse of 1e-4 N.m.s on the pendulum: it starts upright but moving.
dq   = [p.I0 p.h; p.h p.Jp] \ [0; 1e-4];
x0   = [0; dq(1); 0; dq(2)];
ctrl = 3;                          % try 1, 2 or 3
out  = run_model('Furuta_ClosedLoop');
show_run(out, 'Tap on the pendulum');
x0   = [0; 0; deg2rad(start_deg); 0];   % back to the normal start

%% ---------------------------------------------------------------------------
function out = run_model(mdl)
% Same as pressing Run: start the model, wait until it stops, return its output
set_param(mdl, 'SimulationCommand', 'start');
while ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
    pause(0.2);
end
out = evalin('base', 'out');
end

function show_run(out, name)
% Pendulum angle, arm angle and motor torque of one run
f = figure('Name', name);  theme(f, 'light');
subplot(3,1,1); plot(out.tout, rad2deg(out.x(:,3)), 'LineWidth', 1.5); grid on;
ylabel('\theta_1 pendulum [deg]');  title(name);
subplot(3,1,2); plot(out.tout, rad2deg(out.x(:,1)), 'LineWidth', 1.5); grid on;
ylabel('\theta_0 arm [deg]');
subplot(3,1,3); plot(out.tout, out.u, 'LineWidth', 1.5); grid on;
ylabel('motor \tau [N.m]');  xlabel('t [s]');
fprintf('%s: pendulum ends at %.2f deg (0 = upright), arm ends at %.1f deg\n', ...
        strrep(name, '\theta_1', 'theta1'), rad2deg(out.x(end,3)), rad2deg(out.x(end,1)));
end
```

---

# Part H — Milestone 2: the analysis script

Create the **script** `M2_control.m`:

```matlab
%% Milestone 2 - Stability analysis and control (PID, pole placement, LQR)
%  Run section by section (Ctrl+Enter).

clear; close all; clc;
load_system('Furuta_ClosedLoop');   % load first: opening the model runs setup_workspace
p = params();
% Milestone 2 plant = GA25-370 motor + pendulum (input: torque command to the driver)
[A, B, C, D] = linear_model(p, 'up', true);     % upright  (theta1 = 0)
[Ad, Bd]     = linear_model(p, 'down', true);   % hanging  (theta1 = 180 deg)
if ~isfolder('figures'), mkdir('figures'); end

%% 1) Equilibrium points and open-loop stability
poles_upright = eig(A)
% -> 0, -73.5, -10.7, +10.9 rad/s : +10.9 is in the right half plane => UPRIGHT is UNSTABLE
poles_hanging = eig(Ad)
% -> 0, -73.1, -0.12 +-10.8j rad/s : all in the left half plane (0 aside) => HANGING is STABLE
%    (the motor's back-EMF brakes the arm, and through the arm the swing slowly dies out)
% The pole at 0 is the arm angle: no spring holds the arm, so any theta0 is an equilibrium.
% The pole near -73 is the arm speed, braked by the motor's back-EMF (about b_m/I0).
% Without the motor (Milestone 1, linear_model(p)) the poles are 0, 0, +-11.6 and 0, 0, +-11.6j.

%% 2) Controllability and observability (upright)
rank_controllability = rank(ctrb(A, B))   % 4 = full  -> we can place all poles
rank_observability   = rank(obsv(A, C))   % 4 = full  -> theta0, theta1 sensors are enough

%% 3) Requirements, controller design and closed-loop poles (see controllers.m)
c = controllers(p);
fprintf('Motor: b_m = Kt*Ke/R = %.4f N.m.s/rad,  driver gives %.1f V per N.m\n', p.motor.b, p.motor.R/p.motor.Kt);
fprintf('Requirements: Ts < %.1f s, zeta >= %.1f, PM >= %d deg, |tau| <= %.1f N.m, arm within %d deg\n\n', ...
        c.req.Ts_max, c.req.zeta_min, c.req.PM_min, c.req.tau_max, c.req.arm_max);

fprintf('PID on theta1:   Kp = %.4f   Ki = %.4f   Kd = %.4f\n', c.pid.Kp, c.pid.Ki, c.pid.Kd);
fprintf('Pole placement:  K = [%s]\n', num2str(c.pp.K, '%9.4f'));
fprintf('LQR:             K = [%s]\n\n', num2str(c.lqr.K, '%9.4f'));

disp('Closed-loop poles:');
disp('PID (pendulum loop):');   damp(c.pid.poles(:))   % + the arm pole at 0 (the PID does not see theta0)
disp('Pole placement:');        damp(eig(A - B*c.pp.K))
disp('LQR:');                   damp(eig(A - B*c.lqr.K))
% All poles in the left half plane -> all three closed loops are stable.
% (PID: the arm's pole at 0 is not moved, because the PID does not use theta0.)

%% 4) Gain and phase margins (loop broken at the motor input)
% The open loop is unstable, so the gain can be raised as much as we like; the gain
% margin tells how much it can be REDUCED before the loop goes unstable again.
s  = tf('s');
G1 = tf(ss(A, B, [0 0 1 0], 0));                       % theta1 / tau
% (PID: minreal cancels the PID's 1/s against the zero at s = 0 of theta1/tau)
L  = {minreal(-(c.pid.Kp + c.pid.Ki/s + c.pid.Kd*s)*G1), ...   % PID: tau = C(s)*theta1
      ss(A, B, c.pp.K, 0), ss(A, B, c.lqr.K, 0)};      % K:    tau = -K*x
names = {'PID', 'Pole placement', 'LQR'};

f = figure('Name', 'M2 margins', 'Position', [50 100 1800 450]); theme(f, 'light');
for k = 1:3
    m = allmargin(L{k});
    GainReduction_dB(k, 1) = 20*log10(min(m.GainMargin));    %#ok<SAGROW>
    PhaseMargin_deg(k, 1)  = min(m.PhaseMargin);             %#ok<SAGROW>
    DelayMargin_ms(k, 1)   = 1000*min(m.DelayMargin);        %#ok<SAGROW>
    ClosedLoopStable(k, 1) = m.Stable;                       %#ok<SAGROW>
    subplot(1, 3, k); margin(L{k}); grid on;
    title(sprintf('%s:  PM %.0f deg,  GM %.1f dB', names{k}, ...
          PhaseMargin_deg(k), GainReduction_dB(k)));
end
margins = table(GainReduction_dB, PhaseMargin_deg, DelayMargin_ms, ClosedLoopStable, 'RowNames', names)
save_figure(f, 'M2_margins.png');

%% 5) Simulate the three controllers on the Simscape model (two tests)
% Test A: pendulum released 10 deg from upright.
% Test B: a tap on the upright pendulum = a torque impulse J on the pendulum joint.
%         An impulse changes the speeds instantly:  M * dq' = [0; J]  ->  dq' = M \ [0; J]
J_tap = 1e-4;                                          % impulse [N.m.s]
dq    = [p.I0 p.h; p.h p.Jp] \ [0; J_tap];             % jump in [theta0'; theta1']
tests = {'A: released 10 deg from upright', [0; 0; deg2rad(10); 0];
         'B: tap on the pendulum',          [0; dq(1); 0; dq(2)]};
for i = 1:2
    for k = 1:3                                % ctrl = 1 PID, 2 pole placement, 3 LQR
        res(i, k) = run_closed_loop(tests{i, 2}, k);    %#ok<SAGROW>
    end
end

%% 6) Plots
files = {'M2_controller_comparison.png', 'M2_disturbance.png'};
col = {'#0072BD', '#D95319', '#77AC30'};
for i = 1:2
    f = figure('Name', ['M2 test ' tests{i,1}(1)], 'Position', [100 100 800 700]); theme(f, 'light');
    for k = 1:3
        r = res(i, k);
        subplot(3,1,1); hold on; plot(r.t, rad2deg(r.x(:,3)), 'Color', col{k}, 'LineWidth', 1.5);
        subplot(3,1,2); hold on; plot(r.t, rad2deg(r.x(:,1)), 'Color', col{k}, 'LineWidth', 1.5);
        subplot(3,1,3); hold on; plot(r.t, r.u,               'Color', col{k}, 'LineWidth', 1.5);
    end
    subplot(3,1,1); grid on; ylabel('\theta_1 pendulum [deg]'); legend(names);
    title(['Test ' tests{i,1} ' (Simscape model)']);
    subplot(3,1,2); grid on; ylabel('\theta_0 arm [deg]');
    subplot(3,1,3); grid on; ylabel('motor \tau [N.m]'); xlabel('t [s]');
    yline([-p.tau_max p.tau_max], 'k--', 'HandleVisibility', 'off');
    save_figure(f, files{i});
end

%% 7) Performance tables (Section 4.7 metrics)
for i = 1:2
    clear T
    for k = 1:3
        T(k) = metrics(res(i, k), p);                                  %#ok<SAGROW>
    end
    T = struct2table(T, 'RowNames', names);
    if i == 1
        resultsA = T                                                    %#ok<NOPTS>
        writetable(T, fullfile('figures', 'M2_results.csv'), 'WriteRowNames', true);
    else
        resultsB = T                                                    %#ok<NOPTS>
        writetable(T, fullfile('figures', 'M2_results_disturbance.csv'), 'WriteRowNames', true);
    end
end
% Rise time  : theta1 from 90% to 10% of its first peak.  Peak time / overshoot: the
%              largest swing to the other side of 0 (needed to bring the arm back).
% Settling   : last time |theta1| > 0.2 deg (2% of 10 deg).
% IAE, ISE, ITAE of theta1 in rad.  Sat: % of the time the command is at +-tau_max.
% Peak_u, RMS_u: motor shaft torque (command minus back-EMF). Peak_V: motor voltage.
% Steady-state errors are the values at t = 3 s. PID leaves the arm away from 0.
% Simulation is deterministic, so repeating a test gives identical numbers; on the
% hardware each test will be repeated (Phase 3).

%% 8) Requirements check (Test A + margins + poles)
zeta = [min(damp(c.pid.poles(:))), min(damp(eig(A - B*c.pp.K))), min(damp(eig(A - B*c.lqr.K)))].';
R1_settling = resultsA.Settling_s       < c.req.Ts_max;
R2_damping  = zeta                      >= c.req.zeta_min - 1e-6;
R3_phase    = margins.PhaseMargin_deg   >= c.req.PM_min;
R4_torque   = resultsA.Peak_u_Nm        <= c.req.tau_max + 1e-9;
R5_arm      = resultsA.Max_arm_deg      <= c.req.arm_max & abs(resultsA.SSE_theta0_deg) < 1;
requirements = table(R1_settling, R2_damping, R3_phase, R4_torque, R5_arm, 'RowNames', names)
% PID fails R5 on purpose: it only measures theta1, so it cannot bring the arm back.
% This is why the project asks for state feedback (pole placement, LQR).

%% 9) Robustness: model errors (gains designed on the nominal model)
% m1 and l1 +-20 %, J0 from 0.8x up to 3x (encoder and gearbox are not in the CAD).
km = [0.8 1 1.2];  kl = [0.8 1 1.2];  kJ = [0.8 1 2 3];     % 3 x 3 x 4 = 36 plants
worst = -inf(3, 1);  nStable = zeros(3, 1);
for a = km, for b = kl, for d = kJ
    q = perturb(p, a, b, d);
    [Aq, Bq] = linear_model(q, 'up', true);
    a0 = -q.motor.b*q.m1*q.g*q.l1/(q.I0*q.Jp - q.h^2);                       % PID pendulum loop
    cp = [1, q.motor.b*Bq(2) - Bq(4)*c.pid.Kd, -Aq(4,3) - Bq(4)*c.pid.Kp, a0 - Bq(4)*c.pid.Ki];
    w  = [max(real(roots(cp))); max(real(eig(Aq - Bq*c.pp.K))); max(real(eig(Aq - Bq*c.lqr.K)))];
    worst   = max(worst, w);
    nStable = nStable + (w < 0);
end, end, end
robustness = table(worst, nStable, 'RowNames', names, ...
    'VariableNames', {'Worst_pole_real_part', 'Stable_plants_of_36'})
% LQR is stable for all 36 plants. PID and pole placement only fail in the extreme
% corner (l1 20 % longer AND J0 3x larger), which is one more reason to prefer LQR.

%% ---------------------------------------------------------------------------
function save_figure(f, name)
% Save a figure to figures/ without the axes toolbars
for ax = findall(f, 'Type', 'axes').'
    if ~isempty(ax.Toolbar), ax.Toolbar.Visible = 'off'; end
end
drawnow; exportgraphics(f, fullfile('figures', name), 'Resolution', 200);
end

function r = run_closed_loop(x0, ctrl)
% Simulate Furuta_ClosedLoop.slx (motor + Simscape plant) for one controller
in  = Simulink.SimulationInput('Furuta_ClosedLoop');
in  = in.setVariable('x0', x0).setVariable('ctrl', ctrl);
in  = in.setModelParameter('SimMechanicsOpenEditorOnUpdate', 'off', 'EnablePacing', 'off', ...
                           'StopTime', '3');   % no 3D window, full speed, 3 s
out = sim(in);
r.t = out.tout;  r.x = out.x;  r.u = out.u;  r.V = out.V;
end

function m = metrics(r, p)
% Section 4.7 metrics of one run
t = r.t;  th1 = r.x(:,3);  u = r.u;  T = t(end);
ucmd = r.V*p.motor.Kt/p.motor.R;                       % torque command (driver input)
[pk, ip] = max(abs(th1));  s0 = sign(th1(ip));        % first/largest peak and its side
i90 = find(abs(th1) >= 0.9*pk, 1, 'last');             % falling from 90% ...
i10 = find(abs(th1(i90:end)) <= 0.1*pk, 1) + i90 - 1;  % ... to 10% of the peak
other = -s0*th1;  other(1:ip) = 0;                     % swing to the other side of 0
[os, io] = max(other);
i_out = find(abs(th1) > deg2rad(0.2), 1, 'last');
dt = diff(t);  sat = abs(ucmd(1:end-1)) >= p.tau_max - 1e-6;

m.Max_theta1_deg  = rad2deg(pk);
m.Rise_s          = t(i10) - t(i90);
m.Peak_time_s     = t(io);
m.Overshoot_pct   = 100*max(os, 0)/pk;
m.Settling_s      = t(min(i_out + 1, numel(t)));
m.SSE_theta1_deg  = rad2deg(th1(end));
m.SSE_theta0_deg  = rad2deg(r.x(end,1));
m.Max_arm_deg     = rad2deg(max(abs(r.x(:,1))));
m.IAE             = trapz(t, abs(th1));
m.ISE             = trapz(t, th1.^2);
m.ITAE            = trapz(t, t.*abs(th1));
m.Peak_u_Nm       = max(abs(u));
m.RMS_u_Nm        = sqrt(trapz(t, u.^2)/T);
m.Sat_pct         = 100*sum(dt(sat))/T;
m.Peak_V          = max(abs(r.V));
end

function q = perturb(p, km, kl, kJ)
% Plant with model errors: pendulum mass x km, length x kl, arm inertia x kJ
q = p;
q.m1 = p.m1*km;  q.l1 = p.l1*kl;  q.J1 = p.J1*km*kl^2;  q.J0 = p.J0*kJ;
q.I0 = q.J0 + q.m1*q.L0^2;  q.Jp = q.J1 + q.m1*q.l1^2;  q.h = q.m1*q.L0*q.l1;
end
```

**Run it section by section:**

1. **Section 1:** eigenvalues of both equilibria, with the motor. Upright: 0, −73.5, −10.7, +10.9, so it is **unstable**. Hanging: 0, −73.1, −0.12 ± 10.85j, so it is **stable**.
2. **Section 2:** both ranks are 4: the system is **controllable** and **observable**.
3. **Section 3:** the requirements, the gains, and the closed-loop poles with their damping (`damp`). Every pole is in the left half plane, so every closed loop is **stable**. This is the closed-loop pole justification that M2 asks for.
4. **Section 4:** gain, phase and delay margins (`allmargin`) and the Bode plots. PM = 51° / 59° / 99°.

![Margins](figures/M2_margins.png)

5. **Sections 5–6:** two tests on the motor + Simscape plant (10° release, and a tap on the pendulum), and their plots.

![Test A](figures/M2_controller_comparison.png)

![Test B](figures/M2_disturbance.png)

6. **Section 7:** the project's performance metrics (rise, peak and settling time, overshoot, steady-state errors, IAE/ISE/ITAE, peak and RMS torque, saturation, peak voltage), saved in `figures/M2_results*.csv`.
7. **Section 8:** the requirements check. Pole placement and LQR pass all five; the PID fails the arm requirement.
8. **Section 9:** robustness: 36 plants with model errors. All three controllers are stable for all 36.

**Why the script uses `setVariable`:** each run sets `ctrl` only **for that run**. The Workspace `ctrl` stays as it was, so the model still runs normally afterwards.

**Milestone 2 is complete:** you have the stability analysis of both equilibria, three controllers with justified poles and margins, simulations on the nonlinear plant, the full metric tables, a requirements check and a robustness check.

---

# Part I — Checklist before you submit

- [ ] `params.m` with the right materials, ideally from **weighed** parts
- [ ] `M1_model.m` runs; the figures are in `figures/`
- [ ] Open-loop poles explained: 0, 0, ±11.6
- [ ] Simscape-vs-equations difference explained: 0.14°, due to CAD detail; 8e-6 rad with an ideal rod
- [ ] Motor constants (datasheet) and the motor model, and friction (assumed 0), documented in `params.m`
- [ ] `M2_control.m` runs; the tables are in `figures/M2_results*.csv`
- [ ] Eigenvalues of both equilibria with the motor: upright 0, −73.5, −10.7, +10.9; hanging 0, −73.1, −0.12 ± 10.85j
- [ ] Controllability and observability ranks = 4
- [ ] The requirements, the poles of every controller and why they were chosen
- [ ] Gain and phase margins of all three controllers
- [ ] Release and tap tests with the section 4.7 metrics, the requirements check and the robustness check
- [ ] The comparison: with the PID the arm keeps turning; pole placement and LQR control both angles
- [ ] `demo_balance.m` shows each controller balancing in 3D
- [ ] Every model and subsystem has comment notes; `CHANGELOG.md` lists the dated versions
- [ ] Assumptions stated: datasheet DC-motor model (no inductance, no gearbox inertia), no friction, thin-rod equations, τmax = 0.2 N·m (half the motor's rated 0.42 N·m), PLA solid print, aluminium rod

---

# Part J — Troubleshooting

| Error / problem | Cause | Fix |
|---|---|---|
| *Unrecognized function or variable 'params'* | wrong Current Folder | set the current folder to `V2` |
| *Unrecognized variable 'p'* (or `x0`, `ctrl`, `c`) in a block | the Workspace is empty | run `setup_workspace`, or check the PreLoadFcn |
| *The unit could not be read from the file …STL* | File Solid unit type not set | Unit Type **Custom**, Unit **m** |
| *File not found …STL* | wrong current folder, or the meshes are not in `cad/meshes` | go to `V2` and check the folder |
| The pendulum falls straight away in the closed loop | a sign error in the PID, or controllers designed without the motor | `ctrl = 3`; check that Kp, Ki, Kd > 0 and that `controllers.m` uses `linear_model(p, 'up', true)` |
| *Multiport Switch: control input…* | `ctrl` is not 1, 2 or 3 | `ctrl = 3` |
| MATLAB crashes or "low disk space" warnings | the C: drive is full; Simulink stores temporary data there | free a few GB on C: and restart MATLAB |
| Persistent-variable error in a MATLAB Function block | the block runs in continuous time | set its sample time, e.g. `1e-3` |

---

# Part K — Bonus: swing-up from hanging

`Furuta_SwingUp.slx` starts with the pendulum **hanging**. It swings it up by pumping energy, then catches it with the LQR. The controller is a **MATLAB Function block** running every 1 ms; its code is `swingup_controller.m`:

```matlab
function tau = swingup_controller(x, sw)
%SWINGUP_CONTROLLER  Swing the pendulum up from hanging, then balance it with LQR.
%
%   x  = [theta0; theta0_dot; theta1; theta1_dot]   (theta1 = 0 upright, pi hanging)
%   sw = settings from setup_workspace.m (gains, limits, LQR gain K)
%
%   1) SWING-UP (energy pumping)
%      Pendulum energy, zero when it is at rest upright:
%          E = 1/2*Jp*theta1_dot^2 + m1*g*l1*(cos(theta1) - 1)
%      Hanging at rest E = -2*m1*g*l1 (negative). From the equations of motion,
%          dE/dt ~ -h*cos(theta1)*theta1_dot * theta0_ddot
%      so pushing the arm with  tau = kE*E*theta1_dot*cos(theta1)  gives
%      dE/dt ~ -kE*E*(...)^2 > 0 while E < 0: every swing adds energy until
%      E = 0, i.e. until the pendulum just reaches the top.  A small arm
%      damping term -kd*theta0_dot keeps the arm from spinning up.
%      The motor's back-EMF brakes the arm (tau = tau_cmd - b_m*theta0'), which
%      would kill the pumping, so while swinging we add +b_m*theta0' to cancel it.
%
%   2) CATCH (LQR)
%      When the pendulum is within sw.catch_angle of upright, switch to the
%      Milestone 2 LQR  tau = -K*(x - x_ref). x_ref holds the arm at the angle
%      where the catch happened. If the pendulum ever falls past
%      sw.release_angle, go back to swinging (it will try again).

persistent balancing th0_ref
if isempty(balancing), balancing = false; th0_ref = 0; end

th0 = x(1);        th0d = x(2);
th1 = wrap(x(3));  th1d = x(4);              % theta1 in [-pi, pi): one full turn = 0

if ~balancing && abs(th1) < sw.catch_angle
    balancing = true;   th0_ref = th0;       % close to the top: catch it here
elseif balancing && abs(th1) > sw.release_angle
    balancing = false;                       % lost it: swing up again
end

if balancing
    tau = -sw.K * [th0 - th0_ref; th0d; th1; th1d];      % LQR from Milestone 2
else
    E   = 0.5*sw.Jp*th1d^2 + sw.mgl*(cos(th1) - 1);
    tau = sw.kE*E*th1d*cos(th1) - sw.kd*th0d;
    tau = min(max(tau, -sw.tau_swing), sw.tau_swing);   % gentle torque while swinging
    tau = tau + sw.b_m*th0d;                             % cancel the motor's back-EMF
end
end

function a = wrap(a)
a = mod(a + pi, 2*pi) - pi;
end
```

![Furuta_SwingUp.slx](figures/model_swingup.png)

![Swing-up in 3D](guide/E01_swingup_explorer.png)

![Swing-up result](figures/swingup.png)

**Why energy pumping:**
- The pendulum's energy E is 0 at the top and negative when hanging.
- Pushing the arm with τ = kE·E·θ1'·cos θ1 always increases E while it is negative. So every swing gets bigger, until the pendulum just reaches the top.
- There, the LQR, which only works near upright, takes over.
- The motor's back-EMF would brake the arm and stop the pumping, so while swinging the controller adds +b_m·θ0' to its command (back-EMF compensation).
- The model is the closed-loop model with the MATLAB Function block in place of the controllers: Swing-up + LQR → Torque limit → DC motor → plant.

---

*Reference documents:*
- `EXPLANATION` (full theory, every block, every variable);
- `PRESENTATION_GUIDE` (the live demo script);
- `README.md`.
