# Furuta Pendulum Project – Full Explanation (V2)

This guide explains the whole project from zero: the physics, the CAD file, every MATLAB file, every Simulink/Simscape block, and every result. The last section lists questions the TA may ask, with answers.

---

## Contents

1. What the system is
2. The project folders (V1, V1.5, V2)
3. The CAD model (URDF): what it is, what was wrong, how we fixed it
4. Parameters: from the CAD to the TA model (`params.m`)
5. The physics: deriving the equations with Lagrange (`furuta_eom.m`)
6. Linearisation and the TA state-space model (`linear_model.m`), with and without the motor
7. The Simscape model: every block
8. The Simulink models: every block
9. The controllers (`controllers.m`)
10. The scripts: Milestone 1 (`M1_model.m`), Milestone 2 (`M2_control.m`) and the live demo (`demo_balance.m`)
11. `setup_workspace.m`, `tools/make_models.m`, `figures/`
12. Results and how to read them
13. Assumptions and limitations
14. Likely TA questions, with answers
15. **Every variable in MATLAB**: what each name in the Workspace and in the code means
16. References

---

## 1. What the system is

A **Furuta pendulum** (also called a rotary inverted pendulum) has two moving parts.

- **The arm.** A DC motor turns it in a horizontal plane. Its angle is **θ0**.
- **The pendulum.** It hangs from the end of the arm and swings freely in the vertical plane that is perpendicular to the arm. Its angle is **θ1**.

There is only **one input**, the motor torque **τ** (in Milestone 2, the torque command sent to the motor driver), and **two outputs**: θ0 and θ1. This makes the system *under-actuated*: one motor has to control two angles. You cannot push the pendulum directly. You can only move the arm, and the arm's motion moves the pendulum.

The goal is to keep the pendulum **upright** (θ1 = 0). Upright is an **unstable** equilibrium. Without control the pendulum falls. A controller has to keep moving the arm so that the pivot stays underneath the pendulum.

**Sign conventions** (the same as the TA's Sheet 2, Q4):

| Symbol | Meaning |
|---|---|
| θ0 | Arm angle, positive counter-clockwise when seen from above. 0 is the arm's direction in the CAD. |
| θ1 | Pendulum angle. **0 = upright**, π = hanging down. Positive θ1 means the pendulum leans the way the arm moves when θ0 increases. |
| τ | Motor torque on the arm [N·m] |
| x | State vector = [θ0, θ0', θ1, θ1'] (angle, speed, angle, speed) |

---

## 2. The project folders

| Folder | What it is |
|---|---|
| `V1` | The first full version. It has a cascade PID with anti-windup, robustness sweeps and 14 files. It works, but it is too complex to present. |
| `V1.5` | The simplified version. It has the same theory in a few short files. The parameters are guesses (placeholders). |
| **`V2`** | **The current version.** It is V1.5 with the plant built from our team's real CAD model, a corrected `body.urdf`. **Present this one.** |

The V2 files:

```
V2/
├── cad/furuta.urdf          corrected CAD description (links, joints, masses, inertias)
├── cad/meshes/*.STL         3D shapes of base, arm (L1), pendulum (L2)
├── params.m                 all physical numbers (from the URDF) + TA parameters
├── furuta_eom.m             full nonlinear equations of motion
├── linear_model.m           TA linear state-space model A, B, C, D
├── controllers.m            PID, pole placement, LQR design
├── setup_workspace.m        creates the variables the .slx models read
├── Furuta_OpenLoop.slx      Simscape plant driven by a constant torque
├── Furuta_ClosedLoop.slx    3 controllers + DC motor + Simscape plant
├── demo_balance.m           live demo: the 3D model balancing with each controller
├── M1_model.m               Milestone 1 script
├── M2_control.m             Milestone 2 script
├── swingup_controller.m     swing-up (energy pumping) + LQR catch
├── Furuta_SwingUp.slx       starts hanging, swings up, balances
├── tools/make_models.m      rebuilds the three .slx files (not presented)
├── figures/                 all plots + results table
├── README.md                short summary
├── CHANGELOG.md             dated history of the versions
├── EXPLANATION.md/.pdf     this file
├── PRESENTATION_GUIDE.pdf  screen-by-screen live demo guide (screenshots)
└── guide/                  the screenshots used in the guide
```

**How to run:** open MATLAB in `V2`. Run `M1_model.m`, then `M2_control.m`, section by section with **Ctrl+Enter**. To watch the 3D model balance with each controller, run `demo_balance.m` section by section (section 10.3).

---

## 3. The CAD model (URDF)

### 3.1 What a URDF is

**URDF** (Unified Robot Description Format) is an XML text file that describes a robot as a tree. The tree is made of **links** (rigid bodies) connected by **joints**.

- **A link** contains three things:
  - `<inertial>`: the mass, the centre of mass position (`origin xyz`), and the inertia tensor (`ixx iyy izz ixy ixz iyz`). The tensor is about the centre of mass.
  - `<visual>`: an STL mesh used only for the picture.
  - `<collision>`: a shape for contact detection. We do not use it.
- **A joint** contains four things:
  - `type`: `fixed`, `revolute`, `continuous` (revolute with no limits), and so on.
  - `parent` and `child` links.
  - `origin xyz rpy`: where the child frame sits relative to the parent frame. `rpy` is roll, pitch, yaw. The rotation is R = Rz(yaw)·Ry(pitch)·Rx(roll).
  - `axis`: the direction the joint turns about, written in the child frame.

Our URDF was exported from SolidWorks with the "SW2URDF" add-in. The original export is in `cad/cad/Modern control/body/`, packed as `body.rar`. It has 3 links:

| Link | Parts in it | Mass (CAD) |
|---|---|---|
| `base_link` | motor (drawn as a JGA25-371; the real motor is the GA25-370 12 V 250 rpm, same size), base parts 1 and 2, shaft coupler | 305 g |
| `L1` (arm) | arm part 3 + encoder | 93.0 g (at the default density) |
| `L2` (pendulum) | Part5 (the rod) | 4.42 g (at the default density) |

### 3.2 What was wrong in `body.urdf`

The export log (`export.log`) says *"Creating joint from parent base_link to child L1 failed"*, and says the same for L2. As a result:

1. **Both joints were `fixed` with `axis 0 0 0`.** A fixed joint cannot move, so the robot had **0 degrees of freedom**. A real Furuta pendulum needs 2.
2. **L2 (pendulum) had `base_link` as its parent.** The pendulum must ride on the arm, so its parent has to be `L1`.
3. **The pendulum's joint origin was just where the part happened to be placed in the assembly.** It was not defined as a pivot.
4. **No material was assigned.** The mesh volumes compared with the masses give a density of about **1000 kg/m³** for every part. That is SolidWorks' default when no material is chosen. (Volume check: pendulum 4.29 cm³ → 4.42 g; arm 92.9 cm³ → 93.0 g.) **Fix:** the arm is 3D printed in **PLA (1240 kg/m³)** and the pendulum rod is **aluminium (2700 kg/m³)**. So the arm's mass and inertia are multiplied by 1.24 and the rod's by 2.70. The arm becomes 115.3 g and the rod 11.9 g.
5. The base's centre of mass lies outside its own mesh. This looks like a y/z axis mix-up. It does not matter, because the base never moves.

### 3.3 How we fixed it (`cad/furuta.urdf`)

We measured the geometry directly from the STL meshes in MATLAB (`stlread`):

- **Motor shaft.** The arm mesh has a hole of radius 4 mm around its own **y axis**, through the origin of the L1 frame. Once the URDF rotation is applied, the L1 y axis points straight up (world z). So **the motor axis is the L1 y axis**, and the arm extends along **−z** of L1.
- **Pendulum pivot.** The pendulum mesh has a hole of radius 3 mm, centred at the **origin of the L2 frame**, with its axis along **L2 z**. The rod runs along **+y of L2**, 130 mm long. Its centre of mass is at y = 49.9 mm.
- **Where that hole is on the arm.** Converting the L2 origin into L1 coordinates gives **(0, 0.01649, −0.10180) m**. The pendulum axis is **exactly the L1 z axis**, which is the arm's long axis. That is correct for a Furuta pendulum.

The corrected file multiplies the masses and inertias by 1.24 (PLA: base and arm) and by 2.70 (aluminium: pendulum rod). The centres of mass stay the same, because a uniform density does not move them. It also rebuilds the joints:

```xml
<joint name="theta0" type="continuous">       <!-- motor -->
  <parent link="base_link"/> <child link="L1"/>
  <origin xyz="0 0 0.141" rpy="1.5708 0 0.83085"/>
  <axis xyz="0 1 0"/>                          <!-- L1 y = vertical -->
</joint>
<joint name="theta1" type="continuous">       <!-- pendulum -->
  <parent link="L1"/> <child link="L2"/>
  <origin xyz="0 0.016490 -0.101801" rpy="0 0 0"/>
  <axis xyz="0 0 1"/>                          <!-- along the arm -->
</joint>
```

The pendulum joint has `rpy = 0 0 0`. So at joint angle 0, L2 has the same orientation as L1. L2's y axis (along the rod) then equals L1's y axis (straight up), which means **joint angle 0 = upright**, matching the TA model.

**Check:** `importrobot('furuta.urdf')` reads it as a 2-joint chain, base → L1 (revolute) → L2 (revolute), and `smimport` also loads it. A 3D render with both angles at 0 shows the pendulum standing upright on the encoder at the arm tip (`figures/cad_assembly_upright.png`).

![CAD assembly at θ0 = θ1 = 0 (upright)](figures/cad_assembly_upright.png)

---

## 4. Parameters (`params.m`)

`params.m` is a function that returns a structure `p`. It has two parts.

### Part 0 – materials

```matlab
p.rho_arm  = 1240;     % arm: PLA, solid print [kg/m^3]
p.rho_pend = 2700;     % pendulum rod: aluminium [kg/m^3]
sa = p.rho_arm/1000;   % the CAD export used 1000 kg/m^3
sp = p.rho_pend/1000;
```

Every mass, moment of inertia and product of inertia of the arm is multiplied by `sa`, and those of the pendulum by `sp`. Mass = density × volume, and inertia = ∫r² dm, so both are proportional to the density when the density is uniform. The centres of mass do not change. To use another material (PETG 1270, ABS 1040, steel 7850), change `p.rho_arm` or `p.rho_pend`. If you weigh a part, use density = 1000 × (measured mass / CAD mass at 1000).

### Part 1 – raw numbers from the CAD export, scaled to the real materials

```matlab
p.arm.m, p.arm.com, p.arm.I, p.arm.P      % arm L1:   mass, COM, [Ixx Iyy Izz], [Iyz Izx Ixy]
p.pend.m, p.pend.com, p.pend.I, p.pend.P  % pendulum: same
p.pivot                                    % pivot position in the arm frame
```

Every value is given in that link's own frame. The inertias are about the link's centre of mass. The Simscape model uses these exact numbers, and they equal the values written in `cad/furuta.urdf`.

### Part 2 – the TA model parameters, computed from Part 1

| Parameter | Formula in the code | Meaning | Value |
|---|---|---|---|
| m1 | `p.pend.m` | Pendulum mass | 11.94 g |
| l1 | `p.pend.com(2)` | Pivot → pendulum centre of mass (along the rod) | 49.85 mm |
| J1 | `p.pend.I(3)` | Pendulum inertia about its COM, about the pivot-axis direction (Izz) | 2.009e-5 kg·m² |
| L0 | `-p.pivot(3) - p.pend.com(3)` | Motor axis → pendulum centre of mass, along the arm (101.80 − 7.50 mm; the COM sits in the middle of the 15 mm thick rod) | 94.30 mm |
| J0 | `Iyy + m·(xc² + zc²)` | Arm inertia about the motor axis. Uses the **parallel axis theorem**: the inertia about the COM plus m·d², where d is the distance from the COM to the motor axis | 3.793e-4 kg·m² |
| g | 9.81 | Gravity | m/s² |
| τmax | 0.20 | Torque limit we allow the controller. The GA25-370 datasheet gives 0.42 N·m rated and 0.74–0.88 N·m stall, so 0.2 N·m is about half the rated torque: a safe limit. | N·m |

Short names used in the equations:

| Name | Formula | Meaning | Value |
|---|---|---|---|
| I0 | J0 + m1·L0² | Total inertia about the motor axis (arm + pendulum mass at radius L0) | 4.855e-4 kg·m² |
| Jp | J1 + m1·l1² | Pendulum inertia about its pivot (parallel axis theorem) | 4.978e-5 kg·m² |
| h | m1·L0·l1 | Coupling between arm and pendulum | 5.615e-5 kg·m² |

### Part 3 – the DC motor (`p.motor`)

The motor is a GA25-370 geared DC motor (12 V, 250 rpm). **Milestone 1** checks the mechanics alone, so there the motor is an ideal torque source. **Milestone 2 and the swing-up include the motor model** between the controller and the pendulum.

| Constant | Value | How we got it (GA25-370 12 V 250 rpm datasheet) |
|---|---|---|
| N (gear ratio) | 34 | printed in the datasheet (1:34) |
| V (supply) | 12 V | datasheet; also the driver's voltage limit |
| R (winding resistance) | 8 Ω | 12 V ÷ stall current 1.5 A (datasheet 1.2–1.8 A) |
| Kt (torque constant, output) | 0.54 N·m/A | stall torque 0.81 N·m ÷ stall current 1.5 A (datasheet 0.74–0.88 N·m) |
| Ke (back-EMF constant, output) | 0.46 V·s/rad | 12 V ÷ no-load speed 250 rpm (26.2 rad/s) |
| b_m = Kt·Ke/R | 0.031 N·m·s/rad | back-EMF braking on the arm (computed) |

Only N is printed directly; R, Kt and Ke are calculated from the datasheet's stall current, stall torque and no-load speed. Because the stall torque and no-load speed are measured at the output shaft, Kt and Ke already include the gearbox. Kt and Ke should be equal in SI units for an ideal motor. 0.54 and 0.46 are close, which is a good sanity check.

**The motor model** (all at the gearbox output shaft):

```
driver:  V   = (R/Kt)·τ_cmd          limited to ±12 V      (14.8 V per N·m)
motor:   i   = (V − Ke·θ0')/R                               (Ohm's law with back-EMF)
         τ   = Kt·i = τ_cmd − b_m·θ0'                       (b_m = Kt·Ke/R = 0.031 N·m·s/rad)
```

So the controller still thinks in torque, the driver turns that into a voltage, and the motor gives back the torque **minus a braking term** proportional to the arm speed. That braking (the back-EMF) acts like strong friction on the arm: b_m/I0 ≈ 64 1/s, so on its own the arm would stop within about 50 ms.

Not modelled: the winding inductance (not in the datasheet; for a motor this size L/R is typically under 1 ms, much faster than the pendulum), the rotor inertia reflected through the gearbox (N²·J_rotor, unknown; covered by the robustness check with 3× J0) and gearbox backlash. On the hardware, R is measured with a multimeter and Ke by spinning the motor and measuring speed and voltage.

### Part 4 – friction (`p.b0`, `p.b1`)

Both joints turn on ball bearings, and there is no hardware yet to measure them, so **viscous friction is assumed to be zero** (b0 = b1 = 0) and is not in `furuta_eom.m`. On the prototype it will be identified like this:
- **b1 (pendulum):** let the pendulum swing freely from the hanging position and measure how fast the swing dies out. The decay rate of the amplitude gives b1.
- **b0 (arm):** spin the arm, switch the motor off and measure how fast it coasts down.

---

## 5. Equations of motion (Lagrange) – `furuta_eom.m`

### 5.1 Energies

The Lagrangian is **L = T − V**: kinetic energy minus potential energy.

The pendulum's centre of mass sits at distance L0 from the motor axis and l1 from the pivot. Its velocity has three parts:

- **Tangential** (along the direction the arm moves): `L0·θ0' + l1·cos θ1·θ1'`. The arm carries the pivot, and the pendulum's own swing adds to that.
- **Radial** (along the arm): `−l1·sin θ1·θ0'`. When the pendulum leans, its mass sits off to the side, and the arm's rotation swings it.
- **Vertical**: `−l1·sin θ1·θ1'`.

Squaring and adding gives v² = L0²θ0'² + 2·L0·l1·cos θ1·θ0'θ1' + l1²θ1'² + l1²·sin²θ1·θ0'².

Adding the rotational energy of the arm (½·J0·θ0'²) and of the rod gives:

```
T = ½·(I0 + Jp·sin²θ1)·θ0'²  +  h·cos θ1·θ0'·θ1'  +  ½·Jp·θ1'²
V = m1·g·l1·cos θ1          (largest when upright, θ1 = 0)
```

The rod's rotational energy is ½·J1·θ1'² for its own swing, plus ½·J1·sin²θ1·θ0'² for the part of the arm's rotation it feels.

### 5.2 Lagrange's equation

For each angle q, **d/dt(∂L/∂q') − ∂L/∂q = generalised force**. The force is τ for θ0 and 0 for θ1. Working through this gives:

```
(I0 + Jp·sin²θ1)·θ0'' + h·cos θ1·θ1'' = τ + h·sin θ1·θ1'² − 2·Jp·sin θ1·cos θ1·θ0'·θ1'
h·cos θ1·θ0''         + Jp·θ1''        = Jp·sin θ1·cos θ1·θ0'² + m1·g·l1·sin θ1
```

In matrix form, this is **M(θ1)·[θ0''; θ1''] = rhs**.

### 5.3 The code, line by line

```matlab
function dx = furuta_eom(x, tau, p)
th0d = x(2);  th1 = x(3);  th1d = x(4);      % unpack the state
s = sin(th1);  c = cos(th1);
M   = [p.I0 + p.Jp*s^2,  p.h*c;              % mass (inertia) matrix
       p.h*c,            p.Jp ];
rhs = [tau + p.h*s*th1d^2 - 2*p.Jp*s*c*th0d*th1d;      % right-hand side
       p.Jp*s*c*th0d^2 + p.m1*p.g*p.l1*s];
acc = M \ rhs;                               % solve the 2x2 system -> accelerations
dx  = [th0d; acc(1); th1d; acc(2)];          % derivative of the state
```

`ode45` uses this function to simulate the "true" nonlinear system. There is no friction in it.

---

## 6. Linear model (TA model) – `linear_model.m`

### 6.1 Linearisation about upright

Near θ1 = 0 we make three approximations: sin θ1 ≈ θ1, cos θ1 ≈ 1, and products of small speeds ≈ 0. The equations become the **TA equations**:

```
I0·θ0'' + h·θ1''                = τ
h·θ0''  + Jp·θ1'' − m1·g·l1·θ1  = 0
```

In matrix form: `[I0 h; h Jp]·[θ0''; θ1''] = [τ; m1·g·l1·θ1]`. Multiply by the inverse of the 2×2 matrix. Its determinant is **Δ = I0·Jp − h²**.

```
θ0'' = a23·θ1 + b2·τ          a23 = −h·m1·g·l1/Δ = −m1²·g·L0·l1²/Δ = −15.61
θ1'' = a43·θ1 + b4·τ          a43 =  I0·m1·g·l1/Δ                  = 134.95
                              b2  =  Jp/Δ                           = 2368.7
                              b4  = −h/Δ                            = −2672.0
                              Δ   = 2.102e-8
```

### 6.2 State space

```
x = [θ0; θ0'; θ1; θ1']     x' = A·x + B·τ      y = C·x

A = [0 1  0   0          B = [ 0         C = [1 0 0 0      D = [0
     0 0 a23  0                b2              0 0 1 0]          0]
     0 0  0   1                 0
     0 0 a43  0]               b4 ]
```

- Row 1: θ0' = θ0'. Row 3: θ1' = θ1'. These are just definitions.
- Rows 2 and 4 are the two linear equations above.
- C picks out θ0 and θ1: we have **two encoders**.

**About the TA slide:** its **b2 and b4 are correct**. Its **a23 and a43 do not follow from its own equations**. Solving the 2×2 system above gives the expressions we use. You can show this on the board in 3 lines by inverting [I0 h; h Jp].

### 6.3 What A tells us (eigenvalues)

The characteristic equation is λ²·(λ² − a43) = 0, so **λ = 0, 0, +√a43, −√a43 = 0, 0, ±11.62 rad/s**.

- **0, 0**: θ0 does not appear in any equation, because nothing pulls the arm back to a particular angle. The arm behaves like a double integrator.
- **+11.62**: a pole in the right half plane, so the system is **unstable**. A small lean grows like e^(11.6·t). The time constant is 1/11.6 ≈ 0.09 s, so the pendulum falls in a fraction of a second.
- **−11.62**: the stable mirror pole.

### 6.4 The other equilibrium: hanging (`linear_model(p, 'down')`)

The project asks for **both** equilibrium points. Hanging means θ1 = π + d with d small. Then sin θ1 ≈ −d and cos θ1 ≈ −1, so h changes sign and gravity pulls back instead of tipping over:

```
[I0 −h; −h Jp]·[θ0''; d''] = [τ; −m1·g·l1·d]

a23 = −h·m1·g·l1/Δ   (same)        b2 = Jp/Δ   (same)
a43 = −I0·m1·g·l1/Δ  (sign flips)  b4 = +h/Δ   (sign flips)
```

The eigenvalues are **0, 0, ±11.62j rad/s**:
- **±11.62j**: on the imaginary axis. The hanging pendulum is **stable**: it swings back and forth at 11.62 rad/s (period 0.54 s). It never settles, because the model has no friction. With friction the poles move slightly left and the swing dies out.
- **0, 0**: the arm, the same double integrator as before.

| Equilibrium | Eigenvalues | Stability |
|---|---|---|
| Upright (θ1 = 0) | 0, 0, ±11.62 | **Unstable** (pole in the right half plane) |
| Hanging (θ1 = 180°) | 0, 0, ±11.62j | **Stable**, undamped (marginally stable without friction) |

### 6.5 Adding the motor (`linear_model(p, eq, true)`, used in Milestone 2)

The motor gives τ = τ_cmd − b_m·θ0' (section 4, Part 3). Putting this into x' = A·x + B·τ:

```
x' = A·x + B·(τ_cmd − b_m·θ0')   →   A_motor = A − B·b_m·[0 1 0 0],   B stays the same
```

Only the θ0' column of A changes: A(2,2) = −b2·b_m and A(4,2) = −b4·b_m. The input is now the torque command τ_cmd.

| Equilibrium (with the motor) | Eigenvalues | Stability |
|---|---|---|
| Upright | 0, **−73.5**, −10.7, **+10.9** | **Unstable** (+10.9 in the right half plane) |
| Hanging | 0, **−73.1**, −0.12 ± 10.85j | **Stable** (all poles in the left half plane, except the arm angle at 0) |

- **0**: the arm angle. Nothing pulls the arm to a particular angle, so one pole stays at 0.
- **−73.5**: the arm speed, braked by the back-EMF (about b_m/I0). Before, this was the second pole at 0.
- **+10.9**: the falling pendulum, slightly slower than 11.6. With a free arm, the arm swings back as the pendulum falls, which lets the pendulum fall faster. The braked arm stays almost still, so the pendulum falls nearly as on a fixed pivot: √(m1·g·l1/Jp) = 10.8 rad/s.
- **Hanging −0.12 ± 10.85j**: the swing now slowly dies out, because the swinging pendulum moves the arm and the motor brakes it.

This is the model all three controllers are designed on (section 9).

---

## 7. The Simscape plant – every block

The plant is the subsystem **"Furuta pendulum (Simscape)"**. It is identical in both models. It has one input, `tau` (N·m), and one output, `x`, a 4×1 vector [θ0; θ0'; θ1; θ1'].

### 7.1 What Simscape Multibody is

Simscape Multibody does **not use our equations**. You describe the machine instead: bodies (mass, inertia, shape), joints, and frames. Simscape builds and solves the equations of motion by itself. That is why it can **check** our hand derivation: if Simscape and `furuta_eom.m` agree, the derivation is right.

Every Simscape block connects through **frames**. A frame is a point plus three axes. The lines between Simscape blocks are frame connections, not signals. On a joint, **B** is the base frame (the fixed side) and **F** is the follower frame (the side that moves).

### 7.2 The blocks, in signal order

| Block | Library | What it does / settings |
|---|---|---|
| **tau** (Inport) | Simulink | The motor torque coming from outside the subsystem (a Simulink signal). |
| **tau to PS** (Simulink-PS Converter) | Simscape | Converts the Simulink number into a *physical signal* with units of **N·m**. Simscape blocks only accept physical signals. |
| **World** (World Frame) | Multibody | The fixed ground reference. Its z axis points up, the same as the URDF base frame. |
| **Mechanism Configuration** | Multibody | Sets **gravity = [0 0 −g]**, pointing down along world z. |
| **Solver Configuration** | Simscape | Required once in every Simscape network. It holds the solver settings for the physical model. It is connected to World. |
| **Base (CAD)** (File Solid) | Multibody | The base and motor mesh `cad/meshes/base_link.STL`. It is attached rigidly to World, so it never moves and is **only for the picture**. Its inertia is a point mass, which does not matter because it cannot move. |
| **Arm joint (θ0)** (Revolute Joint) | Multibody | The motor. It rotates about the **z axis of its base frame**, which is world z (the vertical motor shaft). See 7.3 for its settings. |
| **URDF arm origin** (Rigid Transform) | Multibody | Moves from the joint frame to the arm's CAD frame (L1). Translation [0 0 0.141] m, which is the height of the arm. Rotation: sequence XYZ about base axes, angles [1.5708 0 0.83085] rad. That is the URDF's rpy: roll 90° makes L1's y axis point up, and yaw 47.6° gives the arm's heading in the CAD. |
| **Arm L1 (CAD)** (File Solid) | Multibody | The arm mesh `L1.STL`, with custom inertia: mass `p.arm.m`, centre of mass `p.arm.com`, moments `p.arm.I` and products `p.arm.P`, all from the URDF. Shown in blue. |
| **To pendulum pivot** (Rigid Transform) | Multibody | Moves from the arm frame to the pivot hole: translation `p.pivot` = [0 0.01649 −0.10180] m (101.8 mm out along the arm, 16.5 mm up). There is no rotation, so the next joint's z axis is the arm's long axis. |
| **Pendulum joint (θ1)** (Revolute Joint) | Multibody | The free pivot. It rotates about the arm's long axis and has no motor. See 7.3. |
| **Pendulum L2 (CAD)** (File Solid) | Multibody | The pendulum mesh `L2.STL`, with custom inertia `p.pend.*`. It is attached directly to the joint's follower frame, so joint angle 0 means upright. Shown in red. |
| **th0 / th0d / th1 / th1d to SL** (PS-Simulink Converter ×4) | Simscape | Convert the joints' measured angles (rad) and speeds (rad/s) back into ordinary Simulink signals. |
| **Mux** | Simulink | Combines the 4 signals into one vector, x = [θ0; θ0'; θ1; θ1']. |
| **x** (Outport) | Simulink | The state goes out of the subsystem. |

![The Simscape plant subsystem](figures/model_simscape_plant_CAD.png)

**File Solid** means the shape comes from a CAD file (STL). The STL files are in metres, so the units are set to *Custom: m*. **Custom inertia** means we enter the mass properties ourselves, rather than letting Simscape compute them from the shape and a density. This way the dynamics come exactly from the URDF.

### 7.3 Revolute Joint settings (both joints)

| Setting | Arm joint | Pendulum joint | Why |
|---|---|---|---|
| Actuation → Torque | **Provided by Input** | None | The motor only drives the arm. That is what makes the system under-actuated. |
| Actuation → Motion | Automatically computed | Automatically computed | The motion comes from the forces. Nothing is prescribed. |
| Sensing → Position, Velocity | on | on | Gives us θ and θ'. These are the encoders. |
| State Targets → Position | `x0(1)`, High priority | `x0(3)`, High priority | The initial angle comes from the workspace variable `x0`. |
| State Targets → Velocity | `x0(2)`, High priority | `x0(4)`, High priority | The initial speed. |
| Internal mechanics | 0 (no friction or spring) | 0 | Matches the equations. |

### 7.4 Hidden blocks you may see

If you search the model with "look under masks", you will find blocks named `EVAL_KEY`, `INPUT_…`, `OUTPUT_…`, `Goto`/`From` and so on, inside the converters and the Solver Configuration. **Simscape creates these automatically** when it compiles the model. We did not add them, and you never present them.

---

## 8. The Simulink models – every block

**Comment notes.** Every model and subsystem has light-blue comment boxes, as the project's guidelines ask ("clearly named, commented subsystems"). The text at the top of each model gives its purpose and says that its variables come from `setup_workspace.m`. The boxes along the bottom explain each part: controllers, actuator (torque limit and motor), plant and data logging. Inside the PID, motor and plant subsystems, a note gives the equations. `tools/make_models.m` creates them (function `note`), so a rebuild keeps them.

All models have the same settings:

| Setting | Value | Why |
|---|---|---|
| Solver | `ode45` (variable step) | Accurate. It is also the solver we use for the reference equations. |
| RelTol / AbsTol | 1e-8 / 1e-10 | Tight, so that a difference between models is a real difference and not solver error. |
| MaxStep | 1e-3 s | Smooth plots. |
| StopTime | 4 s (open loop), 3 s (closed loop) | The scripts override it when needed. |
| PreLoadFcn | `setup_workspace` | Opening the model creates the variables automatically. |
| ReturnWorkspaceOutputs | on | `out = sim(...)` returns everything in one object. |

### 8.1 `Furuta_OpenLoop.slx` (Milestone 1)

```
[Motor torque tau] ──► [Furuta pendulum (Simscape)] ──► x ─┬─► [log x]
                                                           └─► [rad to deg] ─► [Demux] ─► scopes
```

| Block | Type | What it does |
|---|---|---|
| Motor torque tau | Constant | Outputs `tau_in` (0 by default), so the pendulum moves freely. |
| Furuta pendulum (Simscape) | Subsystem | The plant from section 7. |
| log x | To Workspace | Saves x as an array named `x` (one row per time step). The scripts read it with `out.x`. |
| rad to deg | Gain 180/π | Converts to degrees for the scopes. |
| Demux | Demux (4) | Splits the vector into θ0, θ0', θ1, θ1'. |
| θ0 arm [deg], θ1 pendulum [deg] | Scope | Live plots of the two angles. |
| T2, T4 | Terminator | End the two speed signals we do not plot, which avoids "unconnected" warnings. |

### 8.2 `Furuta_ClosedLoop.slx` (Milestone 2)

```
             ┌─► [PID on theta1] ──────────┐
x ───────────┼─► [Pole placement -Kpp*x] ──┼─► [Controller select] ─► [Torque limit] ─► [DC motor GA25-370] ─► [Plant] ─► x
             └─► [LQR -Klqr*x] ────────────┘           ▲                                   ▲    │
                                     [ctrl (1 PID, 2 PP, 3 LQR)]                        x ───┘    └─► [log u], [log V], scopes
```

| Block | Type | What it does |
|---|---|---|
| PID on theta1 | Subsystem | τ = Kp·θ1 + Ki·∫θ1 dt + Kd·θ1'. See below. |
| Pole placement −Kpp\*x | Gain, Matrix(K*u) | τ = −K·x with K = `c.pp.K` (1×4). |
| LQR −Klqr\*x | Gain, Matrix(K*u) | τ = −K·x with K = `c.lqr.K` (1×4). |
| ctrl (1 PID, 2 PP, 3 LQR) | Constant | Chooses which controller drives the motor. |
| Controller select | Multiport Switch | The first input is the control number: ctrl = 1 passes the PID, 2 the pole placement, 3 the LQR. |
| Torque limit | Saturation ±`p.tau_max` | Clips the torque command to ±0.2 N·m, our safe limit for the motor. |
| DC motor GA25-370 | Subsystem | Driver + motor (section 4, Part 3): turns the torque command into a voltage, and the voltage into the shaft torque minus the back-EMF braking. Its second input is x, for the arm speed θ0'. See below. |
| Furuta pendulum (Simscape) | Subsystem | The plant. Its output x is fed back to the controllers and to the motor. This feedback is the closed loop. |
| log u, τ [N·m] | To Workspace, Scope | Save and plot the **motor shaft torque** as `u`. |
| log V, motor voltage [V] | To Workspace, Scope | Save and plot the motor voltage as `V`. |
| log x, rad to deg, Demux, scopes, T2, T4 | | The same as in the open-loop model. |

**Inside "DC motor GA25-370":**

| Block | What it does |
|---|---|
| tau_cmd, x (Inports) | The torque command and the state. |
| Driver: torque to volts (Gain R/Kt) | V = (R/Kt)·τ_cmd = 14.8 V per N·m. |
| Supply +-12 V (Saturation) | The driver cannot give more than the 12 V supply. (With the 0.2 N·m limit we need at most 3 V, so it never clips.) |
| theta0_dot (Selector, index 2) | Picks the arm speed θ0' from x. |
| Back-EMF Ke (Gain) | The voltage the spinning motor generates, Ke·θ0'. |
| V - Ke*w (Sum +−) | The voltage left to push current through the winding. |
| Current (Ohm law) (Gain 1/R) | i = (V − Ke·θ0')/R. |
| Torque Kt (Gain) | τ = Kt·i, the torque on the arm. |
| tau, V (Outports) | The shaft torque (to the plant) and the voltage (to the log). |

![Inside "DC motor GA25-370"](figures/model_motor.png)

**Inside "PID on theta1":**

| Block | What it does |
|---|---|
| x (Inport) | The full state vector. |
| theta1 (Selector, index 3) | Picks θ1 from x. |
| theta1_dot (Selector, index 4) | Picks θ1' from x. The encoder speed is used directly, so no derivative block is needed. |
| Integral (Integrator) | ∫θ1 dt. |
| Kp, Ki, Kd (Gain) | `c.pid.Kp`, `c.pid.Ki`, `c.pid.Kd`. |
| Sum (+++) | Adds the three terms. |
| tau (Outport) | The torque command. |

The reference is θ1 = 0, so the error is just θ1. That is why there is no subtraction block.

![Furuta_ClosedLoop.slx top level](figures/model_closed_loop.png)

---

## 9. The controllers (`controllers.m`)

All three are designed on the **linear model with the motor** (A, B from `linear_model(p, 'up', true)`, section 6.5). They are then tested on the **nonlinear Simscape** plant with the motor model and the torque limit.

**Why the motor matters here:** the back-EMF is strong. The pole-placement gain designed *without* the motor (the old one) would be **unstable** on the real motor (closed-loop poles at +21 ± 26j), and the old PID formula would also be unstable (a pole at +5.7). So the motor has to be in the design model.

Each design follows the project's **standard control design procedure** (Figure 2 of the project description): physical system (sections 3–4) → **setting control requirements** (9.0) → control system modelling (5–6) → apply control theory (9.2–9.4) → verify the results (9.5, 12) → test the loop (on the hardware, Phase 3).

### 9.0 Control requirements (`c.req` in `controllers.m`)

| # | Requirement | Why |
|---|---|---|
| R1 | θ1 settles (within ±0.2°) in **less than 1 s** after a 10° release | the pendulum must recover quickly |
| R2 | dominant closed-loop poles damped with **ζ ≥ 0.7** | small overshoot, no ringing |
| R3 | **phase margin ≥ 45°** | tolerate model errors and delays |
| R4 | **\|τ\| ≤ 0.2 N·m** (brief saturation allowed) | the motor limit we chose (section 4) |
| R5 | arm stays within **±30°** and returns to 0 | the arm must not wander (cable, space) |

`M2_control.m` section 8 checks every requirement for every controller.

### 9.1 Is control possible? (`M2_control.m` section 2)

- **Controllability:** rank [B AB A²B A³B] = **4** (full). The single torque input can move every state, so we can place all 4 poles anywhere we like.
- **Observability:** rank [C; CA; CA²; CA³] = **4** (full). Measuring θ0 and θ1 is enough to know the whole state. Speeds can be estimated; our Simscape sensors give them directly.

### 9.2 PID on θ1 (hand-designed by pole placement)

With the motor, the pendulum angle responds to the torque command as (from the two equations of section 6 with τ = τ_cmd − b_m·θ0'):

```
θ1/τ_cmd = b4·s / (s³ + a2·s² + a1·s + a0)
a2 = b_m·b2 = 73.3      a1 = −a43 = −135.0      a0 = −b_m·m1·g·l1/Δ = −8600
```

(With b_m = 0 this is b4/(s² − a43), the TA model's pendulum row.) Substitute τ = Kp·θ1 + Ki·∫θ1 + Kd·θ1'. The s on top cancels the 1/s of the integral, and the closed-loop polynomial is:

```
s³ + (a2 − b4·Kd)·s² + (a1 − b4·Kp)·s + (a0 − b4·Ki) = 0
```

We choose the poles:
- **−10 ± 10j**: ζ = 0.707, ωn = 14.1 rad/s, faster than the 10.9 rad/s instability.
- **−73.5**: the motor's own fast pole (the braked arm), **left where it is**. Moving it would mean fighting the motor: bigger gains and a smaller phase margin (we tried −60: PM 42°; −73.5: PM 51°).

```
(s² + 20s + 200)(s + 73.5) = s³ + 93.5s² + 1670s + 14706
```

Matching the coefficients:

```
Kd = (93.5 − a2) / (−b4)   = 0.0076
Kp = (1670 − a1) / (−b4)   = 0.6757
Ki = (14706 − a0) / (−b4)  = 8.7225
```

All the gains are positive because b4 < 0. This matches the physics: if the pendulum leans one way (θ1 > 0), push the arm the same way to get the pivot back under it.

**Limitation:** the PID only looks at θ1. The arm angle θ0 is not controlled (its pole stays at 0), so the arm ends up **turning at a constant speed** while the pendulum stays balanced. The back-EMF needs a constant torque to keep the arm turning, and the integral term supplies it.

### 9.3 Pole placement (full state feedback)

τ = **−K·x** uses all 4 states. The closed loop is x' = (A − B·K)·x. We choose its eigenvalues:

- **−5 ± 5j**: the dominant pair. ζ = 0.707, which gives about 4% overshoot. Settling time ≈ 4/(ζ·ωn) = 4/5 = **0.8 s**.
- **−15** and **−73.5**: fast real poles, so the dominant pair sets the response. −73.5 is the motor's own pole, left in place for the same reason as in the PID. (With −15, −18, as we had before adding the motor, the phase margin drops to 15°.)

`K = place(A, B, poles)` = **[−0.1984 −0.0865 −0.9892 −0.0862]**.

### 9.4 LQR (optimal)

LQR picks the K that minimises **J = ∫ (xᵀ·Q·x + R·τ²) dt**. That cost is a trade-off between state error and control effort. Instead of guessing poles, we state what is acceptable using **Bryson's rule**: weight = 1/(largest acceptable value)².

| What | Largest acceptable | Weight |
|---|---|---|
| θ0 (arm) | 15° | Q11 = 1/(15°)² = 14.59 |
| θ1 (pendulum) | 10° | Q33 = 1/(10°)² = 32.83 |
| θ1' (pendulum speed) | 200°/s | Q44 = 1/(200°/s)² = 0.082 |
| τ | τmax = 0.2 N·m | R = 1/0.2² = 25 |

The arm speed has weight 0. `K = lqr(A, B, Q, R)` = **[−0.7639 −0.2419 −3.0145 −0.2630]**. LQR needs no pole choice, so it takes the motor into account automatically.

The closed-loop poles are −169, −20.6 and −6.75 ± 3.92j. They are all stable, and the slow pair is well damped (ζ = 0.86).

**Why the pendulum-speed weight:** without it (Q44 = 0) the LQR is a little faster, but the robustness check (section 9.5) showed it goes **unstable if l1 is 20 % longer** than in the CAD. Allowing at most 200°/s of pendulum speed makes the LQR stable for every model error we tried.

### 9.5 Stability margins and robustness (`M2_control.m` sections 4 and 9)

**Margins.** The loop is broken at the motor input: for the PID, L(s) = −C(s)·G(s) with G = θ1/τ; for state feedback, L(s) = K·(sI − A)⁻¹·B. Because the open loop is **unstable**, the gain can be raised as much as we like; the gain margin says how much it can be **reduced** before the loop goes unstable again (a negative number in dB). The Nyquist test confirms that every closed loop is stable.

| Controller | Gain may drop by | Phase margin | Delay margin |
|---|---|---|---|
| PID | 8.7 dB | **51.2°** | 45.0 ms |
| Pole placement | 6.7 dB | **58.7°** | 45.7 ms |
| LQR | 14.6 dB | **99.1°** | 15.3 ms |

All phase margins are above the 45° requirement. The LQR's delay margin (15 ms) is the smallest, because its bandwidth is the highest. It is still 15 times the 1 ms sample time we plan to use.

For the PID, `M2_control.m` uses `minreal` on L(s): the PID's 1/s and the zero at s = 0 of θ1/τ cancel. Without it, `allmargin` reports a meaningless gain margin at 0 rad/s.

![Margins](figures/M2_margins.png)

**Robustness to model errors.** The gains stay fixed (designed on the CAD model), and the plant is changed: pendulum mass m1 ±20 %, pendulum length l1 ±20 %, arm inertia J0 from 0.8× up to 3× (the encoder and the gearbox are not in the CAD). That is 3 × 3 × 4 = 36 plants.

| Controller | Stable plants (of 36) | Worst pole real part |
|---|---|---|
| PID | **36** | −5.30 |
| Pole placement | **36** | −4.31 |
| LQR | **36** | −5.85 |

All three are stable for every plant. The motor's back-EMF helps here: it damps the arm, so a heavier arm (3× J0) is no longer a problem. LQR keeps the largest stability distance.

---

### 9.6 Swing-up from hanging (`swingup_controller.m`, `Furuta_SwingUp.slx`)

The three controllers above only work **near upright**. To start from the bottom, `Furuta_SwingUp.slx` adds a swing-up stage in front of the LQR.

The test starts with the pendulum **hanging** at 179°. It is 1° off the bottom, because at exactly 180° with no speed there is no swing to pump.

**Swing-up (energy pumping)**
- The pendulum energy is E = ½·Jp·θ1'² + m1·g·l1·(cos θ1 − 1). It is 0 at rest upright, and −2·m1·g·l1 at rest hanging.
- The equations of motion give dE/dt ≈ −h·cos θ1·θ1'·θ0''.
- So the controller pushes the arm with **τ = kE·E·θ1'·cos θ1**. Then dE/dt ≈ −kE·E·(…)², which is positive while E < 0.
- Every swing therefore adds energy, until E = 0: the pendulum just reaches the top.
- A small arm-damping term −kd·θ0' stops the arm from spinning up.
- The torque is limited to 0.015 N·m, so the pumping is gentle and visible.
- **Motor:** the pumping law assumes the torque accelerates the arm. The back-EMF brakes the arm instead (τ = τ_cmd − b_m·θ0'), and with it the pendulum never gets above 26° from the bottom. So while swinging, the controller adds **+b_m·θ0'** to its command, which cancels the braking. This is the standard back-EMF compensation a motor driver uses.

**Catch (LQR)**
- Within 20° of upright, the controller switches to the **Milestone 2 LQR**.
- It holds the arm at the angle where it caught the pendulum.
- If the pendulum ever falls past 45°, it goes back to swinging.

**The controller block**
- It is a **MATLAB Function block** that runs every **1 ms (1 kHz)**, like a microcontroller.
- Its code is `swingup_controller.m`, and its gains are `c.swing` in `controllers.m`, section 4.

**Result on the motor + CAD Simscape plant**
- **Three swings, upright for good after 1.8 s.** It just misses the top on the second swing (31° short), then catches it on the far side, at 360° (also upright).
- The arm swings within a range of 143° and peaks at 61 rpm. The motor needs at most 3 V.
- The final angle is −0.045°, the same CAD balance point as before.

The model contains:
- the **Swing-up + LQR** MATLAB Function block;
- the **Torque limit** saturation (±0.2 N·m) and the same **DC motor GA25-370** block as the closed-loop model;
- the same CAD **Simscape plant**, whose initial state is `x0_swing` from `setup_workspace.m`;
- the logs and scopes.

![Swing-up result](figures/swingup.png)

## 10. The scripts

### 10.1 `M1_model.m` – Milestone 1

| Section | What it does | What to say |
|---|---|---|
| top | `load_system('Furuta_OpenLoop')` (this runs `setup_workspace`), `p = params()` | Load the model and the parameters. |
| 1 | `[A,B,C,D] = linear_model(p)`, `eig(A)` | The poles are 0, 0, ±11.62, so the system is unstable. |
| 2 | **Test 1:** start 30° from hanging (x0 = [0; 0; π − 30°; 0]), no torque, 4 s. Run Simscape (`sim`) and the equations (`ode45` on `furuta_eom`) and compare. | They agree to **2.4e-3 rad (0.14°)**. Figure: `M1_test1_hanging_swing.png`. |
| 3 | **Test 2:** start 2° from upright, 0.4 s. Simscape, equations and linear model (`initial(ss(A,B,eye(4),0), x0, t)`). | All three match while the angle is small; the linear model drifts once the angle is large. This shows the linearisation is valid only near upright. Figure: `M1_test2_upright_fall.png`. |
| `run_open_loop` (local function) | Sets `x0`, `tau_in`, StopTime, turns off the 3D window, runs `sim`, resamples Simscape on a uniform time grid (`unique` + `interp1`), runs `ode45` with tight tolerances | A helper. |

**Why the 0.14° difference is fine:** Simscape uses the real 3D CAD body. Its pendulum centre of mass is 0.04 mm off the rod's centre line, and it has tiny product-of-inertia terms. Our equations assume an ideal thin rod. We checked this: when we give Simscape an ideal thin rod, the two agree to **8e-6 rad**. So the equations and the frames are correct, and the 0.14° is the real CAD detail that the hand model ignores.

### 10.2 `M2_control.m` – Milestone 2

| Section | What it does |
|---|---|
| top | `[A,B,C,D] = linear_model(p, 'up', true)`: the model **with the motor** (section 6.5). |
| 1 | Eigenvalues of **both equilibria** with the motor: upright (0, −73.5, −10.7, +10.9: unstable) and hanging (0, −73.1, −0.12 ± 10.85j: stable). |
| 2 | `rank(ctrb(A,B))` = 4 and `rank(obsv(A,C))` = 4. |
| 3 | Prints the motor's b_m, the requirements, `c = controllers(p)`, the gains, and lists the closed-loop poles with `damp` (damping and frequency of each pole). |
| 4 | **Gain, phase and delay margins** of the three loops (`allmargin`), table `margins` and Bode plots (`M2_margins.png`). |
| 5 | **Two tests** on the **Simscape** plant (nonlinear, CAD) with the **motor model**, torque command limited to 0.2 N·m, once per controller (`ctrl` = 1, 2, 3 set through `Simulink.SimulationInput`). **Test A:** the pendulum is released **10° from upright**. **Test B:** a **tap** on the upright pendulum: a torque impulse J = 1e-4 N·m·s on the pendulum joint. An impulse changes the speeds instantly, by M·Δq' = [0; J], so the test starts with those speeds. |
| 6 | Plots θ1, θ0 and τ of all three controllers: `M2_controller_comparison.png` (test A) and `M2_disturbance.png` (test B). |
| 7 | The project's performance metrics (section 4.7) for both tests: `resultsA`, `resultsB` and the CSV files. |
| 8 | **Requirements check**: R1–R5 for every controller (table `requirements`). |
| 9 | **Robustness**: closed-loop poles of 36 plants with model errors (table `robustness`). |

The metric columns are:

- **Max θ1**: the largest |θ1| (10° in test A, the deviation caused by the tap in test B).
- **Rise time**: θ1 going from 90 % to 10 % of that peak.
- **Peak time** and **overshoot %**: the largest swing to the other side of 0, and when it happens. To bring the arm back, the pendulum has to lean the other way for a moment, so this overshoot is expected.
- **Settling time**: the last time |θ1| > 0.2° (2 % of 10°).
- **Steady-state errors** of θ1 and θ0: their values at t = 3 s.
- **Max arm**: the largest |θ0|.
- **IAE, ISE, ITAE**: ∫|θ1|dt, ∫θ1²dt and ∫t·|θ1|dt, with θ1 in rad.
- **Peak u**, **RMS u**: the largest and the RMS motor shaft torque. **Sat %**: the percentage of the time the torque command is at ±0.2 N·m. **Peak V**: the largest motor voltage.

A simulation gives exactly the same numbers every time it is repeated, so "repeat each test twice" is done on the hardware (Phase 3). Here, the robustness check in section 9 replaces it.

### 10.3 `demo_balance.m` – showing the TA the 3D model balancing

Run it **one section at a time** (click in the section, Ctrl+Enter):

| Section | What happens | What to say |
|---|---|---|
| 0 | Opens `Furuta_ClosedLoop.slx`, turns on real-time pacing, sets the start 20° from upright (`start_deg`) and the run length to 10 s (`sim_time`). | "Same model, same motor, same start for all three; only `ctrl` changes." |
| 1 | `ctrl = 1`, runs. The **Multibody Explorer** window shows the 3D CAD model. A plot appears. | "PID: the pendulum is caught, but the arm keeps turning, because the PID never measures θ0." |
| 2 | `ctrl = 2`, runs. | "Pole placement: the pendulum is caught **and** the arm comes back to 0." |
| 3 | `ctrl = 3`, runs. | "LQR: the same, with the smallest arm motion and the best margins." |
| 4 | (optional) A tap on the balanced pendulum, `ctrl = 3` (change it to 1 or 2 to compare). | "A disturbance: the controller rejects it." |

Tips:
- Each run is 10 s and plays in real time. In the Multibody Explorer, the **Play** button replays the last run, and the speed box can slow it down.
- `PacingRate` 0.5 in section 0 plays everything in slow motion.
- `run_model` (bottom of the file) does exactly what the **Run** button does: start the model, wait until it stops, return `out`.
- All three controllers catch the rod from any start up to **25°** from upright; at 26° pole placement and LQR lose it, because the 0.2 N·m torque limit is too small. 20° leaves a safe margin.
- From 20°: PID settles in 0.5 s but the arm turns 911° in 10 s; pole placement and LQR settle in about 0.9 s, with the arm swinging out at most 45° and returning to 0.
- `M2_control.m` always uses 3 s and 10° for its tables, whatever the demo sets.
- The same works by hand: open `Furuta_ClosedLoop.slx`, type `ctrl = 1` (or 2, 3) in the Command Window, and press **Run**.

---

## 11. Helper files

**`setup_workspace.m`** runs automatically when a model is opened (PreLoadFcn). It creates:

```matlab
p  = params();  c = controllers(p);
x0 = [0; 0; deg2rad(10); 0];   % initial state
tau_in = 0;                    % open-loop torque
ctrl = 3;                      % closed loop: 1 = PID, 2 = pole placement, 3 = LQR
```

To try something else, change a variable in the Command Window and press Run. For example: `ctrl = 1` for PID, `ctrl = 2` for pole placement, or `x0 = [0;0;deg2rad(20);0]` for a different start.

**`tools/make_models.m`** builds the three .slx files from code (`add_block`, `add_line`, `set_param`). You only need it if a model file is lost. Every block parameter is a variable name such as `p.arm.m`, so changing `params.m` updates the models without rebuilding them.

**`figures/`**:

| File | Shows |
|---|---|
| `cad_assembly_upright.png` | The corrected CAD assembly at θ0 = θ1 = 0 (upright) |
| `M1_test1_hanging_swing.png` | Test 1: Simscape vs equations |
| `M1_test2_upright_fall.png` | Test 2: Simscape vs equations vs linear |
| `M2_controller_comparison.png` | Test A: the 3 controllers on the Simscape plant |
| `M2_disturbance.png` | Test B: tap on the pendulum |
| `M2_margins.png` | Bode plots with gain and phase margins |
| `M2_results.csv`, `M2_results_disturbance.csv` | The metric tables of tests A and B |
| `model_open_loop.png`, `model_closed_loop.png`, `model_swingup.png` | The three models, with their comment notes |
| `model_simscape_plant_CAD.png`, `model_pid.png`, `model_motor.png` | Inside the plant, PID and motor subsystems |

---

## 12. Results

### Milestone 1

| Check | Result | Meaning |
|---|---|---|
| Open-loop poles | 0, 0, ±11.62 rad/s | Upright is unstable; the arm is a double integrator. |
| Test 1: Simscape vs equations (30° swing, 4 s) | max 2.4e-3 rad (0.14°) | The equations are right. The small difference is CAD detail. |
| The same with an ideal-rod Simscape | 8e-6 rad | Proves the frames, joints and derivation are correct. |
| Test 2: linear vs nonlinear (fall from 2°) | Equal at small angles, drifting above about 38° | The linear model is valid near upright. |

![Test 1 – free swing about hanging](figures/M1_test1_hanging_swing.png)

![Test 2 – falling from 2° off upright](figures/M1_test2_upright_fall.png)

### Milestone 2 – stability

| Check | Result |
|---|---|
| Upright eigenvalues (with the motor) | 0, −73.5, −10.7, +10.9 → unstable |
| Hanging eigenvalues (with the motor) | 0, −73.1, −0.12 ± 10.85j → stable |
| Controllability / observability | rank 4 / rank 4 |
| Phase margins (PID / PP / LQR) | 51.2° / 58.7° / 99.1° |
| Robustness (stable plants of 36) | 36 / 36 / 36 |

### Milestone 2 – Test A: released 10° from upright (motor + Simscape CAD plant, |τ_cmd| ≤ 0.2 N·m)

| | Rise (s) | Peak time (s) | Overshoot | Settling (s) | SSE θ1 / θ0 (°) | Max arm (°) | IAE | ISE | ITAE | Peak / RMS τ (N·m) | Sat | Peak V |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| PID | 0.061 | 0.16 | 25 % | 0.35 | 0.03 / **66.5** (turning) | 66.5 | 0.016 | 0.0011 | 0.0037 | 0.118 / 0.006 | 0 % | 1.7 |
| Pole placement | 0.042 | 0.14 | 45 % | 0.82 | −0.045 / 0.22 | 16.5 | 0.026 | 0.0015 | 0.0092 | 0.173 / 0.008 | 0 % | 2.6 |
| LQR | 0.030 | 0.10 | 49 % | 0.72 | −0.045 / 0.18 | 15.5 | 0.022 | 0.0013 | 0.0072 | 0.200 / 0.011 | 0.8 % | 3.0 |

![Test A – the three controllers on the Simscape CAD plant](figures/M2_controller_comparison.png)

### Milestone 2 – Test B: tap on the upright pendulum (impulse 1e-4 N·m·s)

| | Max θ1 (°) | Peak time (s) | Recovery (s) | SSE θ1 / θ0 (°) | Max arm (°) | IAE | ISE | ITAE | Peak / RMS τ (N·m) | Sat | Peak V |
|---|---|---|---|---|---|---|---|---|---|---|---|
| PID | 3.7 | 0.41 | 0.30 | 0.03 / **528** (spinning) | 528 | 0.012 | 0.0005 | 0.0034 | 0.026 / 0.002 | 0 % | 1.5 |
| Pole placement | 6.9 | 0.52 | 0.83 | −0.045 / 0.22 | 16.6 | 0.031 | 0.0021 | 0.0102 | 0.184 / 0.008 | 0 % | 2.6 |
| LQR | 8.2 | 0.44 | 0.73 | −0.045 / 0.18 | 15.1 | 0.027 | 0.0023 | 0.0078 | 0.208 / 0.011 | 0.7 % | 3.0 |

![Test B – tap on the pendulum](figures/M2_disturbance.png)

### Milestone 2 – requirements check

| | R1 settling < 1 s | R2 ζ ≥ 0.7 | R3 PM ≥ 45° | R4 \|τ\| ≤ 0.2 | R5 arm ≤ 30° and back to 0 |
|---|---|---|---|---|---|
| PID | ✔ | ✔ | ✔ | ✔ | **✘** |
| Pole placement | ✔ | ✔ | ✔ | ✔ | ✔ |
| LQR | ✔ | ✔ | ✔ | ✔ | ✔ |

**How to read it:**

- **PID** looks best on the pendulum alone (fastest settling, smallest IAE), but it fails R5: θ0 is never measured, so the arm **keeps turning** at a constant speed: 28°/s after a release, 190°/s (32 rpm) after a tap.
- **Pole placement** meets every requirement and settles close to its 0.8 s design.
- **LQR** meets every requirement with the smallest arm motion and the best margins. It uses the full torque command for a moment (under 1 % of the time), because Bryson's rule allowed up to 0.2 N·m. The shaft torque can be a little above 0.2 (0.208 in test B) when the arm moves against the command, because the back-EMF then adds to it.
- **The motor is far from its limits**: at most 3 V of the 12 V supply, and the arm turns at most 51 rpm (no-load speed 250 rpm).
- **Overshoot** looks large (25–49 %) because the pendulum must lean the other way to bring the arm back. It is a property of under-actuated balancing, not poor damping: the poles have ζ ≥ 0.7.
- The pendulum briefly swings past 0 with the state-feedback controllers. To bring the arm back, the controller must first tip the pendulum the other way. This is normal for an under-actuated system.
- The final arm angle is not exactly 0 (0.1–0.3°) because of the CAD centre-of-mass offset. The real balance point is 0.045° from the geometric vertical.

---

## 13. Assumptions and limitations (say these before the TA asks)

1. **The arm mass assumes solid PLA (1240 kg/m³, 100% infill), and the rod is aluminium (2700 kg/m³).** Printing with lower infill makes the arm lighter. The encoder sits in the arm link but is a bought part, not PLA. The motor and coupler are in the base, which does not matter because the base does not move. Weighing the printed arm (with the encoder) and the pendulum, then setting `p.rho_arm` and `p.rho_pend` from the measured masses, makes this exact.
2. **The motor model is the datasheet's DC-motor model** (Milestone 2 and swing-up; Milestone 1 uses an ideal torque source to check the mechanics alone).
    - R, Kt and Ke are calculated from the datasheet's stall current, stall torque and no-load speed, which are given as ranges; we used the middle values. Measuring R and Ke on the real motor makes them exact.
    - The winding inductance is neglected (its time constant is far faster than the pendulum).
    - τmax = 0.2 N·m is our own limit, about half the GA25-370's rated 0.42 N·m. The controllers need at most 3 V of the 12 V supply and 51 rpm of the 250 rpm no-load speed.
    - The 1:34 gearbox adds the motor rotor's inertia (times 34²) to the arm. It is not in the CAD or the datasheet. All controllers stay stable even with 3× the arm inertia.
    - Gearbox backlash is not modelled. The motor's built-in encoder sits before the gearbox, so it cannot see the backlash either.
3. **There is no friction** in the joints (b0 = b1 = 0). They turn on ball bearings, and the friction will be measured on the hardware (section 4, Part 4).
3b. **The links are rigid**: the arm and the rod do not bend.
4. **The equations use a thin-rod pendulum.** The real CAD shape differs by about 0.1°, which the Simscape model shows.
5. **The controllers are designed on the linear model.** They work near upright. Large angles (swing-up) need a different, nonlinear controller (Milestone 3).
6. **All states are measured directly**, including the speeds. On real hardware, θ0' and θ1' would come from differentiating the encoder signals with a filter, or from an observer.

---

## 14. Likely TA questions, with answers

**Q: Why is the upright position unstable?**
a43 > 0 gives an eigenvalue of +√a43 = +11.6 rad/s in the right half plane. Physically, gravity pulls the pendulum further away once it leans.

**Q: Why two poles at zero?**
No term in the equations depends on θ0, because nothing pulls the arm to a particular angle. So the arm acts like a double integrator (1/s²). With the motor (Milestone 2), the back-EMF brakes the arm speed, so one of the two moves to −73.5; the arm angle stays at 0.

**Q: Why are your a23 and a43 different from the slide?**
Solve [I0 h; h Jp]·[θ0''; θ1''] = [τ; m1·g·l1·θ1] using the 2×2 inverse, (1/Δ)·[Jp −h; −h I0]. The θ1 column gives a23 = −h·m1·g·l1/Δ and a43 = I0·m1·g·l1/Δ. The slide's b2 = Jp/Δ and b4 = −h/Δ agree with this.

**Q: What changed when you set the materials?**
Mass and inertia are proportional to density: the PLA arm is ×1.24 and the aluminium rod ×2.70.
- If **every** part had the same factor, it would cancel in A: a23 and a43 are ratios like I0·m1·g·l1/(I0·Jp − h²), with the factor twice on top and twice on the bottom. Only B would shrink.
- Here the rod got relatively heavier than the arm, so A changes too. The pole moves from ±11.2 to **±11.6 rad/s**. B is smaller, so the gains are larger.
- We moved the PID poles from −8 ± 8j to −10 ± 10j, so they stay faster than the 11.6 rad/s instability.

**Q: How did you get the parameters?**
From our SolidWorks CAD exported as a URDF. L0 and l1 come from the pivot-hole and centre-of-mass positions. J0 uses the parallel axis theorem about the motor shaft. J1 is the pendulum's Izz.

**Q: Was the URDF correct?**
No. The joints failed to export (both `fixed`, axis 0 0 0), and the pendulum was attached to the base. We rebuilt the joints from the mesh geometry (shaft hole and pivot hole) and verified the result with `importrobot` and `smimport`. The export had no material (1000 kg/m³). We set PLA (1240 kg/m³) for the 3D-printed arm and aluminium (2700 kg/m³) for the rod.

**Q: How do you know your equations are correct?**
Simscape builds its own equations from the bodies and joints. Our Lagrange equations reproduce it to 8e-6 rad with an ideal rod, and to 0.14° with the real CAD shape.

**Q: Why does the PID let the arm turn?**
It only feeds back θ1. θ0 never enters the controller, so the arm's pole at 0 stays uncontrolled. The integral term keeps a constant torque, which (against the back-EMF) keeps the arm turning at a constant speed.

**Q: Why did you choose those poles?**
- PID: −10 ± 10j (ωn = 14 rad/s, ζ = 0.707), faster than the 10.9 rad/s instability, plus −73.5, the motor's own pole, left in place.
- Pole placement: dominant −5 ± 5j (ζ = 0.707, Ts ≈ 0.8 s) and fast poles −15 and −73.5 (the motor's pole) so they do not affect the response.
- Leaving the motor pole in place matters: moving it means fighting the motor's braking, which needs bigger gains and costs phase margin (pole placement with −15, −18 has only 15°).

**Q: What is Bryson's rule?**
Normalise each variable by its largest acceptable value: Qii = 1/xi,max², R = 1/umax². Then a "full-size" error in any variable costs the same, so the weights mean something physical.

**Q: Why does LQR hit the torque limit?**
R was set from τmax = 0.2 N·m, so LQR is allowed to use up to that. The saturation block keeps the command physical, and the system stays stable.

**Q: What about the hanging equilibrium?**
Linearising about θ1 = 180° flips the sign of h and of the gravity term. Without the motor the eigenvalues are 0, 0, ±11.62j: on the imaginary axis, so hanging is stable but undamped (it swings forever without friction). With the motor they are 0, −73.1, −0.12 ± 10.85j: stable, and the swing slowly dies out. Upright is unstable either way (+11.62 without, +10.9 with the motor).

**Q: What are the gain and phase margins?**
Broken at the motor input: PM = 51° (PID), 59° (pole placement), 99° (LQR). The open loop is unstable, so the gain margin is a **lower** limit: the gain may drop by 8.7, 6.7 and 14.6 dB before the loop goes unstable, and it can be raised without limit.

**Q: Why does your LQR weight the pendulum speed?**
Without it the LQR went unstable when l1 was 20 % longer than in the CAD. Bryson's rule with a 200°/s limit on θ1' fixed that; now it is stable for all 36 perturbed plants.

**Q: What are the motor constants?**
From the GA25-370 datasheet: gear ratio 34 (printed), and R ≈ 8 Ω, Kt ≈ 0.54 N·m/A and Ke ≈ 0.46 V·s/rad at the output shaft, calculated from the stall current, stall torque and no-load speed. They are used in Milestone 2: the driver turns the torque command into a voltage, V = (R/Kt)·τ, and the motor's back-EMF brakes the arm with b_m = Kt·Ke/R = 0.031 N·m·s/rad.

**Q: Does the motor model change anything?**
Yes, a lot. The back-EMF moves an arm pole from 0 to −73.5. The pole-placement gain we had designed without the motor would be unstable on the real motor (poles at +21 ± 26j), and so would the old PID. That is why all three are designed on the model with the motor.

**Q: How do you show the controllers working?**
`demo_balance.m`: one section per controller. Each one runs the closed-loop model with the 3D CAD view (Multibody Explorer) in real time, then plots θ1, θ0 and τ.

**Q: Controllable / observable?**
Both ranks are 4, which is full. One torque can reach all four states, and the two encoders are enough to reconstruct them.

**Q: Why does the pendulum swing past zero before settling?**
To return the arm to θ0 = 0, the controller has to lean the pendulum toward the target first, so that gravity helps move the arm. This is typical of under-actuated balancing; a cart-pole does the same.

**Q: Why ode45 and such tight tolerances?**
So that any difference between models is physics, not numerical error.

**Q: What would you change for real hardware?**
- Weigh the parts.
- Measure the motor constants (R, Ke) and the friction.
- Filter or estimate the speeds.
- Run the controller at a fixed sample time.
- Test the swing-up (`Furuta_SwingUp.slx`) on the real rig, then add the Milestone 3 parts (Stateflow, dashboard, HIL).


---

## 15. Every variable in MATLAB

Every name you will see in the **Workspace** panel, in the code and in the block dialogs.

Units:
- angles in **rad** (the plots show degrees);
- speeds in **rad/s**;
- torque in **N·m**;
- lengths in **m**;
- masses in **kg**;
- inertias in **kg·m²**.

### 15.1 Workspace variables used by the Simulink models

`setup_workspace.m` creates these automatically when a model is opened. Every block reads its numbers from them.

| Variable | What it is | Value / size | Used by |
|---|---|---|---|
| `p` | structure with **all physical parameters** (see 15.2) | struct | every model and script |
| `c` | structure with **all controller designs** (see 15.3) | struct | closed-loop and swing-up models |
| `x0` | **initial state** [θ0; θ0'; θ1; θ1'] for the open- and closed-loop models | [0; 0; 10°; 0] | joint State Targets |
| `tau_in` | constant motor torque of the open-loop model | 0 N·m | *Motor torque tau* block |
| `ctrl` | which controller drives the motor: **1 = PID, 2 = pole placement, 3 = LQR** | 3 | *Controller select* switch |
| `x0_swing` | initial state of the swing-up model (hanging, 1° off the bottom) | [0; 0; 179°; 0] | swing-up plant joints |
| `sw` | swing-up settings, a copy of `c.swing` | struct | *Swing-up + LQR* block |

### 15.2 `p` – physical parameters (`params.m`)

| Field | Meaning | Value |
|---|---|---|
| `p.rho_arm` | arm density (PLA, solid print) | 1240 kg/m³ |
| `p.rho_pend` | pendulum rod density (aluminium) | 2700 kg/m³ |
| `p.arm.m` | arm mass (L1 link, includes the encoder body) | 0.1153 kg |
| `p.arm.com` | arm centre of mass, in the arm (L1) frame [x y z] | [0, 0.0073, −0.0514] m |
| `p.arm.I` | arm moments of inertia about its COM [Ixx Iyy Izz] | kg·m² |
| `p.arm.P` | arm products of inertia about its COM [Iyz Izx Ixy] | kg·m² |
| `p.pend.m` | pendulum mass (L2 link) | 0.01194 kg |
| `p.pend.com` | pendulum COM in its own frame (origin = pivot hole, y = along the rod) | [0, 0.0499, 0.0075] m |
| `p.pend.I`, `p.pend.P` | pendulum moments and products of inertia about its COM | kg·m² |
| `p.pivot` | pendulum pivot position in the arm frame | [0, 0.0165, −0.1018] m |
| `p.m1` | **m1**: pendulum mass (TA symbol) | 0.01194 kg |
| `p.l1` | **l1**: pivot → pendulum centre of mass | 0.0499 m |
| `p.J1` | **J1**: pendulum inertia about its COM, about the pivot-axis direction | 2.01e-5 kg·m² |
| `p.L0` | **L0**: motor axis → pendulum centre of mass, along the arm | 0.0943 m |
| `p.J0` | **J0**: arm inertia about the motor axis (parallel axis theorem) | 3.79e-4 kg·m² |
| `p.g` | gravity | 9.81 m/s² |
| `p.tau_max` | torque limit (about half the motor's rated 0.42 N·m); the saturation limit | 0.2 N·m |
| `p.I0` | **I0 = J0 + m1·L0²**: total inertia about the motor axis | 4.86e-4 kg·m² |
| `p.Jp` | **Jp = J1 + m1·l1²**: pendulum inertia about its pivot | 4.98e-5 kg·m² |
| `p.h` | **h = m1·L0·l1**: arm–pendulum coupling | 5.62e-5 kg·m² |
| `p.motor.N`, `p.motor.V` | gear ratio and supply voltage | 34, 12 V |
| `p.motor.R`, `p.motor.Kt`, `p.motor.Ke` | winding resistance, torque and back-EMF constants (output shaft) | 8 Ω, 0.54 N·m/A, 0.46 V·s/rad |
| `p.motor.b` | back-EMF braking b_m = Kt·Ke/R | 0.031 N·m·s/rad |
| `p.b0`, `p.b1` | viscous friction of the arm and pendulum joints (assumed) | 0, 0 |

Local variables inside `params.m`: `sa` = `p.rho_arm/1000` and `sp` = `p.rho_pend/1000`. These are the factors that scale the CAD export, which used 1000 kg/m³.

### 15.3 `c` – controller designs (`controllers.m`)

| Field | Meaning | Value |
|---|---|---|
| `c.req` | the requirements R1–R5: `Ts_max`, `zeta_min`, `PM_min`, `tau_max`, `arm_max` | 1 s, 0.7, 45°, 0.2 N·m, 30° |
| `c.pid.poles` | desired closed-loop poles of the pendulum loop | −10 ± 10j, −73.5 |
| `c.pid.Kp`, `c.pid.Ki`, `c.pid.Kd` | PID gains on θ1 | 0.6757, 8.7225, 0.0076 |
| `c.pp.poles` | desired closed-loop poles for pole placement | −5 ± 5j, −15, −73.5 |
| `c.pp.K` | pole-placement gain (1×4), τ = −K·x | [−0.198 −0.087 −0.989 −0.086] |
| `c.lqr.Q` | LQR state weights (4×4, Bryson's rule) | diag(14.6, 0, 32.8, 0.082) |
| `c.lqr.R` | LQR torque weight = 1/τmax² | 25 |
| `c.lqr.K` | LQR gain (1×4) | [−0.764 −0.242 −3.015 −0.263] |
| `c.lqr.poles` | closed-loop poles obtained with the LQR | −169, −20.6, −6.75 ± 3.92j |
| `c.swing.K` | gain used to catch the pendulum (= `c.lqr.K`) | 1×4 |
| `c.swing.Jp`, `c.swing.mgl` | Jp and m1·g·l1, used to compute the pendulum energy E | |
| `c.swing.kE` | energy-pumping gain | 10 |
| `c.swing.kd` | arm damping while swinging | 0.01 N·m·s |
| `c.swing.b_m` | motor back-EMF b_m, cancelled while swinging | 0.031 N·m·s |
| `c.swing.tau_swing` | torque limit while swinging | 0.015 N·m |
| `c.swing.catch_angle` | switch to LQR within this angle of upright | 20° |
| `c.swing.release_angle` | go back to swinging beyond this angle | 45° |

Local variables inside `controllers.m`:
- `A`, `B`: the linear model with the motor.
- `p_motor`: the motor's fast pole, −73.5, kept by the PID and pole-placement designs.
- `a43`, `b4`, `b2`: elements A(4,3), B(4) and B(2); `a2`, `a1`, `a0`: the coefficients of θ1/τ with the motor. All used by the PID design.
- `cp`: the coefficients of the desired polynomial [1 c2 c1 c0].
- `th0_max`, `th1_max`, `w1_max`: the Bryson limits, 15°, 10° and 200°/s.

### 15.4 Model variables (`linear_model.m`, `furuta_eom.m`)

| Name | Meaning |
|---|---|
| `x` | state vector [θ0; θ0'; θ1; θ1']: arm angle, arm speed, pendulum angle (0 = upright), pendulum speed |
| `tau` | motor torque on the arm |
| `A` (4×4), `B` (4×1) | linear model x' = A·x + B·τ |
| `C` (2×4), `D` (2×1) | outputs y = C·x = [θ0; θ1] (the two encoders), D = 0 |
| `Delta` | Δ = I0·Jp − h², the determinant of the 2×2 inertia matrix |
| `eq` | which equilibrium `linear_model` linearises about: `'up'` (default) or `'down'` (hanging) |
| `motor` | third input of `linear_model`: `true` adds the motor's back-EMF (A − B·b_m in the θ0' column); default `false` |
| `mgl` | m1·g·l1 |
| `a23`, `a43`, `b2`, `b4` | the non-trivial entries of A and B. Upright: −15.61, 134.95, 2368.7, −2672.0. Hanging: a43 and b4 change sign. |
| `th0d`, `th1`, `th1d` | θ0', θ1, θ1' unpacked from `x` |
| `s`, `c` | sin θ1 and cos θ1. Inside `furuta_eom.m`, `c` is a local number, not the controller structure. |
| `M` | 2×2 mass matrix [I0 + Jp·sin²θ1, h·cosθ1; h·cosθ1, Jp] |
| `rhs` | right-hand side: torque, centrifugal/Coriolis and gravity terms |
| `acc` | [θ0''; θ1''] = M \ rhs |
| `dx` | derivative of the state [θ0'; θ0''; θ1'; θ1''], which `ode45` integrates |

### 15.5 Swing-up controller (`swingup_controller.m`)

| Name | Meaning |
|---|---|
| `balancing` | *persistent* mode flag: false = swinging, true = LQR is holding the pendulum. It keeps its value between calls. |
| `th0_ref` | *persistent* arm angle where the catch happened; the LQR holds the arm there |
| `th0`, `th0d`, `th1`, `th1d` | the state, with θ1 wrapped to [−π, π) so one full turn counts as 0 |
| `E` | pendulum energy ½·Jp·θ1'² + m1·g·l1·(cos θ1 − 1): 0 at upright rest, −2·m1·g·l1 hanging |
| `tau` | torque command (with the back-EMF compensation while swinging), then limited by *Torque limit* |
| `wrap(a)` | helper function that maps any angle to [−π, π) |

### 15.6 Script variables (`M1_model.m`)

| Name | Meaning |
|---|---|
| `open_loop_poles` | eig(A) = 0, 0, ±11.62 rad/s |
| `x0` | initial state of the current test (Test 1: 30° from hanging, Test 2: 2° from upright) |
| `t` | time vector of the test, 401 points |
| `x_sim` | Simscape result, resampled at `t` (401×4) |
| `x_eom` | result of `ode45` on `furuta_eom.m` (401×4) |
| `x_lin` | result of the linear model, from `initial(ss(A,B,eye(4),0), x0, t)` |
| `f` | handle of the current figure |
| inside `run_open_loop` | `in` (Simulink.SimulationInput: the run settings), `out` (simulation output), `ts`/`iu` (unique time points), `opts` (ode45 tolerances), `tEnd` (test length) |

### 15.7 Script variables (`M2_control.m`)

| Name | Meaning |
|---|---|
| `A`, `B`, `C`, `D` | upright linear model with the motor |
| `Ad`, `Bd` | hanging linear model with the motor, `linear_model(p, 'down', true)` |
| `poles_upright`, `poles_hanging` | eig(A) = 0, −73.5, −10.7, +10.9 and eig(Ad) = 0, −73.1, −0.12 ± 10.85j |
| `rank_controllability`, `rank_observability` | rank of ctrb(A,B) and obsv(A,C): both 4 = full |
| `names` | {'PID', 'Pole placement', 'LQR'}, used for the legends and the table rows |
| `s`, `G1`, `L` | Laplace variable, θ1/τ transfer function, and the three loop transfer functions |
| `m` | output of `allmargin` for one loop |
| `GainReduction_dB`, `PhaseMargin_deg`, `DelayMargin_ms`, `ClosedLoopStable` | the margins of each loop |
| `margins` | the 3×4 table of margins |
| `J_tap`, `dq` | tap impulse (1e-4 N·m·s) and the speed jump [Δθ0'; Δθ1'] it causes |
| `tests` | names and initial states of test A (10° release) and test B (tap) |
| `res(i,k)` | time `t`, state `x`, motor torque `u` and voltage `V` of test i with controller k (k = `ctrl` = 1 PID, 2 PP, 3 LQR) |
| `files`, `col` | figure file names and line colours |
| `resultsA`, `resultsB` | metric tables of tests A and B (also the CSV files) |
| `zeta` | smallest damping ratio of each closed loop |
| `R1_settling` … `R5_arm`, `requirements` | pass/fail of every requirement, and their table |
| `km`, `kl`, `kJ`, `q`, `Aq`, `Bq`, `a0`, `cp`, `w` | robustness sweep: scale factors of m1, l1, J0, the perturbed plant and its closed-loop poles |
| `worst`, `nStable`, `robustness` | worst pole real part and number of stable plants of each controller, and their table |
| `i`, `k`, `a`, `b`, `d` | loop counters |

Local functions: `save_figure` (saves a figure without its toolbar), `run_closed_loop` (one Simscape run), `metrics` (the section 4.7 metrics of one run) and `perturb` (a plant with model errors).

### 15.8 Signals logged by the Simulink models

Each `sim` call returns everything in one object, `out`.

| Name | Meaning |
|---|---|
| `out.tout` | simulation time steps (ode45 picks them, so the spacing varies) |
| `out.x` | the state x at each time step, from the *log x* block (N×4) |
| `out.u` | the motor shaft torque, from the *log u* block |
| `out.V` | the motor voltage, from the *log V* block |

### 15.9 Names inside the block dialogs

| Written in a block | Block |
|---|---|
| `x0(1)`, `x0(2)` / `x0(3)`, `x0(4)` | State Targets of the arm / pendulum joint (`x0_swing(…)` in the swing-up model) |
| `p.arm.m`, `p.arm.com`, `p.arm.I`, `p.arm.P` | Inertia of *Arm L1 (CAD)* |
| `p.pend.*` | Inertia of *Pendulum L2 (CAD)* |
| `p.pivot` | translation of *To pendulum pivot* |
| `[0 0 −p.g]` | gravity in *Mechanism Configuration* |
| `p.tau_max` | limits of *Torque limit* |
| `p.motor.R/p.motor.Kt`, `p.motor.V`, `p.motor.Ke`, `1/p.motor.R`, `p.motor.Kt` | gains and limit inside *DC motor GA25-370* |
| `c.pid.Kp`, `c.pid.Ki`, `c.pid.Kd` | gains inside *PID on theta1* |
| `−c.pp.K`, `−c.lqr.K`, `ctrl`, `tau_in` | *Pole placement −Kpp\*x*, *LQR −Klqr\*x*, *ctrl* constant, *Motor torque tau* constant |
| `sw` | parameter of the *Swing-up + LQR* MATLAB Function block |

---

## 16. References

**Course material**
- [1] MCT411 / MCT413s / MCT414, *Furuta Pendulum – Major Task Project Description*, Mechatronics Engineering Department, Faculty of Engineering, Ain Shams University, Fall 2026.
- [2] MCT414 Modern Control, *Sheet 2, Question 4* (TA tutorial slides): Lagrange derivation and state-space model of the Furuta pendulum, Ain Shams University, Fall 2026. Our state order, sign conventions and model structure follow it. Our a23 and a43 are corrected (section 6.1).

**Theory**

- [3] A. E. Bryson and Y.-C. Ho, *Applied Optimal Control*, Hemisphere, 1975. Source of Bryson's rule for the LQR weights (section 9.4).
- [4] K. Ogata, *Modern Control Engineering*, 5th ed., Prentice Hall, 2010. Covers state space, controllability, observability and pole placement.
- [5] G. F. Franklin, J. D. Powell and A. Emami-Naeini, *Feedback Control of Dynamic Systems*, 8th ed., Pearson, 2019. Covers PID design, stability margins and LQR.
- [6] B. S. Cazzolato and Z. Prime, "On the Dynamics of the Furuta Pendulum," *Journal of Control Science and Engineering*, vol. 2011, Article ID 528341, 2011. The full nonlinear Furuta model with general link inertias; our thin-rod equations (section 5) are a special case of it.
- [7] K. J. Åström and K. Furuta, "Swinging up a pendulum by energy control," *Automatica*, vol. 36, no. 2, pp. 287–295, 2000. Source of the energy-based swing-up law (section 9.6).

**Hardware and software**

- [8] *GA25-370 (25GA370) 12 V 250 RPM DC Geared Motor – Technical Datasheet*. Source of the torque limit, gear ratio and motor model (section 4, Part 3).
- [9] The MathWorks, *MATLAB, Simulink, Simscape Multibody and Control System Toolbox documentation*, R2025b. We used the blocks and the functions `place`, `lqr`, `allmargin`, `damp`, `ctrb`, `obsv` and `smimport`.
- [10] ROS, *SolidWorks to URDF Exporter* (sw_urdf_exporter). Used to export our CAD to `body.urdf`, which we corrected (section 3).

*Add any of the reference videos from section 9 of the project description that the team used.*

