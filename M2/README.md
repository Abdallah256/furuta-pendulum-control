# Furuta pendulum – Milestones 1 & 2 (V2: CAD-based)

This is V1.5 with the plant taken from our CAD, `body.urdf` from the SolidWorks export.
Open MATLAB in this folder. Run **`M1_model.m`**, then **`M2_control.m`**, one section at a time (Ctrl+Enter).
To show the 3D CAD model balancing with each controller, run **`demo_balance.m`** one section at a time: section 1 = PID, 2 = pole placement, 3 = LQR.

**For the presentation:** `PRESENTATION_GUIDE.html` (or `.pdf`) walks through every MATLAB, Simulink and Simscape screen, with screenshots and what to say. `EXPLANATION.html` (or `.pdf`) has the full theory and a reference of every variable. `HOW_TO_BUILD_M1_M2.html` (or `.pdf`) is a step-by-step tutorial that rebuilds everything from an empty folder, assuming no MATLAB knowledge.

## The CAD export (body.urdf): what was wrong and what we fixed

The export log says *"Creating joint from parent base_link to child L1 failed"*, and the same for L2. Because of that:

1. **Both joints were `fixed` with axis `0 0 0`.** The robot could not move.
   - Fixed: they are now continuous joints. `theta0` turns about the motor shaft and `theta1` about the pendulum pivot.
2. **The pendulum (L2) was attached to the base instead of to the arm.**
   - Fixed: the tree is now base → arm → pendulum.
3. **The pendulum joint had no real location.**
   - Fixed: we found the 6 mm pivot hole in the pendulum mesh. It lies on the arm's long axis, 101.8 mm from the motor shaft, so the joint is placed there.
   - The joint's zero is set so that θ1 = 0 is upright, as in the TA model.
4. **No material was assigned in the CAD.** Every part had a density of about 1000 kg/m³.
   - Fixed: the arm is 3D printed in PLA (1240 kg/m³) and the pendulum rod is aluminium (2700 kg/m³). `params.m` and `cad/furuta.urdf` scale the export's masses and inertias by 1.24 and 2.70.
   - This assumes a solid print, and the encoder on the arm is not PLA. Weighing the parts and setting `p.rho_arm` / `p.rho_pend` makes it exact.
5. The motor gearbox inertia is not in the CAD, and the coupler is drawn as part of the base.
   - Small effect. The robustness check covers up to 3× the arm inertia.

The corrected file is `cad/furuta.urdf`. MATLAB's `importrobot` and `smimport` both load it as a 2-joint chain.

## Parameters from the CAD (params.m)

| Symbol | Value | How it is obtained from the URDF |
|---|---|---|
| ρ arm / rod | 1240 / 2700 kg/m³ | PLA arm (×1.24), aluminium rod (×2.70) |
| m1 | 11.9 g | pendulum mass |
| l1 | 49.9 mm | pivot hole → pendulum centre of mass |
| J1 | 2.01e-5 kg·m² | pendulum inertia about its centre of mass, about the pivot axis |
| L0 | 94.3 mm | motor axis → pendulum centre of mass, along the arm |
| J0 | 3.79e-4 kg·m² | arm inertia about the motor axis: Iyy + m·d² (parallel axis theorem) |
| τmax | 0.2 N·m | our safe limit: about half the GA25-370 250 rpm motor's rated 0.42 N·m (stall 0.74–0.88 N·m) |
| N, R, Kt, Ke | 34, 8 Ω, 0.54 N·m/A, 0.46 V·s/rad | GA25-370 datasheet (`p.motor`): N is printed; R, Kt, Ke are calculated from the stall current, stall torque and no-load speed |
| b_m = Kt·Ke/R | 0.031 N·m·s/rad | the motor's back-EMF braking on the arm (Milestone 2 and swing-up) |
| b0, b1 | 0 | joint friction, assumed (ball bearings); to be measured on the prototype |

## Files (in the order you explain them)

| File | What it is |
|---|---|
| `cad/furuta.urdf`, `cad/meshes/` | the corrected CAD model |
| `params.m` | the URDF numbers, then the TA parameters computed from them |
| `linear_model.m` | the TA's state-space model (A, B, C, D); `linear_model(p, eq, true)` adds the motor |
| `furuta_eom.m` | the full nonlinear equations from Lagrange |
| `Furuta_OpenLoop.slx` | the Simscape plant, built from the CAD meshes, inertias and joint frames |
| `M1_model.m` | **Milestone 1:** eigenvalues, and Simscape vs equations vs linear model |
| `controllers.m` | the PID, pole-placement and LQR designs |
| `Furuta_ClosedLoop.slx` | controllers → torque limit → **DC motor** → Simscape plant; `ctrl` = 1 PID, 2 pole placement, 3 LQR |
| `demo_balance.m` | **live demo:** one section per controller, 3D view in real time, then a plot |
| `M2_control.m` | **Milestone 2:** stability, controllability, poles, the three simulations and the results table |
| `setup_workspace.m` | sets the variables the models need; it runs automatically when a model is opened |
| `swingup_controller.m` | swing-up by energy pumping, then catch with LQR |
| `Furuta_SwingUp.slx` | starts **hanging**, swings up, and balances at the top (press Run to see it in 3D) |
| `tools/make_models.m` | rebuilds the .slx files, including their comment notes (not for the presentation) |
| `CHANGELOG.md` | dated history of the versions |

## Swing-up demo (Furuta_SwingUp.slx)

The test starts with the pendulum **hanging** at 179°. It is 1° off the bottom, because at exactly 180° with no speed there is no swing to pump.

**Swing-up (energy pumping)**
- The pendulum energy is E = ½·Jp·θ1'² + m1·g·l1·(cos θ1 − 1). It is 0 at rest upright, and −2·m1·g·l1 at rest hanging.
- The equations of motion give dE/dt ≈ −h·cos θ1·θ1'·θ0''.
- So the controller pushes the arm with **τ = kE·E·θ1'·cos θ1**. Then dE/dt ≈ −kE·E·(…)², which is positive while E < 0.
- Every swing therefore adds energy, until E = 0: the pendulum just reaches the top.
- A small arm-damping term −kd·θ0' stops the arm from spinning up.
- The torque is limited to 0.015 N·m, so the pumping is gentle and visible.
- The motor's back-EMF would brake the arm and stop the pumping, so while swinging the controller adds +b_m·θ0' to cancel it.

**Catch (LQR)**
- Within 20° of upright, the controller switches to the **Milestone 2 LQR**.
- It holds the arm at the angle where it caught the pendulum.
- If the pendulum ever falls past 45°, it goes back to swinging.

**The controller block**
- It is a **MATLAB Function block** that runs every **1 ms (1 kHz)**, like a microcontroller.
- Its code is `swingup_controller.m`, and its gains are `c.swing` in `controllers.m`, section 4.

**Result on the motor + CAD Simscape plant**
- **Three swings, upright for good after 1.8 s** (caught at 360°, also upright).
- The arm swings within a range of 143°; the motor needs at most 3 V.
- The final angle is −0.045°, the same CAD balance point as before.

![Swing-up](figures/swingup.png)

## Model (TA Sheet 2, Q4)

State `x = [θ0, θ0', θ1, θ1']`. Input `τ`. θ1 = 0 means upright.

    I0·θ0'' + h·θ1''               = τ          I0 = J0 + m1·L0²
    h·θ0''  + Jp·θ1'' − m1·g·l1·θ1 = 0          Jp = J1 + m1·l1²,  h = m1·L0·l1

With Δ = I0·Jp − h²:

    a23 = −h·m1·g·l1/Δ    a43 = I0·m1·g·l1/Δ    b2 = Jp/Δ    b4 = −h/Δ

The b2 and b4 on the slide are correct. The slide's a23 and a43 do not follow from its own equations.

**Motor (Milestone 2):** the driver sends V = (R/Kt)·τ_cmd and the motor gives τ = τ_cmd − b_m·θ0'. In the linear model this only changes the θ0' column of A: A − B·b_m·[0 1 0 0].

## The story for the TA

**Milestone 1**

1. The open-loop poles are 0, 0 and ±11.6 rad/s, so the upright position is unstable.
2. Test 1 (30° swing about the hanging position): Simscape and our equations agree to 2.4e-3 rad (0.14°) over 4 s.
   - Simscape uses the real 3D CAD bodies. The equations treat the pendulum as a thin rod.
   - The remaining difference comes from the CAD pendulum's centre of mass being 0.04 mm off its centre line, plus its small product-of-inertia terms.
   - When we give Simscape an ideal thin rod, the two agree to 8e-6 rad, so the equations and the frames are correct.
3. Test 2 (falling from 2°): the linear model matches while the angle is small, then drifts away. This shows the linearisation is valid near upright.

**Milestone 2** (plant = GA25-370 motor + pendulum)

1. **Equilibria:** upright poles 0, −73.5, −10.7, +10.9 (unstable); hanging poles 0, −73.1, −0.12 ± 10.85j (stable). The −73.5 pole is the arm speed, braked by the motor's back-EMF. The plant is controllable (rank 4) and observable (rank 4).
2. **Requirements** (`c.req`): settling < 1 s, ζ ≥ 0.7, phase margin ≥ 45°, |τ| ≤ 0.2 N·m, arm within ±30° and back to 0.
3. **PID** on θ1 only: poles −10±10j (faster than the 10.9 rad/s instability) and −73.5 (the motor's pole, left in place), solved by hand. Kp = 0.676, Ki = 8.72, Kd = 0.0076.
4. **Pole placement** with `place()`: poles −5±5j, −15 and −73.5. K = [−0.198 −0.087 −0.989 −0.086].
5. **LQR** with Bryson's rule (arm 15°, pendulum 10°, pendulum speed 200°/s, torque 0.2 N·m): K = [−0.764 −0.242 −3.015 −0.263].
6. **Why the motor matters:** a pole-placement gain designed without it would be unstable on the real motor (poles at +21 ± 26j).
7. **Margins** (loop broken at the motor input): PM 51° / 59° / 99°; the gain may drop 8.7 / 6.7 / 14.6 dB.
8. **Two tests** on the motor + CAD Simscape plant with |τ_cmd| ≤ 0.2 N·m: A) released 10° from upright, B) a tap on the pendulum (impulse 1e-4 N·m·s). All the project's section 4.7 metrics are in `figures/M2_results*.csv`.

| Test A | Settling (s) | Overshoot | Max arm (°) | Final arm (°) | IAE | Peak / RMS τ (N·m) | Peak V |
|---|---|---|---|---|---|---|---|
| PID | 0.35 | 25 % | 66.5 | 66.5 (turning) | 0.016 | 0.118 / 0.006 | 1.7 |
| Pole placement | 0.82 | 45 % | 16.5 | 0.2 | 0.026 | 0.173 / 0.008 | 2.6 |
| LQR | 0.72 | 49 % | 15.5 | 0.2 | 0.022 | 0.200 / 0.011 | 3.0 |

9. **Requirements check:** pole placement and LQR pass all five; the PID fails only the arm requirement.
10. **Robustness** (m1, l1 ±20 %, J0 0.8–3×, 36 plants): all three controllers stable for all 36; LQR has the most margin.

The final arm angle is not exactly 0 for the same reason as Test 1. The CAD pendulum's centre of mass is slightly off its centre line, so its balance point is about 0.04° from the geometric vertical.

**Conclusion:**
- PID balances the pendulum but cannot see the arm, so the arm keeps turning.
- Pole placement and LQR control both angles; LQR has the best margins and robustness, so it is the one for the hardware.
- The motor is far from its limits: at most 3 V of 12 V and 51 rpm of 250 rpm.

## Version history

`CHANGELOG.md` lists every version (V1, V1.5, V2 and its updates) with its date and what changed.

## References

The full list (course material, textbooks, papers, datasheet, software) is in `EXPLANATION`, section 16.
