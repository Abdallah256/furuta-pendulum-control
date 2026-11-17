# Furuta pendulum – Milestones 1 & 2 (simple version, V1.5)

Open MATLAB in this folder and run **`M1_model.m`**, then **`M2_control.m`**, one section at a time (Ctrl+Enter).

## Files (in the order you explain them)

| File | What it is |
|---|---|
| `params.m` | Physical parameters. **These are placeholders. Replace them with the real rig values.** |
| `linear_model.m` | The TA's state-space model (A, B, C, D). |
| `furuta_eom.m` | The full nonlinear equations from Lagrange. |
| `Furuta_OpenLoop.slx` | The Simscape plant (arm, pendulum, two joints) driven by the motor torque. |
| `M1_model.m` | **Milestone 1:** eigenvalues, and Simscape vs equations vs linear model. |
| `controllers.m` | Design of the PID, pole-placement and LQR controllers. |
| `Furuta_ClosedLoop.slx` | The Simscape plant plus the controllers. `ctrl` = 1 runs the PID, `ctrl` = 2 runs `u = -K*x`. |
| `M2_control.m` | **Milestone 2:** stability, controllability, poles, the three simulations and a results table. |
| `setup_workspace.m` | Sets the variables the .slx models need. It runs automatically when a model is opened. |
| `tools/make_models.m` | Rebuilds the .slx files. You don't need to present it. |

## Model (TA Sheet 2, Q4)

State `x = [θ0, θ0', θ1, θ1']`. Input `τ`. θ1 = 0 means the pendulum is upright.

    I0·θ0'' + h·θ1''             = τ          I0 = J0 + m1·L0²
    h·θ0''  + Jp·θ1'' − m1·g·l1·θ1 = 0          Jp = J1 + m1·l1²,  h = m1·L0·l1

Solve the 2×2 system for θ0'' and θ1''. With Δ = I0·Jp − h²:

    a23 = −h·m1·g·l1/Δ    a43 = I0·m1·g·l1/Δ    b2 = Jp/Δ    b4 = −h/Δ

The b2 and b4 on the TA slide are correct. The a23 and a43 on the slide do not follow from the slide's own equations, so we use the values above.

## The story for the TA

**Milestone 1**
1. The open-loop poles are 0, 0 and ±11.4 rad/s. The pole at +11.4 means the upright position is unstable.
2. Test 1 (free swing about the hanging position): the Simscape model and our equations agree to about 1e-5 rad. This shows the equations are correct.
3. Test 2 (pendulum falls from 2°): the linear model matches the nonlinear model while the angle is small, then drifts away. This shows the linearisation is valid near upright.

**Milestone 2**
1. The system is unstable, but controllable (rank 4) and observable (rank 4).
2. **PID** acts on θ1 only. The pendulum row is `θ1'' = a43·θ1 + b4·τ`. With PID the closed loop is a 3rd-order polynomial. We chose poles −8±8j and −10, and solved for Kp, Ki and Kd by hand.
3. **Pole placement** uses all 4 states, `u = −Kx`, `place()`. The dominant poles −5±5j give ζ = 0.707 and Ts ≈ 0.8 s. The poles at −15 and −18 are fast so they don't affect the response.
4. **LQR** uses Bryson's rule: weight = 1/(largest allowed value)². The limits are arm 15°, pendulum 10° and torque 0.2 N·m.
5. Test: the pendulum is released 10° from upright on the Simscape model, with the torque limited to 0.2 N·m.

| | Settling (s) | Pendulum swings past 0 (°) | Max arm (°) | Final arm (°) | Peak τ (N·m) |
|---|---|---|---|---|---|
| PID | 0.57 | 3.4 | 30.4 | 30.4 (still drifting) | 0.07 |
| Pole placement | 0.92 | 6.1 | 18.4 | 0 | 0.16 |
| LQR | 0.88 | 7.0 | 16.9 | 0 | 0.20 (hits the limit briefly) |

**Conclusion:**
- PID balances the pendulum fastest, but it cannot see the arm, so the arm drifts away.
- State feedback (pole placement and LQR) controls the arm and the pendulum together.
- LQR picks the gains from physical limits instead of guessed poles.
