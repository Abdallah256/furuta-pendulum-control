# Furuta pendulum – Milestone 1 & 2 (MATLAB / Simulink / Simscape)

Run `run_all` in MATLAB (R2025b; needs Control System, Symbolic Math, Simulink,
Simscape Multibody, Robust Control). Everything is regenerated, including the two
`.slx` models and all figures in `figures/`.

**`furuta_params.m` holds placeholder parameters – replace them with the
identified values of the real rig, then run `run_all` again.** Controller gains
are recomputed (pole placement, LQR) but the PID gains in `furuta_controllers.m`
are hand-tuned numbers and must be re-tuned if the parameters change a lot.

## Model

State `x = [θ0, θ0', θ1, θ1']`, input `u = τ`, output `y = [θ0, θ1]`, θ1 = 0 upright
(TA Sheet 2 – Q4 model):

    I0·θ0'' + m1·L0·l1·θ1'' = τ
    m1·L0·l1·θ0'' + (J1 + m1·l1²)·θ1'' − m1·g·l1·θ1 = 0

`I0 = J0 + m1·L0²` is the total inertia about the motor axis. With
`Δ = I0·(J1 + m1·l1²) − (m1·L0·l1)²`:

    a23 = −m1²·g·L0·l1² / Δ      a43 = I0·m1·g·l1 / Δ
    b2  = (J1 + m1·l1²) / Δ      b4  = −m1·L0·l1 / Δ

(The a23 and a43 printed on the TA slide do not follow from the slide's own
equations of motion; `M1_derive_model.m` proves the expressions above.)

## Files

| File | Purpose |
|---|---|
| `furuta_params.m` | physical parameters (single source of truth) |
| `furuta_nonlinear.m` | nonlinear Euler-Lagrange equations of motion |
| `furuta_linear.m` | linearised A, B, C, D (upright = TA model, or hanging) |
| `furuta_controllers.m` | PID, pole-placement and LQR gains |
| `furuta_sim_closed_loop.m`, `furuta_metrics.m` | nonlinear closed-loop simulation and performance metrics |
| `build_furuta_models.m`, `furuta_init.m` | generate / initialise the Simulink models |
| **Milestone 1** | |
| `M1_derive_model.m` | symbolic Lagrange derivation, linearisation, checks |
| `M1_open_loop_validation.m` | Simscape vs equations vs linear model, open loop |
| `Furuta_M1_OpenLoop.slx` | the three plants side by side |
| **Milestone 2** | |
| `M2_stability_analysis.m` | equilibria, eigenvalues, controllability, observability |
| `M2_controller_design.m` | the three designs, closed-loop poles, margins |
| `M2_simulation_compare.m` | tests, metric tables (CSV), robustness |
| `M2_simulink_validation.m` | the three controllers on the Simscape plant |
| `Furuta_M2_ClosedLoop.slx` | closed loop, `ctrlSel` = 1 PID, 2 pole placement, 3 LQR |
