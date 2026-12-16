# M2: Balance control

Run `M2_control.m` from this folder. It designs the three balance controllers in `controllers.m`
(PID on θ1, pole placement, LQR), simulates them on the nonlinear model (`Furuta_ClosedLoop.slx`),
checks the requirements, and runs the robustness sweep. `demo_balance.m` shows one quick balance run.
M1 files are included so this folder runs on its own.
