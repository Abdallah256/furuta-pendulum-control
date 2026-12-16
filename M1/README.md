# M1: Modelling

Run `M1_model.m` from this folder. It loads `params.m`, derives the nonlinear equations (`furuta_eom.m`),
linearises them about the upright point (`linear_model.m`), builds the Simulink models (`tools/make_models.m`)
and compares the nonlinear, linear and Simscape (CAD/URDF in `cad/`) open-loop responses. Figures go to `figures/`.
