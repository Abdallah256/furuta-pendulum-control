%% M1_derive_model  -  Euler-Lagrange derivation and linearisation (symbolic)
%  Milestone 1, Section 4.1 of the project description.
%
%  1. Builds the Lagrangian of the Furuta pendulum from the kinematics.
%  2. Derives the nonlinear equations of motion.
%  3. Linearises about the upright equilibrium and shows that the result
%     is the TA's Sheet 2 - Q4 model.
%  4. Solves for the A and B entries (a23, a43, b2, b4) symbolically.
%  5. Cross-checks the hand-coded furuta_nonlinear.m / furuta_linear.m
%     against the symbolic result.
%
%  Requires Symbolic Math Toolbox.

clear;

%% 1. Symbols and kinematics ------------------------------------------------
syms th0 th1 th0d th1d th0dd th1dd tau real
syms J0 J1 m1 L0 l1 g b0 b1 positive

% Arm tip (pendulum pivot) in the world frame, arm rotates about z:
r_vec = [cos(th0); sin(th0); 0];      % radial unit vector (along the arm)
t_vec = [-sin(th0); cos(th0); 0];     % tangential unit vector
z_vec = [0; 0; 1];

% Pendulum centre of mass. theta1 = 0 is upright; positive theta1 leans the
% pendulum in the direction of positive arm motion (TA convention).
rc = L0*r_vec + l1*(sin(th1)*t_vec + cos(th1)*z_vec);

q  = [th0; th1];   qd = [th0d; th1d];   qdd = [th0dd; th1dd];
vc = jacobian(rc, q)*qd;              % velocity of the pendulum COM

%% 2. Energies --------------------------------------------------------------
% Arm: pure rotation about the motor axis.
T_arm = 1/2*J0*th0d^2;
% Pendulum: translation of the COM + rotation about the COM. The pendulum is
% a slender rod: inertia J1 about any axis through the COM perpendicular to
% the rod, ~0 about the rod axis. Its angular velocity perpendicular to the
% rod has components th1d and th0d*sin(th1).
T_pend = 1/2*m1*(vc.'*vc) + 1/2*J1*(th1d^2 + (th0d*sin(th1))^2);
T = simplify(T_arm + T_pend);
V = m1*g*l1*cos(th1);                 % arm has zero potential energy
Lag = T - V;

%% 3. Euler-Lagrange equations ---------------------------------------------
% d/dt(dL/dqd) - dL/dq = Q,  Q = [tau - b0*th0d ; -b1*th1d]
dLdqd = jacobian(Lag, qd).';
ddt   = jacobian(dLdqd, q)*qd + jacobian(dLdqd, qd)*qdd;
dLdq  = jacobian(Lag, q).';
Q     = [tau - b0*th0d; -b1*th1d];
EOM   = simplify(ddt - dLdq - Q);     % EOM == 0

disp('Nonlinear equations of motion (each expression = 0):');
pretty(collect(EOM(1), [th0dd th1dd]));
pretty(collect(EOM(2), [th0dd th1dd]));

% Mass-matrix form  M(q)*qdd = f(q,qd,tau)
Mq = simplify(jacobian(EOM, qdd));
fq = simplify(-(EOM - Mq*qdd));

%% 4. Linearisation about the upright equilibrium ---------------------------
x    = [th0; th0d; th1; th1d];
fsym = [th0d; [1 0]*(Mq\fq); th1d; [0 1]*(Mq\fq)];
eqUp = {[th0 th0d th1 th1d tau], [0 0 0 0 0]};
A_sym = simplify(subs(jacobian(fsym, x),   eqUp{:}));
B_sym = simplify(subs(jacobian(fsym, tau), eqUp{:}));

% Same thing written with the TA symbols  I0 = J0 + m1*L0^2 (total inertia
% about the motor axis) and no friction:
syms I0 positive
A_TA = simplify(subs(A_sym, [J0 b0 b1], [I0 - m1*L0^2, 0, 0]));
B_TA = simplify(subs(B_sym, [J0 b0 b1], [I0 - m1*L0^2, 0, 0]));
Delta = I0*(J1 + m1*l1^2) - (m1*L0*l1)^2;

fprintf('\nLinearised model about upright, TA notation (I0 = J0 + m1*L0^2):\n');
fprintf('  Delta = I0*J1 + I0*m1*l1^2 - (m1*L0*l1)^2\n');
fprintf('  a23 = (%s) / Delta\n', char(simplify(A_TA(2,3)*Delta)));
fprintf('  a43 = (%s) / Delta\n', char(simplify(A_TA(4,3)*Delta)));
fprintf('  b2  = (%s) / Delta\n', char(simplify(B_TA(2)*Delta)));
fprintf('  b4  = (%s) / Delta\n', char(simplify(B_TA(4)*Delta)));

% Check against the TA's two linear equations of motion:
%   I0*th0dd + m1*L0*l1*th1dd = tau
%   m1*L0*l1*th0dd + (J1 + m1*l1^2)*th1dd - m1*g*l1*th1 = 0
solTA = solve([I0*th0dd + m1*L0*l1*th1dd == tau, ...
               m1*L0*l1*th0dd + (J1 + m1*l1^2)*th1dd - m1*g*l1*th1 == 0], ...
               [th0dd th1dd]);
chk = simplify([solTA.th0dd - (A_TA(2,3)*th1 + B_TA(2)*tau);
                solTA.th1dd - (A_TA(4,3)*th1 + B_TA(4)*tau)]);
assert(all(chk == 0), 'Linearisation does not match the TA equations of motion');
fprintf('\nCHECK 1 passed: linearised Lagrange model == TA equations of motion.\n');

% The a23 / a43 expressions printed on the TA slide:
a23_slide = -m1*g*l1*(J1 + m1*l1^2)/Delta;
a43_slide =  m1*g*l1*m1*L0*l1/Delta;
fprintf(['\nNOTE: solving the TA equations of motion gives\n' ...
         '   a23 = -m1^2*g*L0*l1^2/Delta ,  a43 = I0*m1*g*l1/Delta\n' ...
         'The slide prints a23 = -m1*g*l1*(J1+m1*l1^2)/Delta and\n' ...
         'a43 = m1*g*l1*m1*L0*l1/Delta, which do NOT satisfy those equations\n' ...
         '(slide a23 correct? %d, slide a43 correct? %d).  b2 and b4 on the slide are correct.\n'], ...
         isAlways(a23_slide == A_TA(2,3), 'Unknown', 'false'), ...
         isAlways(a43_slide == A_TA(4,3), 'Unknown', 'false'));

%% 5. Cross-check the hand-coded numeric functions --------------------------
p = furuta_params();
symList = [J0 J1 m1 L0 l1 g b0 b1];
numList = [p.J0 p.J1 p.m1 p.L0 p.l1 p.g p.b0 p.b1];

f_num = matlabFunction(subs(fsym, symList, numList), 'Vars', {x, tau});
rng(1); maxErr = 0;
for k = 1:200
    xk = [2*pi*randn; 5*randn; 2*pi*randn; 10*randn];  uk = 0.5*randn;
    maxErr = max(maxErr, norm(f_num(xk, uk) - furuta_nonlinear(xk, uk, p), inf));
end
fprintf('\nCHECK 2: max |symbolic - furuta_nonlinear.m| over 200 random states = %.2e\n', maxErr);
assert(maxErr < 1e-8);

[A, B] = furuta_linear(p, 'up');
errA = norm(double(subs(A_sym, symList, numList)) - A, inf);
errB = norm(double(subs(B_sym, symList, numList)) - B, inf);
fprintf('CHECK 3: upright  |A_sym - A| = %.2e, |B_sym - B| = %.2e\n', errA, errB);
assert(errA < 1e-9 && errB < 1e-9);

% Downward equilibrium (theta1 = pi)
eqDn = {[th0 th0d th1 th1d tau], [0 0 sym(pi) 0 0]};
Ad_sym = subs(jacobian(fsym, x), eqDn{:});  Bd_sym = subs(jacobian(fsym, tau), eqDn{:});
[Ad, Bd] = furuta_linear(p, 'down');
errA = norm(double(subs(Ad_sym, symList, numList)) - Ad, inf);
errB = norm(double(subs(Bd_sym, symList, numList)) - Bd, inf);
fprintf('CHECK 4: downward |A_sym - A| = %.2e, |B_sym - B| = %.2e\n', errA, errB);
assert(errA < 1e-9 && errB < 1e-9);

fprintf('\nNumeric upright model (TA state order [th0 th0d th1 th1d]):\n');
disp(A); disp(B);
