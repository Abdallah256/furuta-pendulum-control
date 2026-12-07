function dx = furuta_eom(x, tau, p)
%FURUTA_EOM  Full nonlinear equations of motion (Lagrange), with viscous bearing friction.
%
%   x = [theta0; theta0_dot; theta1; theta1_dot],  theta1 = 0 upright
%
%   [I0 + Ja*sin^2(th1)   h*cos(th1)] [th0'']   [tau + h*sin(th1)*th1'^2 - 2*Ja*sin*cos*th0'*th1' - b0*th0']
%   [h*cos(th1)           Jp        ] [th1''] = [Ja*sin*cos*th0'^2 + m1*g*l1*sin(th1) - b1*th1'          ]
%
%   Ja = Jp for a thin straight rod; for our bent Allen key see params.m.
%   For small th1 (sin = th1, cos = 1, squared speeds = 0) this becomes the TA model.

th0d = x(2);  th1 = x(3);  th1d = x(4);
s = sin(th1);  c = cos(th1);

M   = [p.I0 + p.Ja*s^2,  p.h*c;
       p.h*c,            p.Jp ];
rhs = [tau + p.h*s*th1d^2 - 2*p.Ja*s*c*th0d*th1d - p.b0*th0d;
       p.Ja*s*c*th0d^2 + p.m1*p.g*p.l1*s - p.b1*th1d];

acc = M \ rhs;                       % [theta0''; theta1'']
dx  = [th0d; acc(1); th1d; acc(2)];
end
