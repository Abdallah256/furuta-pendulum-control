%% fix_urdf_v2: SW2URDF export of the new rig -> furuta.urdf with V3 frame conventions
% Axes from the parts (export had fixed joints, axis 0 0 0); masses from per-part densities.
src = 'D:\ASU\Senior\Fall 26\MCT414 - Modern control\Project\cad\cad\Modern control\modern control V2.stp.SLDASM\meshes\';
out = 'D:\ASU\Senior\Fall 26\MCT414 - Modern control\Project\cad\furuta_v2\';
if ~isfolder([out 'meshes']), mkdir([out 'meshes']); end

% export frames (URDF rpy = Rz*Ry*Rx)
T1 = trvec2tform([0.15618 -0.1725 -0.059818]) * eul2tform([0.2638 -0.66219 1.1321], 'ZYX');
T2 = T1 * trvec2tform([0.043995 -0.025379 0.043489]) * eul2tform([1.0472 -0.47587 1.5708], 'ZYX');
B = part_list(src, 'base_link', eye(4));
A = part_list(src, 'MotorJoint', T1);
P = part_list(src, 'EncoderJoint', T2);

% ---- which component is which (volumes from the probe run, cm^3) ----
% arm:  26.2 printed holder, 46.6 encoder, 1.72 brass coupler, 0.88+0.19 bearing, 3x0.034 set screws
% pend: 2.25 Allen key, 2.85 blue coupler
vol = @(L) arrayfun(@(c) c.V*1e6, L);
[~, iHold] = min(abs(vol(A) - 26.18));  [~, iEnc] = min(abs(vol(A) - 46.60));
[~, iBrass] = min(abs(vol(A) - 1.721)); iBear = find(abs(vol(A) - 0.879) < 0.01 | abs(vol(A) - 0.194) < 0.01);
iScr = find(abs(vol(A) - 0.034) < 0.005);
[~, iKey] = min(abs(vol(P) - 2.252));   [~, iBlue] = min(abs(vol(P) - 2.848));
assert(numel(iBear) == 2 && numel(iScr) == 3, 'arm parts not found');
% the real key is longer than the CAD one (87.6 x 28.3 mm): measured legs 118.15 x 33.4 mm
P(iKey) = stretch_key(P(iKey), [0.11815 0.0334]);

% ---- axes ----
% theta0: brass coupler axis (smallest principal moment), through its centroid
[a0, c0] = principal(A(iBrass), 'min');
% theta1: bearing axis (largest principal moment of a flat ring), through its centroid
bear = merge(A(iBear));  [a1, c1] = principal(bear, 'max');
[a1b, c1b] = principal(P(iBlue), 'min');            % cross-check: blue coupler axis
% "up": from the motor (base) to the encoder holder
if dot(a0, A(iHold).c - B(1).c) < 0, a0 = -a0; end   % B(1): first base part (motor/rack), below the holder
fprintf('theta0 axis %s through %s mm\n', mat2str(a0', 4), mat2str(1e3*c0', 4));
fprintf('theta1 axis %s through %s mm (blue coupler: %s, %.2f mm off)\n', mat2str(a1', 4), ...
        mat2str(1e3*c1', 4), mat2str(a1b', 4), 1e3*norm(cross(c1b - c1, a1)));
fprintf('angle theta0/theta1 axes: %.2f deg (90 = perpendicular); blue vs bearing axis %.2f deg\n', ...
        acosd(abs(dot(a0, a1))), acosd(abs(dot(a1, a1b))));

% ---- frames ----
% L1 origin: point on the theta0 axis closest to the theta1 axis
[s, ~] = closest(c0, a0, c1, a1);  o1 = c0 + s*a0;
r = (c1 - o1) - dot(c1 - o1, a0)*a0;  r = r/norm(r);      % arm direction, horizontal
if dot(a1, r) < 0, a1 = -a1; end                          % theta1 axis points outward along the arm
% L1 frame: y = up (a0), z = -a1 (arm along -z), x = y cross z
yL = a0;  zL = -(a1 - dot(a1, a0)*a0);  zL = zL/norm(zL);  xL = cross(yL, zL);
R1 = [xL yL zL];                                          % columns = L1 axes in export coords
% base frame: z = up, y = arm direction at theta0 = 0 (CAD pose), origin on the motor axis at the box top
box = B(arrayfun(@(b) b.V, B) == max(arrayfun(@(b) b.V, B)));
% box top = the upward face with the largest area (motor/bracket parts stick up above it)
ta = box.P(box.F(:,2),:) - box.P(box.F(:,1),:);  tb = box.P(box.F(:,3),:) - box.P(box.F(:,1),:);
nn = cross(ta, tb, 2);  ar = vecnorm(nn, 2, 2)/2;  upf = (nn*a0)./(2*ar) > 0.99;
hz = round(box.P(box.F(:,1),:)*a0, 4);  [hu, ~, jj] = unique(hz(upf));  Au = accumarray(jj, ar(upf));
[~, kk] = max(Au);  htop = hu(kk);
% raise the motor bracket: the bracket is fused into the box mesh, so every box vertex above the
% box top moves up (its walls stretch); the motor, the arm and the pendulum move up with it
raise = 0.035;  d = raise*a0';
hi = box.P*a0 > htop + 5e-4;  box.P(hi,:) = box.P(hi,:) + d;  B(arrayfun(@(b) b.V, B) == box.V) = box;
for k = find(arrayfun(@(b) b.V, B) ~= box.V), B(k).P = B(k).P + d;  B(k).c = B(k).c + d'; end
for k = 1:numel(A), A(k).P = A(k).P + d;  A(k).c = A(k).c + d'; end
for k = 1:numel(P), P(k).P = P(k).P + d;  P(k).c = P(k).c + d'; end
c0 = c0 + d';  c1 = c1 + d';  o1 = o1 + d';
fprintf('motor bracket raised by %.0f mm\n', 1e3*raise);
ob =o1 - (dot(o1, a0) - htop)*a0;
Rb = [cross(-zL, a0) -zL a0];                             % x, y = arm direction, z = up
Tb = [Rb ob; 0 0 0 1];  TL1 = [R1 o1; 0 0 0 1];
Tj0 = Tb \ TL1;                                           % theta0 joint origin (base -> L1)
fprintf('theta0 joint origin: xyz %s mm, R =\n', mat2str(1e3*Tj0(1:3,4)', 4)); disp(round(Tj0(1:3,1:3), 4));

% pendulum: pivot = point on theta1 axis level with the pendulum centre of mass
% weighed on the rig parts (2026-12-06, kitchen scale, 1 g steps): Allen key 24 g, blue coupler 9 g
pend = merge(P);  rho = struct('key', 0.024/P(iKey).V, 'blue', 0.009/P(iBlue).V);
[Vk, ~] = eig(cov(P(iKey).P));  ek = range(P(iKey).P * Vk);   % mesh extents along its principal axes
fprintf('Allen key CAD extents: %s mm\n', mat2str(round(1e3*sort(ek, 'descend'), 1)));
mp = massprops(P([iKey iBlue]), [rho.key rho.blue]);
pivW = c1 + dot(mp.c - c1, zL*-1)*(-zL);                  % project com on the theta1 axis
pivotL1 = R1' * (pivW - o1);
% CAD pose = hanging. Upright frame: rotate about z so that the com is straight up (+y)
cL = R1' * (mp.c - pivW);                                 % com from the pivot, L1 axes (hanging: -y)
phi = atan2(cL(2), cL(1)) - pi/2;                         % angle of the com from +y
fprintf('pendulum: hanging com at %.1f deg from straight down\n', rad2deg(wrapToPi(phi - pi)));
R2 = R1 * axang2rotm([0 0 1 phi]);                        % L2 axes (export coords) when upright...
% ...the CAD (hanging) pose is theta1 = phi relative to L1; mesh in L2 frame = undo that rotation
TL2 = [R2 pivW; 0 0 0 1];

% ---- masses (density per part, kg/m^3) ----
% weighed: holder + brass coupler (+ set screws) 23 g, encoder 82 g (bearing counted in the encoder).
% Brass, bearing and screws keep their metal density; holder and encoder take the rest.
rhoA = zeros(1, numel(A));
rhoA(iBrass) = 8500; rhoA(iBear) = 7850; rhoA(iScr) = 7850;
mBrass = A(iBrass).V*8500;  mScr = sum([A(iScr).V])*7850;  mBear = sum([A(iBear).V])*7850;
rhoA(iHold) = (0.023 - mBrass - mScr)/A(iHold).V;  rhoA(iEnc) = (0.082 - mBear)/A(iEnc).V;
ma = massprops(A, rhoA);
arm  = to_frame(ma, TL1);  pnd = to_frame(mp, TL2);
names = {'holder', 'encoder', 'brass coupler', 'bearing', 'screws'};  idx = {iHold, iEnc, iBrass, iBear, iScr};
for k = 1:5, fprintf('  arm  %-14s %6.1f g\n', names{k}, 1e3*sum(arrayfun(@(i) A(i).V*rhoA(i), idx{k}))); end
fprintf('  pend Allen key     %6.1f g\n  pend blue coupler  %6.1f g\n', 1e3*P(iKey).V*rho.key, 1e3*P(iBlue).V*rho.blue);
fprintf('ARM  L1: m = %.1f g, com = %s mm\n', 1e3*arm.m, mat2str(1e3*arm.c', 4));
fprintf('PEND L2: m = %.1f g, com = %s mm\n', 1e3*pnd.m, mat2str(1e3*pnd.c', 4));
fprintf('pivot in L1 frame: %s mm\n', mat2str(1e3*pivotL1', 4));

% ---- TA parameters (same formulas as params.m) ----
l1 = pnd.c(2);  J1 = pnd.I(3,3);  L0 = -pivotL1(3) - pnd.c(3);
J0 = arm.I(2,2) + arm.m*(arm.c(1)^2 + arm.c(3)^2);
fprintf('m1 = %.4f kg, l1 = %.4f m, L0 = %.4f m, J1 = %.3e, J0 = %.3e kg.m^2\n', pnd.m, l1, L0, J1, J0);

% clearance: lowest point of the swinging pendulum vs the box top
Pl = (TL2 \ [pend.P ones(size(pend.P,1),1)]')';  Rmax = max(vecnorm(Pl(:,1:2), 2, 2));
hPiv = dot(pivW, a0) - htop;
fprintf('pivot %.1f mm above the box top, pendulum reaches %.1f mm from the pivot -> clearance %.1f mm\n', ...
        1e3*hPiv, 1e3*Rmax, 1e3*(hPiv - Rmax));

% ---- write meshes and URDF ----
write_stl([out 'meshes\base_link.STL'], merge(B), inv(Tb));
write_stl([out 'meshes\L1.STL'], merge(A), inv(TL1));
write_stl([out 'meshes\L2.STL'], pend, inv(TL2));
rpy0 = rotm2eul(Tj0(1:3,1:3), 'ZYX');  rpy0 = rpy0([3 2 1]);
bas = massprops(B, 750*ones(1, numel(B)));  bas = to_frame(bas, Tb);   % shortcut: whole base as MDF
save([out 'furuta_v2_props.mat'], 'arm', 'pnd', 'pivotL1', 'Tj0', 'rpy0', 'l1', 'L0', 'J0', 'J1', 'phi');
fid = fopen([out 'furuta.urdf'], 'w');
fprintf(fid, '<?xml version="1.0" encoding="utf-8"?>\n');
fprintf(fid, ['<!-- Furuta pendulum, rig V2 (encoder holder on the motor, 5 mm Allen key pendulum).\n' ...
  '     Made from the SolidWorks export by fix_urdf_v2.m: the export had both joints "fixed" with axis 0 0 0\n' ...
  '     and no materials. Axes taken from the parts: theta0 = brass coupler axis, theta1 = bearing axis.\n' ...
  '     Masses weighed: holder + brass coupler 23 g, encoder 82 g, Allen key 24 g, blue coupler 9 g\n' ...
  '     (brass 8500, bearing and screws steel 7850 inside those; base MDF 750).\n' ...
  '     Frames (same as V3): base z up. Arm L1: motor axis = L1 y, arm along -z.\n' ...
  '     Pendulum L2: origin on the pivot axis, z = pivot axis, y = along the pendulum; theta1 = 0 upright. -->\n']);
fprintf(fid, '<robot name="furuta">\n');
link(fid, 'base_link', bas, '0.55 0.45 0.35 1');
link(fid, 'L1', arm, '0.2 0.4 0.8 1');
link(fid, 'L2', pnd, '0.85 0.2 0.2 1');
fprintf(fid, ['  <joint name="theta0" type="continuous">\n    <parent link="base_link" />\n    <child link="L1" />\n' ...
  '    <origin xyz="%.6g %.6g %.6g" rpy="%.6g %.6g %.6g" />\n    <axis xyz="0 1 0" />\n  </joint>\n'], Tj0(1:3,4), rpy0);
fprintf(fid, ['  <joint name="theta1" type="continuous">\n    <parent link="L1" />\n    <child link="L2" />\n' ...
  '    <origin xyz="%.6g %.6g %.6g" rpy="0 0 0" />\n    <axis xyz="0 0 1" />\n  </joint>\n</robot>\n'], pivotL1);
fclose(fid);
fprintf('written %s\n', out);

% ================= helpers =================
function L = part_list(src, name, T)
tr = stlread([src name '.STL']);  Pt = tr.Points;  F = tr.ConnectivityList;
Pw = (T * [Pt ones(size(Pt,1),1)]')';  Pw = Pw(:,1:3);
G = graph([F(:,1);F(:,2);F(:,3)], [F(:,2);F(:,3);F(:,1)], [], size(Pt,1));
c = conncomp(G);  fc = c(F(:,1));  L = struct('P', {}, 'F', {}, 'V', {}, 'c', {});
for k = 1:max(c)
    Fk = F(fc == k, :);  [u, ~, j] = unique(Fk(:));  Fk = reshape(j, [], 3);
    m = massprops(struct('P', Pw(u,:), 'F', Fk), 1);
    if m.m > 1e-9, L(end+1) = struct('P', Pw(u,:), 'F', Fk, 'V', m.m, 'c', m.c); end %#ok<AGROW>
end
end

function K = stretch_key(K, Lreal)
% Lengthen each leg of the L-shaped key to Lreal = [long short] (outer lengths, m) by moving
% the vertices of its outer half away from the bend.
[V, ~] = eig(cov(K.P));  [~, o] = sort(range(K.P*V), 'descend');  V = V(:, o);
for a = 1:2
    t = K.P*V(:,a);  lo = min(t);  hi = max(t);  w = 0.1*(hi - lo);  other = V(:, 3-a);
    % the bend end is the wide one (it carries the other leg); the free end is the thin one
    if range(K.P(t < lo + w,:)*other) < range(K.P(t > hi - w,:)*other), s = -1; else, s = 1; end
    move = s*(t - (lo + hi)/2) > 0;
    K.P(move,:) = K.P(move,:) + s*(Lreal(a) - (hi - lo))*V(:,a)';
end
m = massprops(K, 1);  K.V = m.m;  K.c = m.c;
assert(all(abs(sort(range(K.P*V), 'descend') - [Lreal 0]) < [1e-6 1e-6 0.01]), 'key stretch failed');
end

function M = merge(L)
M.P = zeros(0,3); M.F = zeros(0,3);
for k = 1:numel(L), M.F = [M.F; L(k).F + size(M.P,1)]; M.P = [M.P; L(k).P]; end
m = massprops(M, 1); M.V = m.m; M.c = m.c;
end

function m = massprops(L, rho)
% mass, com and inertia (about com) of closed meshes, density rho(k) per mesh
S = zeros(10,1);   % [m, m*x, m*y, m*z, int x^2, y^2, z^2, xy, yz, zx] (density weighted)
for k = 1:numel(L)
    a = L(k).P(L(k).F(:,1),:); b = L(k).P(L(k).F(:,2),:); e = L(k).P(L(k).F(:,3),:);
    v = dot(a, cross(b, e, 2), 2)/6;                 % signed tetra volumes (apex at origin)
    s = a + b + e;
    sq = @(i, j) (a(:,i).*a(:,j) + b(:,i).*b(:,j) + e(:,i).*e(:,j) + s(:,i).*s(:,j))/20;  % int xi*xj / V
    S = S + rho(k)*[sum(v); sum(v.*s/4)'; sum(v.*sq(1,1)); sum(v.*sq(2,2)); sum(v.*sq(3,3)); ...
                    sum(v.*sq(1,2)); sum(v.*sq(2,3)); sum(v.*sq(3,1))];
end
m.m = S(1);  m.c = S(2:4)/S(1);
C = [S(5) S(8) S(10); S(8) S(6) S(9); S(10) S(9) S(7)];      % second moments about origin
C = C - m.m*(m.c*m.c');                                       % about com
m.I = trace(C)*eye(3) - C;
end

function f = to_frame(m, T)
R = T(1:3,1:3);  f.m = m.m;  f.c = R' * (m.c - T(1:3,4));  f.I = R' * m.I * R;
end

function [ax, c] = principal(L, which)
m = massprops(L, 1);  [V, D] = eig(m.I);  [~, i] = feval(which, diag(D));
ax = V(:,i);  c = m.c;
end

function [s, t] = closest(p, u, q, v)
% closest points p + s*u and q + t*v of two lines
w = p - q;  a = u'*u; b = u'*v; c = v'*v; d = u'*w; e = v'*w;
s = (b*e - c*d)/(a*c - b^2);  t = (a*e - b*d)/(a*c - b^2);
end

function write_stl(file, M, T)
Pt = (T * [M.P ones(size(M.P,1),1)]')';
stlwrite(triangulation(M.F, Pt(:,1:3)), file);
end

function link(fid, name, m, col)
fprintf(fid, '  <link name="%s">\n    <inertial>\n      <origin xyz="%.6g %.6g %.6g" rpy="0 0 0" />\n', name, m.c);
fprintf(fid, '      <mass value="%.6g" />\n', m.m);
fprintf(fid, '      <inertia ixx="%.6g" ixy="%.6g" ixz="%.6g" iyy="%.6g" iyz="%.6g" izz="%.6g" />\n', ...
        m.I(1,1), m.I(1,2), m.I(1,3), m.I(2,2), m.I(2,3), m.I(3,3));
fprintf(fid, '    </inertial>\n    <visual>\n      <geometry><mesh filename="meshes/%s.STL" /></geometry>\n', name);
fprintf(fid, '      <material name="%s"><color rgba="%s" /></material>\n    </visual>\n  </link>\n', name, col);
end
