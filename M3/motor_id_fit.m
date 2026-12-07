%% motor_id_fit  -  arm motor constants from the voltage-step test (tools/motor_id/motor_id.ino)
%  Run one section at a time (Ctrl+Enter).
%  Model of the arm alone (pendulum key removed), V = commanded volts (duty x 12 V):
%     J*th0'' = (Kt/R)*(V - Vc*sign(th0') - Ke*th0')
%  so after a step the speed rises like  w(t) = w_ss*(1 - exp(-t/T)),  with
%     w_ss = (V - Vc)/Ke      (steady speed: slope 1/Ke, the friction voltage Vc at 0 speed)
%     T    = J*R/(Kt*Ke)       (time constant;  b_m = Kt*Ke/R = J/T)
%  At the gearbox output Kt = Ke (SI units). R is measured with a multimeter.

%% 1) Record (12 V on, key removed, ESP32 reset with the arm centred, motor_id.ino flashed)
port = "COM4";
s = serialport(port, 115200);  pause(2.5);  flush(s);  write(s, uint8('g'), 'uint8');
txt = "";  t0 = tic;
while toc(t0) < 180 && ~contains(txt, "DONE")
    if s.NumBytesAvailable > 0, txt = txt + string(read(s, s.NumBytesAvailable, "char")); end
    pause(0.2);
end
clear s
if ~isfolder('recordings'), mkdir('recordings'); end
file = fullfile('recordings', ['motor_id_' char(datetime('now', 'Format', 'yyyyMMdd_HHmmss')) '.mat']);
save(file, 'txt');  fprintf('saved %s\n', file);

%% 2) Fit every step
cpr0 = 2877;  Ts = 0.002;
blocks = regexp(txt, 'STEP ([\d.]+) (-?1) \d+\s+([\d\s\-]+?)END', 'tokens');
R = table();
for k = 1:numel(blocks)
    V = str2double(blocks{k}{1});  dir = str2double(blocks{k}{2});
    c = sscanf(blocks{k}{3}, '%d');  th = dir * c * 2*pi/cpr0;          % angle turned, positive
    t = (0:numel(th)-1)' * Ts;
    % theta(t) = w*(t - T*(1 - exp(-t/T)))  (integral of the first-order speed), fitted for w, T
    f = @(q) sum((q(1)*(t - q(2)*(1 - exp(-t/q(2)))) - th).^2);
    q = fminsearch(f, [th(end)/t(end), 0.03]);
    R = [R; table(V, dir, q(1), q(2), 'VariableNames', {'V', 'dir', 'w_ss', 'T'})];  %#ok<AGROW>
end
R                                                                       %#ok<NOPTS>

%% 3) Constants
pk = polyfit(R.V, R.w_ss, 1);               % w_ss = V/Ke - Vc/Ke
Ke = 1/pk(1);  Vc = -pk(2)*Ke;
Rw = input('Motor winding resistance R measured with the multimeter [Ohm]: ');
b_m = Ke^2/Rw;                              % Kt = Ke
J = median(R.T) * b_m;                      % J = T * b_m
fprintf('Ke = Kt = %.3f V.s/rad   (params.m: %.3f)\n', Ke, 12/(130*2*pi/60));
fprintf('Vc (friction, commanded volts) = %.2f V   (V0k in params.m)\n', Vc);
fprintf('no-load speed at 12 V = %.0f rpm   (datasheet 130)\n', (12 - Vc)/Ke*60/(2*pi));
fprintf('b_m = Ke^2/R = %.3f N.m.s/rad   (params.m: %.3f)\n', b_m, 0.114);
fprintf('T = %.3f s  ->  J (arm + key coupler + motor rotor through the gearbox) = %.2e kg.m^2\n', median(R.T), J);
figure; theme(gcf, 'light');
plot(R.V, R.w_ss, 'o', 0:12, polyval(pk, 0:12), '-'); grid on
xlabel('commanded V'); ylabel('steady arm speed [rad/s]'); title('Motor: steady speed vs voltage');
