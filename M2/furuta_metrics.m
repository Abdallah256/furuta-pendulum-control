function m = furuta_metrics(r, p, tStart, band)
%FURUTA_METRICS  Performance metrics of a closed-loop run (Section 4.7).
%
%   m = furuta_metrics(r, p, tStart, band)
%
%   r       result struct from furuta_sim_closed_loop
%   p       parameter struct
%   tStart  time at which the test starts (0 for an initial-condition test,
%           the disturbance time for a disturbance test). Default 0.
%   band    settling band on theta1 [rad]. Default 2 % of the peak
%           |theta1| deviation seen after tStart.
%
%   Since the regulation target is theta1 = 0, the transient quantities are
%   defined on the recovery of theta1:
%     peakDev_deg   maximum |theta1| after tStart
%     tPeak         time of that maximum (relative to tStart)
%     tRise         time for |theta1| to fall from 90 % to 10 % of theta1(tStart)
%                   (NaN when the test does not start from an offset)
%     overshoot_pct largest excursion to the opposite side of zero, in % of
%                   the peak deviation
%     tSettle       time after which |theta1| stays inside the band
%     ess_th1/0_deg final values of theta1 / theta0 (steady-state error)
%     IAE, ISE, ITAE  integral indices of theta1 [rad-based]
%     uPeak, uRMS   actuator effort [N.m];  satPct = % of time saturated
%     th0Peak_deg   largest arm excursion from its value at tStart

if nargin < 3 || isempty(tStart), tStart = 0; end
idx = r.t >= tStart;
t   = r.t(idx) - tStart;
th0 = r.x(idx, 1);  th1 = r.x(idx, 3);  u = r.u(idx);

[pk, ipk] = max(abs(th1));
if nargin < 4 || isempty(band), band = 0.02*pk; end

m.peakDev_deg = rad2deg(pk);
m.tPeak       = t(ipk);

% rise (decay) time 90 % -> 10 % of the initial offset
th1_0 = th1(1);
if abs(th1_0) > 0.5*pk
    i90 = find(abs(th1) <= 0.9*abs(th1_0), 1);
    i10 = find(abs(th1) <= 0.1*abs(th1_0), 1);
    if isempty(i90) || isempty(i10), m.tRise = NaN; else, m.tRise = t(i10) - t(i90); end
else
    m.tRise = NaN;
end

% overshoot to the opposite side of zero, relative to the peak deviation
sgn = sign(th1(ipk));
m.overshoot_pct = 100*max(0, max(-sgn*th1(ipk:end)))/pk;

% settling time: last instant |theta1| is outside the band
iOut = find(abs(th1) > band, 1, 'last');
if isempty(iOut),            m.tSettle = 0;
elseif iOut == numel(t),     m.tSettle = NaN;        % never settles
else,                        m.tSettle = t(iOut + 1);
end

m.ess_th1_deg = rad2deg(th1(end));
m.ess_th0_deg = rad2deg(th0(end));
m.IAE  = trapz(t, abs(th1));
m.ISE  = trapz(t, th1.^2);
m.ITAE = trapz(t, t.*abs(th1));
m.uPeak = max(abs(u));
m.uRMS  = sqrt(trapz(t, u.^2)/t(end));
m.satPct = 100*trapz(t, double(abs(u) >= p.tau_max*(1 - 1e-9)))/t(end);
m.th0Peak_deg = rad2deg(max(abs(th0 - th0(1))));
end
