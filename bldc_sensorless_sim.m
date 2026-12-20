%% MATLAB/SIMULINK-AIDED SENSORLESS SPEED CONTROL DRIVE FOR BLDC MOTOR POWERED EVs
%  Back-EMF zero-crossing (ZCD) sensorless control, no Hall sensors.
%  Start-up: 1) rotor alignment  2) open-loop forced commutation ramp
%            3) hand-over to sensorless back-EMF zero-crossing control
clear; clc; close all;

Ts   = 1e-5;                 % fixed step (10 us)
Tend = 5.5;                  % simulation time (s)
N    = round(Tend/Ts);
dec  = 10;                   % log every 10th sample
L    = zeros(floor(N/dec), 12);  m = 0;

vt_d = zeros(3,1);  D_d = 0;  Ic_d = 0;   % "unit delays" that break algebraic loops

tic
for n = 1:N
    t    = (n-1)*Ts;
    wref = 100*(t >= 1.2) + 100*(t >= 2.0);   % speed reference (rad/s): 100 -> 200 -> 300
    TL   = 0.5*(t >= 3.6);                                     % load torque step (N.m)

    [k, w_est, stage, D_start] = comm_fcn(vt_d, D_d);          % start-up sequencer + back-EMF ZCD
    D                          = speed_pi_fcn(wref, w_est, stage, Ic_d, D_start);
    [vdrv, mask]               = inv_fcn(D, k);                % inverter
    [wm, ea, eb, ec, Ic, Te, vt] = motor_fcn(vdrv, mask, TL);  % BLDC motor

    vt_d = vt;  D_d = D;  Ic_d = Ic;
    if mod(n,dec) == 0
        m = m + 1;
        L(m,:) = [t wref wm w_est Ic Te D k stage ea eb ec];
    end
end
toc

%% ---------------- results ----------------
t = L(:,1);  rpm = 60/(2*pi);
figure('Name','Sensorless BLDC drive - results','Color','w','Position',[100 60 900 800]);
subplot(4,1,1);
plot(t, L(:,2)*rpm, 'k--', t, L(:,3)*rpm, 'b', t, L(:,4)*rpm, 'r:', 'LineWidth',1.2); grid on;
ylabel('Speed (rpm)'); legend('Reference','Actual','Estimated (back-EMF)','Location','southeast');
title('Sensorless speed control of BLDC motor (start-up, speed steps, load step)');
subplot(4,1,2); plot(t, L(:,5), 'LineWidth',1); grid on; ylabel('DC-link current (A)');
subplot(4,1,3); plot(t, L(:,6), 'LineWidth',1); grid on; ylabel('Torque (N.m)');
subplot(4,1,4); plot(t, L(:,7), 'LineWidth',1); grid on; ylabel('PWM duty D'); xlabel('Time (s)');

figure('Name','Back-EMF and commutation','Color','w','Position',[150 80 900 500]);
w1 = (t >= 3.90) & (t <= 3.93);
subplot(2,1,1); plot(t(w1), L(w1,10), t(w1), L(w1,11), t(w1), L(w1,12), 'LineWidth',1.2); grid on;
ylabel('Back-EMF (V)'); legend('e_a','e_b','e_c'); title('Trapezoidal back-EMF (steady state, 300 rad/s)');
subplot(2,1,2); stairs(t(w1), L(w1,8), 'LineWidth',1.2); grid on; ylim([0 7]);
ylabel('Commutation sector'); xlabel('Time (s)');

ss = t > 4.8;
fprintf('Final speed          : %.1f rad/s  (%.0f rpm)\n', mean(L(ss,3)), mean(L(ss,3))*rpm);
fprintf('Estimated speed error: %.2f rad/s (%.2f %%)\n', mean(L(ss,4)-L(ss,3)), 100*mean(L(ss,4)-L(ss,3))/mean(L(ss,3)));
fprintf('Peak DC-link current : %.1f A\n', max(L(:,5)));

%% ---------------- local functions ----------------
function [k, w_est, stage, D_start] = comm_fcn(vterm, D)
% Start-up sequencer + back-EMF zero-crossing detector (sensorless commutation)
persistent n stage_s k_s thc we t_sec0 T60 t_comm zc_found e_prev have_e t_zc_prev have_prev w_s
Ts = 1e-5;  p = 4;  Vdc = 48;
t_align = 0.6;  acc = 300;  we_sw = 240;  D_al = 0.30;  D_ol = 0.40;  blank = 0.25;
Fph  = [3 2 1 3 2 1];        % floating phase in each of the 6 sectors (A=1,B=2,C=3)
dirF = [-1 1 -1 1 -1 1];     % expected direction of floating-phase back-EMF zero crossing
if isempty(n)
    n = 0; stage_s = 0; k_s = 1; thc = 5*pi/6; we = 0; t_sec0 = 0; T60 = 1;
    t_comm = 1e9; zc_found = false; e_prev = 0; have_e = false;
    t_zc_prev = 0; have_prev = false; w_s = 0;
end
t = n*Ts;  n = n + 1;
D_start = D_al;
if stage_s == 0                       % ---- 1) rotor alignment
    k_s = 1;  D_start = D_al*min(1, t/0.3);   % soft alignment (duty ramp)
    if t >= t_align, stage_s = 1; end
elseif stage_s == 1                   % ---- 2) open-loop forced commutation ramp
    we  = acc*(t - t_align);
    thc = thc + we*Ts;
    thd = thc*180/pi;
    j   = floor((thd - 30)/60);
    k_s = mod(j,6) + 1;
    D_start = D_ol;
    w_s = we/p;
    if we >= we_sw                   % hand over to sensorless control
        stage_s = 2;
        T60 = (pi/3)/we;
        st = 30 + 60*j;              % start angle of present sector (deg)
        t_sec0 = t - (thd - st)*pi/180/we;
        t_comm = t + (st + 60 - thd)*pi/180/we;
        zc_found = false; have_e = false; have_prev = false;
    end
else                                 % ---- 3) closed-loop sensorless
    D_start = D_ol;
    vF    = vterm(Fph(k_s));
    e_est = vF - D*Vdc/2;            % floating-phase terminal voltage minus virtual neutral
    if (~zc_found) && have_e && (t > t_sec0 + blank*T60)
        if (dirF(k_s) > 0 && e_prev < 0 && e_est >= 0) || (dirF(k_s) < 0 && e_prev > 0 && e_est <= 0)
            zc_found = true;
            if have_prev
                T60 = t - t_zc_prev;
                w_s = (pi/3)/(T60*p);
            end
            t_zc_prev = t;  have_prev = true;
            t_comm = t + T60/2;      % commutate 30 electrical degrees after the zero crossing
        end
    end
    e_prev = e_est;  have_e = true;
    if t >= t_comm
        k_s = mod(k_s,6) + 1;
        t_sec0 = t;  zc_found = false;  have_e = false;
        t_comm = t + 2*T60;          % fail-safe timeout
    end
end
k = k_s;  w_est = w_s;  stage = stage_s;
end

function D = speed_pi_fcn(wref, w_est, stage, i_meas, D_start)
% Speed PI controller (output = PWM duty): ref ramp, back-EMF feed-forward,
% anti-windup, speed-estimate filter and hysteresis current limit
persistent integ lim wr wf
Ts = 1e-5;  Kp = 0.025;  Ki = 0.75;  Vdc = 48;  Ke = 0.06;
Imax = 25;  Imax_start = 6;  rate = 200;  tau = 5e-3;
if isempty(integ), integ = 0; lim = 0; wr = 0; wf = 0; end
if stage < 2
    Dsat = D_start;  integ = 0;  wr = w_est;  wf = w_est;
else
    wf  = wf + (Ts/(Ts + tau))*(w_est - wf);              % low-pass on estimated speed
    wr  = wr + min(rate*Ts, max(-rate*Ts, wref - wr));    % speed-reference ramp
    err = wr - wf;
    u   = 2*Ke*wr/Vdc + Kp*err + integ;                   % feed-forward + PI
    Dsat = min(0.95, max(0.05, u));
    if u == Dsat, integ = integ + Ki*err*Ts; end          % anti-windup
end
Ilim = Imax;
if stage < 2, Ilim = Imax_start; end                       % gentle current in align / open-loop
if i_meas > Ilim
    lim = 1;
elseif i_meas < 0.7*Ilim
    lim = 0;
end
if lim == 1, D = 0; else, D = Dsat; end
end

function [vdrv, mask] = inv_fcn(D, k)
% Three-phase inverter, six-step: high-side switch PWM-ed (averaged), low-side on
Vdc = 48;
Hs = [1 1 2 2 3 3];   Ls = [2 3 3 1 1 2];
vdrv = zeros(3,1);  mask = zeros(3,1);
kk = min(6, max(1, round(k)));
mask(Hs(kk)) = 1;   mask(Ls(kk)) = -1;
vdrv(Hs(kk)) = D*Vdc;
end

function [wm, ea, eb, ec, ia, Te, vterm] = motor_fcn(vdrv, mask, TL)
% BLDC motor with trapezoidal back-EMF (2-phase-on conduction)
persistent Ic w th
Ts = 1e-5;  Rs = 0.3;  Ls = 1e-3;  Ke = 0.06;  p = 4;  J = 5e-3;  Bv = 1e-3;  Tc = 0.05;
if isempty(w), Ic = 0; w = 0; th = 0.5; end
thE = p*th;
f = [trap(thE); trap(thE - 2*pi/3); trap(thE - 4*pi/3)];
e = Ke*w*f;
isH = (mask == 1);  isL = (mask == -1);  isF = (mask == 0);
fH = sum(f.*isH);   fL = sum(f.*isL);
eH = sum(e.*isH);   eL = sum(e.*isL);   eF = sum(e.*isF);
vH = sum(vdrv.*isH); vL = sum(vdrv.*isL);
Te = Ke*(fH - fL)*Ic;
di = (vH - vL - (eH - eL) - 2*Rs*Ic)/(2*Ls);
Ic  = max(0, Ic + Ts*di);
w  = w + Ts*(Te - Bv*w - Tc*tanh(w) - TL)/J;   % viscous + Coulomb friction
th = th + Ts*w;
vn = (vH + vL - eH - eL)/2;                   % motor neutral voltage
vterm = vdrv.*(mask ~= 0) + (vn + e).*isF;    % floating phase shows vn + back-EMF
wm = w;  ea = e(1);  eb = e(2);  ec = e(3);  ia = Ic;
end

function y = trap(x)
y = max(-1, min(1, (6/pi)*asin(sin(x))));
end