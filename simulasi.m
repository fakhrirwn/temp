%% =====================================================================
%  SIMULASI INVERTED PENDULUM ON CART - TUBES EL4031
%  Open loop, closed loop LQR, observer orde penuh & orde minimum
%  MATLAB R2024b + Control System Toolbox
%
%  Isi:
%   1. Parameter (sama dengan desain_controller.py & firmware)
%   2. Model nonlinier -> linier -> diskret (ZOH)
%   3. Simulasi OPEN LOOP (linier & nonlinier)
%   4. Desain LQR (aturan Bryson) + uji kestabilan analitik
%   5. Desain observer orde penuh (C2a) & orde minimum (C2b)
%   6. Simulasi CLOSED LOOP linier ideal: C1 vs C2a vs C2b
%   7. Simulasi CLOSED LOOP nonlinier realistis
%      (saturasi, deadzone, jeda motor, kuantisasi encoder, asimetri motor)
%   8. Margin kestabilan (gain, fase, jeda) & uji ketahanan terhadap jeda
%
%  State: x = [x; xdot; theta; thetadot], theta = 0 tegak,
%         x & theta positif ke kanan, u = gaya F [N] pada cart.
%  Output terukur: y = [x; theta] (encoder cart & pendulum)
%
%  C1  : LQR, kecepatan dari beda mundur
%  C2a : LQR + observer orde penuh (prediction observer)
%  C2b : LQR + observer orde minimum (estimasi xdot & thetadot)
% ======================================================================
clear; clc; close all;

%% 1. PARAMETER =========================================================
% --- plant (dokumen penurunan kelompok) ---
P.M1 = 0.32;                  % massa cart [kg]
P.M2 = 0.175;                 % massa pendulum [kg]
P.L  = 0.16;                  % jarak pivot ke pusat massa [m]
P.g  = 9.81;
P.J  = P.M2*P.L^2/3 + P.M2*P.L^2;   % inersia terhadap pivot = 4/3 M2 L^2

% --- hasil identifikasi aktuator (uji step & uji deadzone) ---
K_V_POS = 0.002327;           % kecepatan cart per PWM di atas deadzone, arah + [m/s/PWM]
K_V_NEG = 0.001514;           % arah - (lebih lemah)
DZ_TRUE = 131;                % deadzone motor "sebenarnya" (rata-rata 6 uji dz_*.csv)
DELAY   = 3;                  % jeda motor [sampel]. Uji step: 30-60 ms = 3-6 sampel

% --- desain ---
Ts      = 0.01;               % periode sampling [s]
B_DES   = 50;                 % gesekan desain [N.s/m]: cart ~ sumber kecepatan
P.b     = B_DES;
ALPHA_POS = K_V_POS*B_DES;    % [N/PWM]
ALPHA_NEG = K_V_NEG*B_DES;
DZ_FW   = 132;                % kompensasi deadzone di firmware
PWM_MAX = 255;
OD      = DELAY;              % tunda input observer (perintah "od" di firmware)

% --- spesifikasi kinerja ---
SPEC.theta0_deg = 3;          % harus stabil dari simpangan awal ini
SPEC.th_band    = 0.5;        % [deg] pita settling theta
SPEC.ts_th      = 1.5;        % [s]
SPEC.x_max      = 0.05;       % [m]
SPEC.x_band     = 0.005;      % [m]
SPEC.ts_x       = 4.0;        % [s]
SPEC.sat_max    = 0.10;       % fraksi sampel PWM saturasi

% --- pole observer (bidang s, rad/s) ---
POLE_OBS_PENUH = [-40 -44 -48 -52];
POLE_OBS_MIN   = [-70 -80];   % yang dipakai di firmware (script Python: [-40 -45])

% Gain observer yang dipakai untuk analisis & simulasi:
%  true  -> matriks Lf/Lr persis dari firmware (yang dijalankan saat eksperimen)
%  false -> hasil place() MATLAB
% Untuk 2 output, pole placement TIDAK UNIK: place() MATLAB bisa memberi Lf/Lr
% yang berbeda dengan firmware (yang dihitung dengan scipy) walaupun pole-nya
% sama, dan ketahanannya terhadap jeda bisa jauh berbeda. Bandingkan keduanya.
PAKAI_GAIN_FIRMWARE = true;

%% 2. MODEL ==============================================================
% Nonlinier (Lagrange):
%   (M1+M2) xdd + M2 L cos(th) thdd - M2 L thd^2 sin(th) + b xd = F
%   M2 L cos(th) xdd + J thdd - M2 g L sin(th) = 0
% Linier di theta = 0:
M1 = P.M1; M2 = P.M2; L = P.L; g = P.g; J = P.J; b = P.b;
D  = (M1+M2)*J - (M2*L)^2;
A  = [0 1            0                     0;
      0 -J*b/D       -M2^2*g*L^2/D         0;
      0 0            0                     1;
      0 M2*L*b/D     (M1+M2)*M2*g*L/D      0];
B  = [0; J/D; 0; -M2*L/D];
C  = [1 0 0 0;
      0 0 1 0];
Dm = zeros(2,1);
sysc = ss(A, B, C, Dm, ...
    'StateName', {'x','xdot','theta','thetadot'}, ...
    'InputName', 'F', 'OutputName', {'x','theta'});

sysd = c2d(sysc, Ts, 'zoh');
[Phi, Gam] = ssdata(sysd);

fprintf('================ MODEL ================\n');
disp('A ='); disp(A);  disp('B ='); disp(B.');
fprintf('Pole open-loop (s)      : %s\n', mat2str(eig(A).', 4));
fprintf('Pole open-loop (z)      : %s\n', mat2str(eig(Phi).', 4));
fprintf('|z| maks open-loop      : %.4f  (> 1 -> TIDAK STABIL)\n', max(abs(eig(Phi))));
fprintf('rank keterkendalian     : %d dari 4\n', rank(ctrb(Phi, Gam)));
fprintf('rank keteramatan        : %d dari 4\n', rank(obsv(Phi, C)));
p_unst = max(real(eig(A)));
fprintf('Pole tak stabil %.3f rad/s -> simpangan x2 tiap %.3f s\n', p_unst, log(2)/p_unst);
G_tf = tf(sysc);
disp('Fungsi alih F -> x dan F -> theta:'); G_tf %#ok<NOPTS>

%% 3. OPEN LOOP ==========================================================
th0 = deg2rad(SPEC.theta0_deg);

% 3a. linier kontinu, F = 0, dari theta0 (berlaku hanya untuk sudut kecil)
t_ol = (0:0.001:0.6)';
[y_lin, t_lin] = initial(sysc, [0 0 th0 0], t_ol);

% 3b. nonlinier, F = 0, dari theta0 -> pendulum jatuh ke posisi menggantung
opts = odeset('RelTol', 1e-8, 'AbsTol', 1e-10);
[t_nl, z_nl] = ode45(@(t,z) f_nl(z, 0, P), [0 5], [0 0 th0 0], opts);

% 3c. respons open-loop terhadap gaya step 1 N (linier, 0.3 s)
t_st = (0:0.001:0.3)';
[y_st, ~] = step(sysc, t_st);

figure('Name', '3. Open loop', 'Color', 'w');
subplot(3,1,1);
plot(t_lin, rad2deg(y_lin(:,2)), 'b', t_nl(t_nl<=0.6), rad2deg(z_nl(t_nl<=0.6,3)), 'r--', 'LineWidth', 1.4);
grid on; ylabel('\theta [deg]');
title(sprintf('Open loop dari \\theta_0 = %g^\\circ, F = 0', SPEC.theta0_deg));
legend('linier', 'nonlinier', 'Location', 'northwest');
subplot(3,1,2);
plot(t_nl, rad2deg(atan2(sin(z_nl(:,3)), cos(z_nl(:,3)))), 'r', 'LineWidth', 1.2); grid on;
ylabel('\theta [deg]'); title('Nonlinier 5 s: pendulum jatuh dan berayun di bawah (\pm180^\circ)');
subplot(3,1,3);
plot(t_st, 100*y_st(:,1), 'b', 'LineWidth', 1.4); grid on;
yyaxis right; plot(t_st, rad2deg(y_st(:,2)), 'r', 'LineWidth', 1.4); ylabel('\theta [deg]');
yyaxis left; ylabel('x [cm]'); xlabel('t [s]');
title('Open loop: step gaya F = 1 N (linier)');

figure('Name', '3. Pole-zero open loop', 'Color', 'w');
pzmap(sysd); grid on; title('Pole-zero open loop diskret (pole di luar lingkaran satuan)');

%% 4. DESAIN LQR =========================================================
% Bryson: q_i = 1/(nilai maks)^2, lalu dikali faktor setel.
% xdot_maks & F_maks dari rentang PWM efektif arah lemah (255 - 140), sama
% dengan desain kelompok (menghasilkan K yang sama dengan firmware).
X_MAX   = SPEC.x_max;
XD_MAX  = K_V_NEG*(PWM_MAX - 140);
TH_MAX  = deg2rad(SPEC.theta0_deg);
THD_MAX = 0.5;
F_MAX   = ALPHA_NEG*(PWM_MAX - 140);
W_X = 0.3; W_TH = 0.3; W_R = 1.0;          % faktor setel (hasil penyetelan)

Q = diag([W_X/X_MAX^2, 1/XD_MAX^2, W_TH/TH_MAX^2, 1/THD_MAX^2]);
R = W_R/F_MAX^2;
[K, Pare, ~] = dlqr(Phi, Gam, Q, R);       % u = -K x
Nbar = K(1);                                % prakompensasi referensi posisi cart

Acl = Phi - Gam*K;
zcl = eig(Acl);
scl = log(zcl)/Ts;

fprintf('\n================ LQR ================\n');
fprintf('Q = diag(%s),  R = %.5f\n', mat2str(diag(Q).', 5), R);
fprintf('K = %s\n', mat2str(K, 6));
fprintf('Nbar = %.4f\n', Nbar);

% ---- UJI KESTABILAN ANALITIK ----
fprintf('\n--- Uji kestabilan analitik (state feedback) ---\n');
fprintf('Pole loop tertutup z     : %s\n', mat2str(zcl.', 4));
fprintf('|z|                      : %s  -> semua < 1: %d\n', mat2str(abs(zcl).', 4), all(abs(zcl) < 1));
fprintf('Ekuivalen s = ln(z)/Ts   : %s\n', mat2str(scl.', 4));
[wn_cl, zeta_cl] = damp(ss(Acl, Gam, eye(4), 0, Ts));
fprintf('wn [rad/s]               : %s\n', mat2str(wn_cl.', 4));
fprintf('zeta                     : %s\n', mat2str(zeta_cl.', 4));
% Lyapunov: V = x' P x, P dari DARE
dV = Acl.'*Pare*Acl - Pare;
fprintf('eig(P)  (harus > 0)      : %s\n', mat2str(eig(Pare).', 5));
fprintf('eig(Acl''P Acl - P) (< 0) : %s\n', mat2str(eig((dV+dV.')/2).', 5));
fprintf('-> V(x) = x''Px fungsi Lyapunov: loop tertutup stabil asimtotik.\n');

%% 5. DESAIN OBSERVER ====================================================
ia = [1 3];  ib = [2 4];                    % terukur: x, theta | tak terukur: xdot, thetadot
Paa = Phi(ia,ia); Pab = Phi(ia,ib); Pba = Phi(ib,ia); Pbb = Phi(ib,ib);
Ga  = Gam(ia);    Gb  = Gam(ib);

% C2a: observer orde penuh (prediction)
%   xh(k+1) = (Phi - Lf C) xh(k) + Lf y(k) + Gam u(k)
Lf_place = place(Phi.', C.', exp(POLE_OBS_PENUH*Ts)).';
% C2b: observer orde minimum
%   xb(k) = Fo xb(k-1) + Lr y(k) + Go y(k-1) + Ho u(k-1)
Lr_place = place(Pbb.', Pab.', exp(POLE_OBS_MIN*Ts)).';
% gain dari firmware (pole -40,-44,-48,-52 dan -70,-80)
Lf_fw = [ 0.1702971   0.0189028;  13.7395521 -1.3373486;
          1.8150347   0.5604937; -31.5797670 16.9612328];
Lr_fw = [-36.1221454 -0.0133119; 445.8776182 50.5968783];
if PAKAI_GAIN_FIRMWARE
    Lf = Lf_fw;     Lr = Lr_fw;     sumber = 'firmware';
else
    Lf = Lf_place;  Lr = Lr_place;  sumber = 'place() MATLAB';
end
Fo = Pbb - Lr*Pab;
Go = Pba - Lr*Paa;
Ho = Gb  - Lr*Ga;

fprintf('\n================ OBSERVER (dipakai: gain %s) ================\n', sumber);
fprintf('Lf hasil place() =\n'); disp(Lf_place);
fprintf('Lr hasil place() =\n'); disp(Lr_place);
fprintf('Lf =\n'); disp(Lf);
fprintf('Pole observer penuh (s) : %s\n', mat2str((log(eig(Phi - Lf*C))/Ts).', 4));
fprintf('Lr =\n'); disp(Lr);
fprintf('Pole observer min (s)   : %s\n', mat2str((log(eig(Fo))/Ts).', 4));

% ---- prinsip separasi: pole gabungan = pole LQR U pole observer ----
% C2a: state [x; e], e = x - xh
Acl_f = [Phi - Gam*K,  Gam*K;
         zeros(4),     Phi - Lf*C];
fprintf('\n--- Prinsip separasi ---\n');
fprintf('Pole gabungan C2a (s)   : %s\n', mat2str(sort(log(eig(Acl_f))/Ts).', 4));
% C2b: state [x; eb], eb = x_b - xb
Kb = K(ib);
Acl_m = [Phi - Gam*K,  Gam*Kb;
         zeros(2,4),   Fo];
fprintf('Pole gabungan C2b (s)   : %s\n', mat2str(sort(log(eig(Acl_m))/Ts).', 4));

%% 6. CLOSED LOOP LINIER IDEAL ==========================================
% Plant diskret linier, tanpa saturasi/deadzone/jeda. theta0 = 3 deg.
% Observer mulai dari xh = [y1 0 y2 0] (kecepatan awal tidak diketahui).
T_sim = 4;
x0 = [0; 0; th0; 0];
lin = struct();
nm  = {'C1 beda mundur', 'C2a observer penuh', 'C2b observer min'};
for c = 1:3
    lin(c).o = sim_linier(c, Phi, Gam, C, K, Lf, Fo, Lr, Go, Ho, Ts, x0, T_sim);
end

figure('Name', '6. Closed loop linier', 'Color', 'w');
sty = {'b-', 'r--', 'g-.'};
lbl = {'\theta [deg]', 'x [cm]', 'F [N]', 'error \theta_{dot} [rad/s]'};
for c = 1:3
    o = lin(c).o;
    subplot(4,1,1); plot(o.t, rad2deg(o.x(:,3)), sty{c}, 'LineWidth', 1.3); hold on;
    subplot(4,1,2); plot(o.t, 100*o.x(:,1), sty{c}, 'LineWidth', 1.3); hold on;
    subplot(4,1,3); plot(o.t, o.u, sty{c}, 'LineWidth', 1.3); hold on;
    subplot(4,1,4); plot(o.t, o.x(:,4) - o.s(:,4), sty{c}, 'LineWidth', 1.3); hold on;
end
for i = 1:4, subplot(4,1,i); grid on; ylabel(lbl{i}); end
subplot(4,1,1); title('Closed loop linier ideal dari \theta_0 = 3^\circ'); legend(nm);
subplot(4,1,4); xlabel('t [s]'); xlim([0 1]);

%% 7. CLOSED LOOP NONLINIER REALISTIS ===================================
HW = struct('ALPHA_POS', ALPHA_POS, 'ALPHA_NEG', ALPHA_NEG, 'K_V_POS', K_V_POS, ...
            'K_V_NEG', K_V_NEG, 'DZ_FW', DZ_FW, 'DZ_TRUE', DZ_TRUE, ...
            'PWM_MAX', PWM_MAX, 'DELAY', DELAY, 'OD', OD, 'b_true', B_DES);
D_ = struct('K', K, 'Nbar', Nbar, 'Phi', Phi, 'Gam', Gam, 'C', C, 'Lf', Lf, ...
            'Fo', Fo, 'Lr', Lr, 'Go', Go, 'Ho', Ho, 'Ts', Ts);

fprintf('\n================ SIMULASI NONLINIER (jeda %d sampel, od %d, theta0 %g deg) ================\n', ...
        DELAY, OD, SPEC.theta0_deg);
fprintf('%-20s %-7s %8s %9s %8s %7s\n', 'controller', 'hasil', 'ts_th[s]', '|x|max[cm]', 'ts_x[s]', 'sat[%]');
nl = struct();
for c = 1:3
    nl(c).o = sim_nonlinier(c, D_, HW, P, th0, [], 6);
    m = metrik(nl(c).o, SPEC);
    fprintf('%-20s %-7s %8.2f %9.1f %8.2f %7.0f\n', nm{c}, status(m, SPEC), ...
            m.ts_th, 100*m.x_max, m.ts_x, 100*m.sat);
end

figure('Name', '7. Closed loop nonlinier', 'Color', 'w');
for c = 1:3
    o = nl(c).o;
    subplot(4,1,1); plot(o.t, rad2deg(o.th), sty{c}, 'LineWidth', 1.3); hold on;
    subplot(4,1,2); plot(o.t, 100*o.x, sty{c}, 'LineWidth', 1.3); hold on;
    subplot(4,1,3); stairs(o.t, o.pwm, sty{c}, 'LineWidth', 1.1); hold on;
    subplot(4,1,4); plot(o.t, o.thd_true - o.thd_hat, sty{c}, 'LineWidth', 1.1); hold on;
end
lbl2 = {'\theta [deg]', 'x [cm]', 'PWM', 'error \theta_{dot} [rad/s]'};
for i = 1:4, subplot(4,1,i); grid on; ylabel(lbl2{i}); end
subplot(4,1,1); title(sprintf('Closed loop nonlinier (deadzone, saturasi, jeda %d sampel, kuantisasi)', DELAY));
legend(nm);
subplot(4,1,1); yline(SPEC.th_band*[-1 1], 'k:', 'HandleVisibility', 'off');
subplot(4,1,2); yline(100*SPEC.x_max*[-1 1], 'k:', 'HandleVisibility', 'off');
subplot(4,1,4); xlabel('t [s]');

% referensi posisi cart 4 cm
figure('Name', '7. Referensi posisi', 'Color', 'w');
for c = 1:3
    o = sim_nonlinier(c, D_, HW, P, 0, [0.5 0.04], 8);
    subplot(2,1,1); plot(o.t, 100*o.x, sty{c}, 'LineWidth', 1.3); hold on;
    subplot(2,1,2); plot(o.t, rad2deg(o.th), sty{c}, 'LineWidth', 1.3); hold on;
end
subplot(2,1,1); plot(o.t, 100*o.r, 'k:'); grid on; ylabel('x [cm]');
title('Pelacakan referensi posisi cart r = 4 cm'); legend([nm, {'r'}], 'Location', 'southeast');
subplot(2,1,2); grid on; ylabel('\theta [deg]'); xlabel('t [s]');

%% 8. MARGIN KESTABILAN & KETAHANAN TERHADAP JEDA ======================
% Loop dipotong di input plant: L(z) = -Gc(z) Gp(z), Gc = kompensator y -> u
Gp = ss(Phi, Gam, C, zeros(2,1), Ts);
lo_all = cell(1,3);
fprintf('\n================ MARGIN (loop dipotong di input plant) ================\n');
fprintf('%-20s %-22s %10s %10s %14s\n', 'controller', 'rentang gain stabil', 'PM [deg]', 'wc [rad/s]', 'margin jeda');
for c = 1:3
    [Ac, Bc, Cc, Dc] = kompensator(c, D_, 0);
    Gc = ss(Ac, Bc, Cc, Dc, Ts);
    Lo = -Gc*Gp;
    % rentang gain stabil & margin jeda dari eigenvalue sistem diperluas
    kk = [linspace(0.05, 1, 400) linspace(1, 20, 800)];
    st = arrayfun(@(k) rho(loop_tertutup(c, D_, k, 0, 0)) < 1, kk);
    kst = kk(st);
    dmax = 0;
    while dmax < 20 && rho(loop_tertutup(c, D_, 1, dmax+1, 0)) < 1, dmax = dmax + 1; end
    S = allmargin(Lo);
    [pm, ip] = min(abs(S.PhaseMargin)); wc = S.PMFrequency(ip);
    fprintf('%-20s %5.2f - %5.2f (%+.1f/%+.1f dB) %8.1f %10.1f %7d smp (%d ms)\n', nm{c}, ...
            min(kst), max(kst), 20*log10(min(kst)), 20*log10(max(kst)), pm, wc, dmax, 10*dmax);
    lo_all{c} = Lo; %#ok<SAGROW>
end
fprintf('(Ada batas gain BAWAH karena plant tidak stabil open loop.)\n');

figure('Name', '8. Bode open loop L(z)', 'Color', 'w');
bode(lo_all{1}, 'b', lo_all{2}, 'r--', lo_all{3}, 'g-.', {0.5, pi/Ts}); grid on;
legend(nm); title('Bode loop gain L(z) = -G_c G_p (dipotong di input plant)');

figure('Name', '8. Nyquist L(z)', 'Color', 'w');
nyquist(lo_all{1}, 'b', lo_all{2}, 'r--', lo_all{3}, 'g-.'); grid on;
legend(nm); title('Nyquist L(z): butuh 1 lingkaran berlawanan jarum jam mengelilingi -1');

% jendela jeda plant yang stabil untuk beberapa nilai od (analitik, linier)
fprintf('\n--- Jeda plant yang masih stabil (analitik) ---\n');
for c = 2:3
    for od = [0 2 3 5]
        okd = [];
        for dp = 0:10
            if rho(loop_tertutup(c, D_, 1, dp, od)) < 1, okd(end+1) = dp; end %#ok<SAGROW>
        end
        fprintf('%-20s od = %d : jeda stabil [%s] sampel\n', nm{c}, od, num2str(okd));
    end
end
fprintf('%-20s        : jeda stabil 0..%d sampel\n', nm{1}, ...
        find(arrayfun(@(dp) rho(loop_tertutup(1, D_, 1, dp, 0)) >= 1, 0:20), 1) - 2);

% sapuan jeda pada simulasi nonlinier: od = 0 (tanpa kompensasi) dan od = jeda
for pakai_od = [false true]
    if pakai_od, ket = 'od = jeda'; else, ket = 'od = 0, tanpa kompensasi jeda'; end
    fprintf('\n--- Simulasi nonlinier vs jeda motor (%s) ---\n', ket);
    fprintf('%-6s | %-26s | %-26s | %-26s\n', 'jeda', nm{:});
    for dl = 0:6
        s = cell(1,3);
        for c = 1:3
            hw = HW; hw.DELAY = dl; hw.OD = dl*(c > 1)*pakai_od;
            m = metrik(sim_nonlinier(c, D_, hw, P, th0, [], 6), SPEC);
            s{c} = sprintf('%-6s ts=%4.2f sat=%3.0f%%', status(m, SPEC), m.ts_th, 100*m.sat);
        end
        fprintf('%-6d | %-26s | %-26s | %-26s\n', dl, s{:});
    end
end
fprintf('(C1 tidak memakai model input, jadi tidak terpengaruh od)\n');

fprintf('\nSelesai. Semua grafik ada di jendela figure.\n');

%% =====================================================================
%  FUNGSI LOKAL
%  =====================================================================
function dz = f_nl(z, F, P)
% Model nonlinier: z = [x; xd; th; thd]
    xd = z(2); th = z(3); thd = z(4);
    c = cos(th); s = sin(th);
    a11 = P.M1 + P.M2;  a12 = P.M2*P.L*c;
    r1  = F - P.b*xd + P.M2*P.L*thd^2*s;
    r2  = P.M2*P.g*P.L*s;
    det_ = a11*P.J - a12^2;
    dz = [xd; (P.J*r1 - a12*r2)/det_; thd; (a11*r2 - a12*r1)/det_];
end

function o = sim_linier(ctrl, Phi, Gam, C, K, Lf, Fo, Lr, Go, Ho, Ts, x0, T)
% Closed loop pada plant linier diskret (ideal).
    n = round(T/Ts);
    x = x0;  y = C*x;
    yprev = y;  xh = [y(1); 0; y(2); 0];  xb = [0; 0];  uprev = 0;
    o.t = (0:n-1)'*Ts;  o.x = zeros(n,4);  o.s = zeros(n,4);  o.u = zeros(n,1);
    for k = 1:n
        y = C*x;
        switch ctrl
            case 1, s = [y(1); (y(1)-yprev(1))/Ts; y(2); (y(2)-yprev(2))/Ts];
            case 2, s = xh;
            case 3, if k > 1, xb = Fo*xb + Lr*y + Go*yprev + Ho*uprev; end
                    s = [y(1); xb(1); y(2); xb(2)];
        end
        u = -K*s;
        if ctrl == 2, xh = (Phi - Lf*C)*xh + Lf*y + Gam*u; end
        o.x(k,:) = x.';  o.s(k,:) = s.';  o.u(k) = u;
        yprev = y;  uprev = u;
        x = Phi*x + Gam*u;
    end
end

function o = sim_nonlinier(ctrl, d, hw, P, theta0, rstep, T)
% Meniru firmware (controlStep + applyForce) pada plant nonlinier.
% rstep = [t_mulai, r] (kosong = tanpa referensi)
    Ts = d.Ts;  K = d.K;  P.b = hw.b_true;
    XQ = 4.2013e-5;  THQ = 2*pi/4000;              % resolusi encoder
    q  = @(v, s) round(v/s)*s;
    z  = [0; 0; theta0; 0];
    y  = [q(z(1),XQ); q(z(3),THQ)];
    xh = [y(1); 0; y(2); 0];  xb = [0; 0];  yprev = y;  first = true;
    pwm_buf = zeros(1, hw.DELAY + 1);              % jeda motor
    Fhist   = zeros(1, hw.OD + 1);                 % Fhist(1) = Fapp terbaru
    n = round(T/Ts);  h = Ts/10;
    f = {'t','x','th','pwm','F','thd_true','thd_hat','r','sat'};
    for i = 1:numel(f), o.(f{i}) = zeros(n,1); end
    o.jatuh = [];
    for k = 1:n
        t = (k-1)*Ts;
        r = 0; if ~isempty(rstep) && t >= rstep(1), r = rstep(2); end
        y = [q(z(1),XQ); q(z(3),THQ)];
        switch ctrl
            case 1, s = [y(1); (y(1)-yprev(1))/Ts; y(2); (y(2)-yprev(2))/Ts];
            case 2, s = xh;
            case 3
                if ~first, xb = d.Fo*xb + d.Lr*y + d.Go*yprev + d.Ho*Fhist(end); end
                s = [y(1); xb(1); y(2); xb(2)];
        end
        F = -K*s + d.Nbar*r;
        % applyForce: gaya -> PWM dengan kompensasi deadzone & saturasi
        if F >= 0, alpha = hw.ALPHA_POS; else, alpha = hw.ALPHA_NEG; end
        pw = F/alpha;  pwmax = hw.PWM_MAX - hw.DZ_FW;
        sat = abs(pw) > pwmax;  pw = max(min(pw, pwmax), -pwmax);
        if abs(pw) <= 0.5, cmd = 0; else, cmd = sign(pw)*(floor(abs(pw) + 0.5) + hw.DZ_FW); end
        Fapp = pw*alpha;
        Fhist = [Fapp, Fhist(1:end-1)];
        if ctrl == 2
            xh = (d.Phi - d.Lf*d.C)*xh + d.Lf*y + d.Gam*Fhist(end);
        end
        yprev = y;  first = false;
        % motor: jeda + deadzone sebenarnya + asimetri
        pwm_buf = [pwm_buf(2:end), cmd];  pwm_act = pwm_buf(1);
        if pwm_act >= 0, kv = hw.K_V_POS; else, kv = hw.K_V_NEG; end
        Ftrue = kv*hw.b_true*sign(pwm_act)*max(abs(pwm_act) - hw.DZ_TRUE, 0);
        o.t(k) = t; o.x(k) = z(1); o.th(k) = z(3); o.pwm(k) = cmd; o.F(k) = Fapp;
        o.thd_true(k) = z(4); o.thd_hat(k) = s(4); o.r(k) = r; o.sat(k) = sat;
        for j = 1:10                                % RK4, 10 sub-langkah per Ts
            k1 = f_nl(z, Ftrue, P);          k2 = f_nl(z + h/2*k1, Ftrue, P);
            k3 = f_nl(z + h/2*k2, Ftrue, P); k4 = f_nl(z + h*k3, Ftrue, P);
            z = z + h/6*(k1 + 2*k2 + 2*k3 + k4);
        end
        if abs(z(3)) > deg2rad(25) || abs(z(1)) > 0.10   % batas firmware
            o.jatuh = t;
            for i = 1:numel(f), o.(f{i}) = o.(f{i})(1:k); end
            return
        end
    end
end

function m = metrik(o, SPEC)
    if ~isempty(o.jatuh)
        m = struct('stabil', false, 'ts_th', inf, 'x_max', inf, 'ts_x', inf, 'sat', 1);
        return
    end
    th = rad2deg(o.th);  ex = o.x - o.r;
    m.stabil = true;
    m.ts_th  = settle(o.t, th, SPEC.th_band);
    m.x_max  = max(abs(ex));
    m.ts_x   = settle(o.t, ex, SPEC.x_band);
    m.sat    = mean(o.sat);
end

function ts = settle(t, e, band)
    bad = find(abs(e) > band, 1, 'last');
    if isempty(bad), ts = 0;
    elseif bad < numel(t), ts = t(bad) + (t(2) - t(1));
    else, ts = inf;
    end
end

function s = status(m, SPEC)
    if ~m.stabil, s = 'JATUH';
    elseif m.ts_th <= SPEC.ts_th && m.x_max <= SPEC.x_max && m.ts_x <= SPEC.ts_x && m.sat <= SPEC.sat_max
        s = 'LOLOS';
    else, s = 'stabil';
    end
end

function [Ac, Bc, Cc, Dc] = kompensator(ctrl, d, od)
% Kompensator diskret y(2) -> u(1):  xc+ = Ac xc + Bc y,  u = Cc xc + Dc y
% od = tunda input u di observer (sampel)
    K = d.K;  Ts = d.Ts;
    switch ctrl
        case 1   % beda mundur: xc = y(k-1)
            Ac = zeros(2);  Bc = eye(2);
            Cc = [K(2)/Ts, K(4)/Ts];
            Dc = -[K(1) + K(2)/Ts, K(3) + K(4)/Ts];
        case 2   % observer penuh: xc = [xh; buffer u(k-1..k-od)]
            n = 4 + od;
            Ac = zeros(n);  Bc = zeros(n,2);  Cc = zeros(1,n);  Cc(1:4) = -K;
            Ac(1:4,1:4) = d.Phi - d.Lf*d.C;  Bc(1:4,:) = d.Lf;
            if od == 0
                Ac(1:4,1:4) = Ac(1:4,1:4) - d.Gam*K;
            else
                Ac(1:4, 4+od) = d.Gam;
                Ac(5, 1:4) = -K;
                for i = 2:od, Ac(4+i, 4+i-1) = 1; end
            end
            Dc = zeros(1,2);
        case 3   % observer min: xc = [xb(k-1); y(k-1); u(k-1..k-1-od)]
            nb = od + 1;  n = 4 + nb;
            Ka = K([1 3]);  Kb = K([2 4]);
            Mx = zeros(2,n);  Mx(:,1:2) = d.Fo;  Mx(:,3:4) = d.Go;  Mx(:,4+nb) = d.Ho;
            Cc = -Kb*Mx;  Dc = -(Ka + Kb*d.Lr);
            Ac = zeros(n);  Bc = zeros(n,2);
            Ac(1:2,:) = Mx;  Bc(1:2,:) = d.Lr;
            Bc(3:4,:) = eye(2);
            Ac(5,:) = Cc;  Bc(5,:) = Dc;
            for i = 2:nb, Ac(4+i, 4+i-1) = 1; end
    end
end

function Acl = loop_tertutup(ctrl, d, kgain, dpl, od)
% Matriks loop tertutup: plant (dengan jeda input dpl sampel) + kompensator,
% gain kgain disisipkan di input plant.
    [Ac, Bc, Cc, Dc] = kompensator(ctrl, d, od);
    n = 4 + dpl;
    Ap = zeros(n);  Bp = zeros(n,1);  Cp = zeros(2,n);
    Ap(1:4,1:4) = d.Phi;  Cp(:,1:4) = d.C;
    if dpl == 0
        Bp(1:4) = d.Gam;
    else
        Ap(1:4, 4+dpl) = d.Gam;  Bp(5) = 1;
        for i = 2:dpl, Ap(4+i, 4+i-1) = 1; end
    end
    Acl = [Ap + kgain*Bp*Dc*Cp, kgain*Bp*Cc;
           Bc*Cp,               Ac];
end

function r = rho(A)
    r = max(abs(eig(A)));
end