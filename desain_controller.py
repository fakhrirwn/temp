"""
desain_controller.py  -  Desain LQR + observer inverted pendulum (TUBES EL4031)

Alur (sesuai aturan tubes):
  1. Model plant: nonlinier (Lagrange, dokumen kelompok) -> linier (theta = 0) -> diskret (ZOH)
     Cart dimodelkan dari hasil uji step: perilakunya hampir sumber kecepatan
     (konstanta waktu < 10 ms), jadi b desain dibuat besar dan
     ALPHA (N/PWM) per arah = (kecepatan per PWM) x b.
  2. Spesifikasi kinerja -> bobot Q, R (aturan Bryson, lalu disetel).
  3. Controller 1: LQR, kecepatan dari beda mundur.
     Controller 2: LQR + observer orde penuh (2a) / orde minimum (2b).
  4. Simulasi nonlinier dengan: saturasi PWM, deadzone motor, jeda motor,
     resolusi encoder, kompensasi deadzone firmware. Cek terhadap spesifikasi,
     termasuk ketahanan terhadap b dan jeda.
  5. Cetak blok firmware (bagian 3 dan 5).

Install : py -m pip install numpy scipy matplotlib
Jalankan: py desain_controller.py            (desain + cek spesifikasi + blok firmware)
          py desain_controller.py --plot     (juga tampilkan grafik)
"""
import sys
import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete, place_poles

# =============================== PARAMETER ===============================
# --- plant (dokumen penurunan, tabel bagian 1) ---
M1, M2, L, g = 0.32, 0.175, 0.16, 9.81
I = M2 * L**2 / 3                     # batang seragam (asumsi dokumen)
J = I + M2 * L**2                     # inersia terhadap pivot

# --- hasil identifikasi (uji step 9 Des, 6 percobaan dari tengah rel) ---
K_V_POS = 0.002327    # kecepatan cart per PWM di atas deadzone, arah + [m/s/PWM]
K_V_NEG = 0.001514    # idem arah -  (arah kiri ~35% lebih lemah)
DZ_TRUE = 140         # deadzone motor "sebenarnya" untuk simulasi (statis ~130, kinetik ~150)
DELAY   = 2           # jeda motor [sampel] untuk simulasi (data: 20-50 ms sebelum bergerak)

# --- desain ---
Ts = 0.01
B_DESIGN = 50.0       # [N.s/m] b besar ~ sumber kecepatan (M/b = 10 ms)
ALPHA_POS = K_V_POS * B_DESIGN   # [N/PWM] untuk firmware
ALPHA_NEG = K_V_NEG * B_DESIGN
DZ_FW_POS, DZ_FW_NEG = 140, 140  # kompensasi deadzone di firmware (hasil penyetelan)
PWM_MAX = 255

# --- spesifikasi kinerja ---
SPEC = dict(theta0_deg=3.0,    # harus stabil dari simpangan awal ini
            th_band_deg=0.5,   # theta dianggap settle jika |theta| <= ini
            ts_th=1.5,         # [s] settling time theta maksimum
            x_max=0.05,        # [m] simpangan cart maksimum
            x_band=0.005,      # [m] cart dianggap kembali jika |x - r| <= ini
            ts_x=4.0,          # [s] waktu cart kembali maksimum
            sat_max=0.10)      # fraksi sampel PWM saturasi maksimum

# --- bobot LQR: aturan Bryson  q_i = 1/(nilai maks)^2, lalu dikali faktor setel ---
X_MAX, XD_MAX = SPEC["x_max"], K_V_NEG * (PWM_MAX - DZ_FW_NEG)   # v maks arah lemah
TH_MAX, THD_MAX = np.radians(SPEC["theta0_deg"]), 0.5
F_MAX = ALPHA_NEG * (PWM_MAX - DZ_FW_NEG)
W_X, W_TH, W_R = 0.3, 0.3, 1.0        # faktor setel (hasil penyetelan 162 kombinasi)

# --- pole observer (bidang s, rad/s) ---
POLE_OBS_PENUH = [-40, -44, -48, -52]
POLE_OBS_MIN = [-40, -45]
# ==========================================================================


def model(b):
    """Model linier kontinu (dokumen bagian 6) dan diskret ZOH (bagian 7)."""
    D = (M1 + M2) * J - (M2 * L)**2
    A = np.array([[0, 1, 0, 0],
                  [0, -J * b / D, -M2**2 * g * L**2 / D, 0],
                  [0, 0, 0, 1],
                  [0, M2 * L * b / D, (M1 + M2) * M2 * g * L / D, 0]])
    B = np.array([[0], [J / D], [0], [-M2 * L / D]])
    C = np.array([[1, 0, 0, 0], [0, 0, 1, 0]], float)
    Phi, Gam, *_ = cont2discrete((A, B, C, np.zeros((2, 1))), Ts, method="zoh")
    return A, B, C, Phi, Gam


def bobot(w_x=None, w_th=None, w_r=None):
    w_x = W_X if w_x is None else w_x
    w_th = W_TH if w_th is None else w_th
    w_r = W_R if w_r is None else w_r
    Q = np.diag([w_x / X_MAX**2, 1 / XD_MAX**2, w_th / TH_MAX**2, 1 / THD_MAX**2])
    R = np.array([[w_r / F_MAX**2]])
    return Q, R


def desain(Q=None, R=None, pole_penuh=None, pole_min=None, b=B_DESIGN):
    if Q is None:
        Q, R = bobot()
    A, B, C, Phi, Gam = model(b)
    P = solve_discrete_are(Phi, Gam, Q, R)
    K = np.linalg.solve(R + Gam.T @ P @ Gam, Gam.T @ P @ Phi).ravel()
    # observer orde penuh (prediction): xh(k+1) = (Phi - Lf C) xh + Lf y + Gam u
    zp = np.exp(np.array(pole_penuh or POLE_OBS_PENUH, float) * Ts)
    Lf = place_poles(Phi.T, C.T, zp).gain_matrix.T
    # observer orde minimum untuk [xdot, thetadot]
    ia, ib = [0, 2], [1, 3]
    Paa, Pab = Phi[np.ix_(ia, ia)], Phi[np.ix_(ia, ib)]
    Pba, Pbb = Phi[np.ix_(ib, ia)], Phi[np.ix_(ib, ib)]
    zm = np.exp(np.array(pole_min or POLE_OBS_MIN, float) * Ts)
    Lr = place_poles(Pbb.T, Pab.T, zm).gain_matrix.T
    return dict(A=A, B=B, C=C, Phi=Phi, Gam=Gam, Q=Q, R=R, K=K, Nbar=K[0],
                Lf=Lf, PhiLC=Phi - Lf @ C, Lr=Lr, Fo=Pbb - Lr @ Pab,
                Go=Pba - Lr @ Paa, Ho=Gam[ib, :] - Lr @ Gam[ia, :])


# ------------------------- plant nonlinier -------------------------
def f_nl(z, F, b):
    x, xd, th, thd = z
    c, s = np.cos(th), np.sin(th)
    a11, a12 = M1 + M2, M2 * L * c
    r1 = F - b * xd + M2 * L * thd**2 * s
    r2 = M2 * g * L * s
    det = a11 * J - a12 * a12
    return np.array([xd, (J * r1 - a12 * r2) / det, thd, (a11 * r2 - a12 * r1) / det])


def simulasi(d, ctrl, theta0_deg=None, r_step=None, T=6.0, b_true=B_DESIGN,
             delay=DELAY, dz_true=DZ_TRUE, dz_fw=(DZ_FW_POS, DZ_FW_NEG)):
    """Meniru firmware (controlStep + applyForce) pada plant nonlinier.
    r_step = (t_mulai, r): referensi posisi cart berubah pada t_mulai."""
    theta0 = np.radians(SPEC["theta0_deg"] if theta0_deg is None else theta0_deg)
    K, Nbar = d["K"], d["Nbar"]
    q = lambda v, s: np.round(v / s) * s
    XQ, THQ = 4.2013e-5, 2 * np.pi / 4000
    z = np.array([0.0, 0.0, theta0, 0.0])
    y = np.array([q(z[0], XQ), q(z[2], THQ)])
    xh = np.array([y[0], 0, y[1], 0.0]); xb = np.zeros(2)
    yprev = y.copy(); uprev = 0.0; first = True
    pwm_buf = [0] * (delay + 1)
    n = int(T / Ts); h = Ts / 10
    out = {k: np.zeros(n) for k in ("t", "x", "th", "pwm", "F", "xd_hat", "thd_hat", "r", "sat")}
    jatuh = None
    for k in range(n):
        t = k * Ts
        r = r_step[1] if (r_step and t >= r_step[0]) else 0.0
        y = np.array([q(z[0], XQ), q(z[2], THQ)])
        if ctrl == 1:
            s = np.array([y[0], (y[0] - yprev[0]) / Ts, y[1], (y[1] - yprev[1]) / Ts])
        elif ctrl == 2:
            s = xh.copy()
        else:
            if not first:
                xb = d["Fo"] @ xb + d["Lr"] @ y + d["Go"] @ yprev + d["Ho"].ravel() * uprev
            s = np.array([y[0], xb[0], y[1], xb[1]])
        F = -K @ s + Nbar * r
        # applyForce (firmware): gaya -> PWM dengan ALPHA & kompensasi deadzone per arah
        alpha = ALPHA_POS if F >= 0 else ALPHA_NEG
        dzf = dz_fw[0] if F >= 0 else dz_fw[1]
        pw = F / alpha; pwmax = PWM_MAX - dzf
        sat = abs(pw) > pwmax; pw = np.clip(pw, -pwmax, pwmax)
        cmd = 0 if abs(pw) <= 0.5 else int(np.sign(pw) * (int(abs(pw) + 0.5) + dzf))
        Fapp = pw * alpha
        if ctrl == 2:
            xh = d["PhiLC"] @ xh + d["Lf"] @ y + d["Gam"].ravel() * Fapp
        yprev, uprev, first = y, Fapp, False
        # motor: jeda + deadzone sebenarnya + gaya sebenarnya
        pwm_buf.append(cmd); pwm_act = pwm_buf.pop(0)
        k_v = K_V_POS if pwm_act >= 0 else K_V_NEG
        F_true = k_v * b_true * np.sign(pwm_act) * max(abs(pwm_act) - dz_true, 0)
        for _ in range(10):
            k1 = f_nl(z, F_true, b_true); k2 = f_nl(z + h / 2 * k1, F_true, b_true)
            k3 = f_nl(z + h / 2 * k2, F_true, b_true); k4 = f_nl(z + h * k3, F_true, b_true)
            z = z + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        for key, val in zip(out, (t, z[0], z[2], cmd, Fapp, s[1], s[3], r, sat)):
            out[key][k] = val
        if abs(z[2]) > np.radians(25) or abs(z[0]) > 0.10:      # batas firmware
            jatuh = t
            for key in out: out[key] = out[key][:k + 1]
            break
    out["jatuh"] = jatuh
    return out


def metrik(o):
    """Metrik spesifikasi dari satu hasil simulasi."""
    if o["jatuh"] is not None:
        return dict(stabil=False, ts_th=np.inf, x_max=np.inf, ts_x=np.inf, sat=1.0)
    t, x, th, r = o["t"], o["x"], np.degrees(o["th"]), o["r"]
    def settle(err, band):
        bad = np.where(np.abs(err) > band)[0]
        return 0.0 if len(bad) == 0 else (t[bad[-1]] + Ts if bad[-1] < len(t) - 1 else np.inf)
    return dict(stabil=True, ts_th=settle(th, SPEC["th_band_deg"]),
                x_max=np.max(np.abs(x - r)), ts_x=settle(x - r, SPEC["x_band"]),
                sat=float(np.mean(o["sat"])))


def lolos(m):
    return (m["stabil"] and m["ts_th"] <= SPEC["ts_th"] and m["x_max"] <= SPEC["x_max"]
            and m["ts_x"] <= SPEC["ts_x"] and m["sat"] <= SPEC["sat_max"])


def fm(M):
    M = np.atleast_2d(M)
    return "{" + ", ".join("{" + ", ".join(f"{v:.7f}f" for v in row) + "}" for row in M) + "}"


def blok_firmware(d):
    K = d["K"]; Q = np.diag(d["Q"]); R = d["R"][0, 0]
    return "\n".join([
        "// ---- BAGIAN 3 (aktuator) ----",
        f"const float ALPHA_POS    = {ALPHA_POS:.5f}f;  // N/PWM arah + (= {K_V_POS} m/s/PWM x b {B_DESIGN:g})",
        f"const float ALPHA_NEG    = {ALPHA_NEG:.5f}f;  // N/PWM arah -",
        f"const int   PWM_DZ_POS   = {DZ_FW_POS};",
        f"const int   PWM_DZ_NEG   = {DZ_FW_NEG};",
        "// ---- BAGIAN 5 (gain) ----",
        f"// desain kelompok: LQR Q=diag({', '.join(f'{v:.4g}' for v in Q)}) R={R:.4g},"
        f" b={B_DESIGN:g}, observer {POLE_OBS_PENUH} / {POLE_OBS_MIN}",
        f"const float Ts = {Ts:.4f}f;",
        "const float K[4] = {" + ", ".join(f"{v:.6f}f" for v in K) + "};  // [x xdot th thdot]",
        "const float kI = 0.000000f;",
        f"const float Nbar = {d['Nbar']:.6f}f;",
        f"const float PhiLC[4][4] = {fm(d['PhiLC'])};",
        f"const float Lf[4][2] = {fm(d['Lf'])};",
        f"const float Gam[4][1] = {fm(d['Gam'])};",
        f"const float Fo[2][2] = {fm(d['Fo'])};",
        f"const float Lr[2][2] = {fm(d['Lr'])};",
        f"const float Go[2][2] = {fm(d['Go'])};",
        f"const float Ho[2][1] = {fm(d['Ho'])};"])


def ringkasan(d):
    sp = lambda zz: np.sort_complex(np.log(np.asarray(zz, complex)) / Ts)
    print("=== MODEL (b desain = %g N.s/m) ===" % B_DESIGN)
    print("A =\n", np.round(d["A"], 4)); print("B =", np.round(d["B"].ravel(), 4))
    print("pole open-loop (s):", np.round(sp(np.linalg.eigvals(d["Phi"])), 3))
    print("\n=== DESAIN LQR ===")
    print("Q =", np.round(np.diag(d["Q"]), 4), " R =", np.round(d["R"][0, 0], 5))
    print("K =", np.round(d["K"], 4))
    print("pole loop tertutup (s):", np.round(sp(np.linalg.eigvals(d["Phi"] - d["Gam"] @ d["K"][None, :])), 3))
    print("pole observer penuh (s):", np.round(sp(np.linalg.eigvals(d["PhiLC"])), 2))
    print("pole observer min   (s):", np.round(sp(np.linalg.eigvals(d["Fo"])), 2))


if __name__ == "__main__":
    np.set_printoptions(suppress=True)
    d = desain()
    ringkasan(d)
    print("\n=== CEK SPESIFIKASI (nominal: b=%g, jeda %d sampel, theta0=%g deg) ===" %
          (B_DESIGN, DELAY, SPEC["theta0_deg"]))
    for c, nama in [(1, "C1 beda mundur"), (2, "C2a observer penuh"), (3, "C2b observer min")]:
        m = metrik(simulasi(d, c))
        print(f"{nama:20s}: {'LOLOS' if lolos(m) else 'GAGAL'} | ts_th={m['ts_th']:.2f}s "
              f"|x|maks={100*m['x_max']:.1f}cm ts_x={m['ts_x']:.2f}s sat={100*m['sat']:.0f}%")
    print("\n=== TEMPEL KE FIRMWARE ===\n")
    print(blok_firmware(d))
    if "--plot" in sys.argv:
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, 1, sharex=True, figsize=(8, 7))
        for c, nama in [(1, "C1"), (2, "C2a"), (3, "C2b")]:
            o = simulasi(d, c)
            ax[0].plot(o["t"], np.degrees(o["th"]), label=nama)
            ax[1].plot(o["t"], 100 * o["x"], label=nama)
            ax[2].plot(o["t"], o["pwm"], label=nama)
        for a, lab in zip(ax, ["theta [deg]", "x [cm]", "PWM"]):
            a.set_ylabel(lab); a.grid(alpha=.3)
        ax[0].legend(); ax[2].set_xlabel("t [s]"); plt.tight_layout(); plt.show()