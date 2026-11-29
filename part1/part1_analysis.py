"""Part 1b: photon transfer analysis from one exposure sweep.
Usage: python part1_analysis.py sweep.npz [lux] [fnum]  -> linearity.png, snr.png, ptc.png, printed results"""
import os
import sys
try:
    import numpy as np
except ModuleNotFoundError:
    _p314 = r"C:\Program Files\Python314\python.exe"
    if os.path.exists(_p314) and os.path.normcase(sys.executable) != os.path.normcase(_p314):
        import subprocess
        raise SystemExit(subprocess.call([_p314, *sys.argv]))
    raise
import matplotlib
if "MPLBACKEND" not in os.environ and not sys.stdout.isatty():
    matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))

FS = 1023                 # full-scale DN of the captured data (1023 for 10-bit, 4095 for 12-bit, 255 if 8-bit)
# QE chain inputs: (value, relative uncertainty). State each in the report.
LUX   = (350.0, 0.10)     # <-- measured illuminance on target (lx); override via CLI arg 2 or edit here
REFL  = (0.85, 0.07)      # white printer paper diffuse reflectance
FNUM  = (2.8, 0.05)       # <-- lens f-number (f/2.8 default); override via CLI arg 3 or edit here
TRANS = (0.90, 0.05)      # lens transmission
EFF   = (300., 0.15)      # luminous efficacy of radiation, lm/W (white LED ~280-330; halogen ~20)
LAM   = (550e-9, 0.08)    # effective wavelength, m
PITCH = 7.4e-6            # CMV300 pixel pitch (datasheet)

if len(sys.argv) > 2:
    LUX = (float(sys.argv[2]), LUX[1])
if len(sys.argv) > 3:
    FNUM = (float(sys.argv[3]), FNUM[1])

d = np.load(sys.argv[1]); t = d['exp_us']
n, h, w = d['A'].shape
roi = np.s_[h // 2 - 50:h // 2 + 50, w // 2 - 50:w // 2 + 50]
A, B = d['A'][:, roi[0], roi[1]].astype(float), d['B'][:, roi[0], roi[1]].astype(float)
dA, dB = d['dA'][roi].astype(float), d['dB'][roi].astype(float)

if A.max() > 1023.5 and FS == 1023:
    FS = 4095

mean = ((A + B) / 2).mean((1, 2))
tn = (A - B).std((1, 2)) / np.sqrt(2)          # temporal: read + shot (fixed pattern cancels)
sp = ((A + B) / 2).std((1, 2))                 # spatial: temporal/sqrt2 + fixed pattern
dark = (dA + dB).mean() / 2
S, var = mean - dark, tn**2

isat = int(np.argmax(var)); FW_DN = S[isat]    # variance peaks at onset of clipping
lin = np.arange(n) < isat

# 1. Linearity
p = np.polyfit(t[lin], mean[lin], 1); fit = np.polyval(p, t)
r2 = 1 - ((mean[lin] - fit[lin])**2).sum() / ((mean[lin] - mean[lin].mean())**2).sum()
dev = (mean - fit) / FS * 100; iw = np.flatnonzero(lin)[np.argmax(abs(dev[lin]))]
fig, ax = plt.subplots()
ax.errorbar(t, mean, tn, fmt='o', label='mean DN'); ax.plot(t, fit, '-', label=f'fit, R²={r2:.5f}')
ax.plot(t, sp, 's', label='spatial spread'); ax.plot(t, tn, '^', label='temporal noise')
ax.set(xlabel='exposure (µs)', ylabel='DN', yscale='log', title='Linearity'); ax.legend()
fig.tight_layout()
fig.savefig(os.path.join(HERE, 'linearity.png'), dpi=150)
plt.close(fig)

# 3. Conversion gain (photon transfer): var = S/K + read^2 over the shot-limited region
shot = lin & (S > 0.05 * FW_DN) & (S < 0.8 * FW_DN)
(slope, icpt), cov = np.polyfit(S[shot], var[shot], 1, cov=True)
K, K_rel = 1 / slope, np.sqrt(cov[0, 0]) / slope
rn_DN = np.sqrt(max(icpt, 0)); rn_dark_DN = (dA - dB).std() / np.sqrt(2)
fig, ax = plt.subplots()
ax.plot(S, var, 'o', label='temporal variance'); ax.plot(S[shot], var[shot], 'o', label='fit region')
ss = np.linspace(0, FW_DN, 100); ax.plot(ss, slope * ss + icpt, '-', label=f'K = {K:.3f} e⁻/DN')
ax.axvline(FW_DN, ls='--', c='k', label=f'full well {FW_DN:.0f} DN')
ax.set(xlabel='mean signal (DN, dark subtracted)', ylabel='variance (DN²)', title='Photon transfer')
ax.legend(); fig.tight_layout(); fig.savefig(os.path.join(HERE, 'ptc.png'), dpi=150)
plt.close(fig)

# 2. SNR
snr = np.where(S > 0, S / tn, np.nan); ip = int(np.nanargmax(snr))
Sx = K * rn_dark_DN**2                         # shot var (S/K) = read var
fig, ax = plt.subplots()
ax.loglog(S[S > 0], snr[S > 0], 'o', label='measured')
ss = np.geomspace(max(S[S > 0].min(), 1e-1), FW_DN, 200)
ax.loglog(ss, ss / np.sqrt(ss / K + rn_dark_DN**2), '-', label='read + shot model')
ax.axvline(Sx, ls='--', c='k', label=f'read/shot crossover {Sx:.1f} DN')
ax.axvspan(ss[0], Sx, alpha=.1, color='r', label='read-noise limited (slope 1)')
ax.axvspan(Sx, FW_DN, alpha=.1, color='g', label='shot-noise limited (slope 1/2)')
ax.set(xlabel='mean signal (DN)', ylabel='SNR', title='SNR vs signal'); ax.legend()
fig.tight_layout(); fig.savefig(os.path.join(HERE, 'snr.png'), dpi=150)
plt.close(fig)

# 4. Dynamic range
FW_e, rn_e, rn_dark_e = FW_DN * K, rn_DN * K, rn_dark_DN * K
DR = FW_e / rn_dark_e

# 5. QE at the point nearest half full well
iq = int(np.argmin(abs(np.where(lin, S, np.inf) - FW_DN / 2)))
qe = rel = None
if LUX[0] and FNUM[0]:
    Lum = LUX[0] * REFL[0] / np.pi
    E_img = np.pi * Lum * TRANS[0] / (4 * FNUM[0]**2)
    irr = E_img / EFF[0]
    Eph = 6.626e-34 * 2.998e8 / LAM[0]
    phot = irr * PITCH**2 / Eph * t[iq] * 1e-6
    qe = S[iq] * K / phot
    rel = np.sqrt(LUX[1]**2 + REFL[1]**2 + TRANS[1]**2 + EFF[1]**2 + LAM[1]**2 + (2 * FNUM[1])**2 + K_rel**2)

print(f"""ROI 100x100 at centre, full-scale {FS} DN, dark offset {dark:.2f} DN
LINEARITY  slope {p[0]:.4f} DN/us, R^2 {r2:.6f}, max deviation {dev[iw]:+.2f}% FS at {t[iw]:.1f} us
           temporal noise follows sqrt(signal); spatial spread grows ~linearly (PRNU fixed pattern)
SNR        peak {snr[ip]:.1f} = {20*np.log10(snr[ip]):.1f} dB at {t[ip]:.1f} us; read/shot crossover {Sx:.1f} DN
GAIN       K = {K:.4f} e-/DN (+-{K_rel:.1%}), fit points {shot.sum()}
READ NOISE PTC intercept {rn_DN:.3f} DN = {rn_e:.2f} e- | dark frames {rn_dark_DN:.3f} DN = {rn_dark_e:.2f} e-
FULL WELL  {FW_DN:.0f} DN = {FW_e:.0f} e- (at {t[isat]:.1f} us)
DYN RANGE  {DR:.0f}:1 = {20*np.log10(DR):.1f} dB (dark-frame read noise)""")
print(f'QE         {qe:.3f} +- {qe*rel:.3f} (rel {rel:.0%}) at {t[iq]:.1f} us, {S[iq]*K:.0f} e- (LUX={LUX[0]} lx, f/{FNUM[0]})' if qe
      else 'QE         set LUX and FNUM at the top of this file')
np.savez(os.path.join(HERE, 'analysis.npz'), t=t, mean=mean, tn=tn, sp=sp, S=S, var=var, K=K, rn_dark_e=rn_dark_e, FW_e=FW_e)
