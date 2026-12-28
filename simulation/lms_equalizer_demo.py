"""
Adaptive LMS equalizer demo for the STM32 digital stethoscope (simulation).

Part A  Calibration-mode equalizer (classic LMS equalizer):
        a KNOWN training signal is played into the chest piece; NLMS learns the
        inverse of (chest piece + tubing + MAX9814) so the overall response is flat.
        Weights are then frozen and used as a fixed FIR equalizer during auscultation.

Part B  ECG-referenced adaptive enhancement:
        no clean reference exists during real use, so the desired signal d[n] is an
        R-peak-synchronised template (running average of past beats). NLMS pushes the
        live microphone signal toward it.  Note: this removes noise, it does NOT undo
        the channel colouring (the template contains the same colouring).

All signals are synthetic. Run:  python lms_equalizer_demo.py
"""
import numpy as np
from scipy import signal
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

rng = np.random.default_rng(1)
FS = 2000.0                      # Hz, mic channel rate needed for >250 Hz content


def nlms(x, d, n_taps, mu=0.5, eps=1e-6):
    """Normalised LMS. Returns output y, error e, final weights w."""
    w = np.zeros(n_taps)
    buf = np.zeros(n_taps)
    y = np.zeros_like(x)
    e = np.zeros_like(x)
    for n in range(len(x)):
        buf[1:] = buf[:-1]
        buf[0] = x[n]
        y[n] = w @ buf
        e[n] = d[n] - y[n]
        w += (mu / (eps + buf @ buf)) * e[n] * buf
    return y, e, w


# ---------------------------------------------------------------------------
# Channel model: chest piece + tube + MAX9814 (assumed, for demonstration)
#   - 30 Hz high-pass (coupling caps / diaphragm)
#   - resonance at 110 Hz (tube/air cavity), +8 dB
#   - 2nd-order low-pass at 250 Hz (tubing roll-off)
# ---------------------------------------------------------------------------
def peaking(f0, gain_db, q, fs):
    a = 10 ** (gain_db / 40)
    w0 = 2 * np.pi * f0 / fs
    al = np.sin(w0) / (2 * q)
    b = [1 + al * a, -2 * np.cos(w0), 1 - al * a]
    aa = [1 + al / a, -2 * np.cos(w0), 1 - al / a]
    return np.array(b) / aa[0], np.array(aa) / aa[0]

hp_b, hp_a = signal.butter(1, 30, "high", fs=FS)
pk_b, pk_a = peaking(110, 8, 2.0, FS)
lp_b, lp_a = signal.butter(2, 250, "low", fs=FS)

def channel(x):
    return signal.lfilter(lp_b, lp_a, signal.lfilter(pk_b, pk_a, signal.lfilter(hp_b, hp_a, x)))

# ===========================================================================
# PART A: calibration-mode LMS equalizer
# ===========================================================================
N_A = int(20 * FS)
band_b, band_a = signal.butter(4, [20, 500], "band", fs=FS)
train = signal.lfilter(band_b, band_a, rng.standard_normal(N_A))   # known training signal
train /= np.std(train)
received = channel(train)
received += 10 ** (-30 / 20) * np.std(received) * rng.standard_normal(N_A)   # 30 dB SNR

TAPS_A, DELAY = 96, 24
desired = np.concatenate([np.zeros(DELAY), train[:-DELAY]])         # x[n - delay]
yA, eA, wA = nlms(received, desired, TAPS_A, mu=0.2)

mse_db = 10 * np.log10(np.convolve(eA**2, np.ones(400) / 400, "same") + 1e-12)
f, Hc = signal.freqz(np.convolve(np.convolve(lp_b, pk_b), hp_b),
                     np.convolve(np.convolve(lp_a, pk_a), hp_a), 4096, fs=FS)
_, He = signal.freqz(wA, 1, 4096, fs=FS)

fig, ax = plt.subplots(1, 2, figsize=(13, 4.5))
ax[0].plot(np.arange(N_A) / FS, mse_db, lw=0.8)
ax[0].set(title="A) NLMS equalizer learning curve", xlabel="time (s)", ylabel="error power (dB)")
ax[0].grid(alpha=.3)
band = (f >= 20) & (f <= 500)
for H, lab in [(Hc, "channel (chest piece+mic)"), (He, "learned equalizer"), (Hc * He, "channel x equalizer")]:
    ax[1].plot(f, 20 * np.log10(np.abs(H) + 1e-9), label=lab)
ax[1].axvspan(20, 500, color="grey", alpha=.08, label="training band")
ax[1].set(xlim=(0, 700), ylim=(-30, 20), title="A) Frequency responses", xlabel="Hz", ylabel="dB")
ax[1].legend(); ax[1].grid(alpha=.3)
fig.tight_layout(); fig.savefig("A_calibration_equalizer.png", dpi=130)
ripple_before = np.ptp(20 * np.log10(np.abs(Hc[band])))
ripple_after = np.ptp(20 * np.log10(np.abs((Hc * He)[band])))

# ===========================================================================
# PART B: ECG-referenced adaptive enhancement
# ===========================================================================
T = 40.0
N = int(T * FS)
t = np.arange(N) / FS
# beat times: 72 bpm with respiratory + random variability
r_times, tt = [], 0.5
while tt < T - 1:
    r_times.append(tt)
    tt += 60 / 72 * (1 + 0.04 * np.sin(2 * np.pi * 0.25 * tt) + 0.02 * rng.standard_normal())
r_times = np.array(r_times)

def gauss(c, w, a):
    return a * np.exp(-0.5 * ((t - c) / w) ** 2)

ecg = np.zeros(N)
pcg = np.zeros(N)
for i, r in enumerate(r_times):
    rr = r_times[i + 1] - r if i + 1 < len(r_times) else 0.83
    ecg += gauss(r - 0.16, 0.025, 0.15) + gauss(r - 0.02, 0.008, -0.1) + gauss(r, 0.010, 1.0) \
         + gauss(r + 0.025, 0.010, -0.25) + gauss(r + 0.25 * np.sqrt(rr), 0.04, 0.3)
    s1, s2 = r + 0.05, r + 0.30 * np.sqrt(rr) + 0.04
    pcg += gauss(s1, 0.018, 1.0) * np.sin(2 * np.pi * 60 * (t - s1))
    pcg += gauss(s2, 0.012, 0.7) * np.sin(2 * np.pi * 110 * (t - s2))

coloured = channel(pcg)                       # what a noiseless mic would give
noise = rng.standard_normal(N) * np.std(coloured) * 1.0          # 0 dB white noise
noise += 0.6 * np.std(coloured) * np.sin(2 * np.pi * 50 * t)     # mains hum
for c in rng.uniform(2, T - 2, 6):                                # motion bursts
    noise += gauss(c, 0.15, 3 * np.std(coloured)) * np.sin(2 * np.pi * 8 * (t - c))
mic = coloured + noise

bp_b, bp_a = signal.butter(2, [25, 400], "band", fs=FS)
mic_bp = signal.lfilter(bp_b, bp_a, mic)
ref_bp = signal.lfilter(bp_b, bp_a, coloured)   # ground truth (for scoring only)

# R-peak detection on ECG (simple: band-pass + threshold + refractory)
eb, ea = signal.butter(2, [5, 25], "band", fs=FS)
ecg_f = signal.filtfilt(eb, ea, ecg + 0.05 * rng.standard_normal(N))
peaks, _ = signal.find_peaks(ecg_f, height=0.5 * ecg_f.max(), distance=int(0.3 * FS))

# R-synchronous template -> desired signal d[n]
# S1 is locked to the R-peak, but S2 timing moves by several ms with the RR
# interval. A 110 Hz sound is cancelled by a 4-5 ms shift, so plain averaging
# smears S2. Each heart-sound window (S1: 0-200 ms, S2: 200-700 ms after R) is
# therefore aligned to the template by cross-correlation (+/-20 ms) before it is
# averaged. This needs the whole beat first, so the output lags by one beat (~0.8 s),
# which is fine for display and BPM.
L = int(0.70 * FS)
WINDOWS = [(0, int(0.20 * FS)), (int(0.20 * FS), L)]
MAXLAG = int(0.020 * FS)
template = np.zeros(L)
alpha = 1 / 8                                 # ~8-beat memory (forgetting factor)
d = np.zeros(N)
ALIGN = True
for k, p in enumerate(peaks):
    if p + L + MAXLAG >= N or p - MAXLAG < 0:
        continue
    for a, b in WINDOWS:
        tpl = template[a:b]
        lag = 0
        if ALIGN and k >= 3 and np.any(tpl):
            scores = [tpl @ mic_bp[p + a + l:p + b + l] for l in range(-MAXLAG, MAXLAG + 1)]
            lag = int(np.argmax(scores)) - MAXLAG
        seg = mic_bp[p + a + lag:p + b + lag]
        d[p + a + lag:p + b + lag] = tpl          # template placed where this beat's sound is
        template[a:b] = (1 - alpha) * tpl + alpha * seg

yB, eB, wB = nlms(mic_bp, d, 32, mu=0.05)

def snr_db(est, ref, start):
    est, ref = est[start:], ref[start:]
    g = (est @ ref) / (ref @ ref)
    return 10 * np.log10((g * ref) @ (g * ref) / np.sum((est - g * ref) ** 2))

start = peaks[10]                             # skip adaptation warm-up
snr_in, snr_out = snr_db(mic_bp, ref_bp, start), snr_db(yB, ref_bp, start)
snr_tpl = snr_db(d, ref_bp, start)

win = (t > 20) & (t < 24)
fig, ax = plt.subplots(4, 1, figsize=(13, 9), sharex=True)
ax[0].plot(t[win], ecg[win]); ax[0].plot(t[peaks[(t[peaks] > 20) & (t[peaks] < 24)]],
                                         ecg[peaks[(t[peaks] > 20) & (t[peaks] < 24)]], "rv")
ax[0].set_title("B) ECG with detected R-peaks (beat clock)")
ax[1].plot(t[win], mic_bp[win], lw=.7); ax[1].set_title(f"Noisy stethoscope after 25-400 Hz band-pass  (SNR {snr_in:.1f} dB)")
ax[2].plot(t[win], d[win], lw=.8, color="g"); ax[2].set_title(f"Desired signal d[n]: aligned R-synchronous template  (SNR {snr_tpl:.1f} dB)")
ax[3].plot(t[win], yB[win], lw=.8, color="C3"); ax[3].plot(t[win], ref_bp[win] * (yB[start:] @ ref_bp[start:]) / (ref_bp[start:] @ ref_bp[start:]), lw=.6, color="k", alpha=.5)
ax[3].set_title(f"NLMS output (red) vs true heart sound (black)  (SNR {snr_out:.1f} dB)")
ax[3].set_xlabel("time (s)")
for a in ax: a.grid(alpha=.3)
fig.tight_layout(); fig.savefig("B_ecg_referenced_lms.png", dpi=130)

print(f"Part A: in-band (20-500 Hz) ripple {ripple_before:.1f} dB -> {ripple_after:.1f} dB with {TAPS_A}-tap equalizer")
print(f"Part B: {len(peaks)} R-peaks found of {len(r_times)} beats; SNR in {snr_in:.1f} dB, template {snr_tpl:.1f} dB, NLMS out {snr_out:.1f} dB")
