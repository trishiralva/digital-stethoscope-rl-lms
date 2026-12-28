"""Before/after equalization figures from the firmware's own DSP code (run on PC
with simulated sensor signals). Inputs: wav.txt (serial lines), sym.txt (per-symbol log)."""
import sys, numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
wav, sym, out = sys.argv[1], sys.argv[2], sys.argv[3]
L = [dict(kv.split(":") for kv in l.strip().split(",")) for l in open(wav)]
W = {k: np.array([float(d[k]) for d in L]) for k in L[0]}
S = np.loadtxt(sym)                       # rx_re rx_im y_re y_im mse_db mu
PRE = 1200
fig = plt.figure(figsize=(14, 10))
gs = fig.add_gridspec(3, 2)
tail = S[-6000:]
for i, (cols, title) in enumerate([((0, 1), "BEFORE equalization: channel output (ISI)"),
                                   ((2, 3), "AFTER RL-LMS equalization")]):
    ax = fig.add_subplot(gs[0, i])
    ax.scatter(tail[:, cols[0]], tail[:, cols[1]], s=2, alpha=.3, color="C3" if i == 0 else "C2")
    ax.scatter([.707, .707, -.707, -.707], [.707, -.707, .707, -.707], marker="x", s=120, color="k", label="ideal QPSK")
    ax.set(xlim=(-1.8, 1.8), ylim=(-1.8, 1.8), aspect="equal", title=title, xlabel="I", ylabel="Q")
    ax.grid(alpha=.3); ax.legend(loc="upper right", fontsize=8)
t = np.arange(len(L)) / 100.0
win = (t > 40) & (t < 43)
ax = fig.add_subplot(gs[1, :])
ax.plot(t[win], W["Stethoscope_Wave"][win], color="k", lw=1.2, label="Original stethoscope signal (sent)")
ax.plot(t[win], W["Before_EQ_Wave"][win], color="C3", lw=.8, alpha=.8, label="Received BEFORE equalization")
ax.plot(t[win], W["After_EQ_Wave"][win], color="C2", lw=1.0, ls="--", label="Received AFTER equalization")
ax.set(title="Heart-sound waveform sent over the simulated link", xlabel="time (s)", ylabel="ADC counts"); ax.legend(fontsize=8); ax.grid(alpha=.3)
ax = fig.add_subplot(gs[2, 0])
n = np.arange(len(S))
ax.plot(n / 2000.0, S[:, 4], lw=.6); ax.axvline(PRE / 2000.0, color="grey", ls=":")
ax.set(title="Equalizer error (MSE) during learning", xlabel="time (s), 2000 symbols/s", ylabel="MSE (dB)", xlim=(0, 5)); ax.grid(alpha=.3)
ax = fig.add_subplot(gs[2, 1])
ber = [float(sys.argv[4]), float(sys.argv[5])]
bars = ax.bar(["Before EQ", "After EQ"], ber, color=["C3", "C2"]); ax.set_yscale("log")
for b, v in zip(bars, ber): ax.text(b.get_x() + b.get_width() / 2, v * 1.15, f"{v:.0f} ppm", ha="center")
ax.set(title="Bit error rate", ylabel="BER (ppm, log scale)", ylim=(1, 1e5)); ax.grid(alpha=.3, axis="y")
fig.tight_layout(); fig.savefig(out, dpi=120)
