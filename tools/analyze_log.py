"""
Analyse a log recorded by usb_logger.py.

    pip install numpy matplotlib
    python tools/analyze_log.py logs/bench1.csv

Prints, per axis (roll/pitch/yaw):
  - rate tracking error (RMS of setpoint - gyro) while armed
  - how often the PID output hit its limit (saturation => motors too weak or gains too high)
  - the dominant gyro noise frequency (set USB_LOG_HZ 500 in config.h for a useful spectrum;
    at 100 Hz logging you only see < 50 Hz). Use it for GYRO_NOTCH_HZ.
Motor balance: average command per motor in steady hover. A motor that is always higher than the others
means the CG is off towards it (move the battery in part 2) or that motor/prop is weaker.
Plots (if matplotlib is installed): setpoint vs gyro per axis, motor outputs, spectrum.
"""
import sys

import numpy as np

AX = ("roll", "pitch", "yaw")


def load(path):
    data = np.genfromtxt(path, delimiter=",", names=True)
    return data


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    d = load(sys.argv[1])
    armed = d["state"] > 0
    t = (d["t_ms"] - d["t_ms"][0]) / 1000.0
    fs = 1.0 / np.median(np.diff(t)) if len(t) > 2 else 0
    print(f"{len(t)} samples, {t[-1]:.1f} s, log rate {fs:.0f} Hz, armed {armed.mean() * 100:.0f} % of the time")
    print(f"battery {d['vbat'].max():.2f} V -> {d['vbat'].min():.2f} V, worst loop time {d['loop_us'].max():.0f} us")

    for i, (sp, g, out) in enumerate((("sp_r", "gx", "out_r"), ("sp_p", "gy", "out_p"), ("sp_y", "gz", "out_y"))):
        if armed.sum() < 10:
            break
        err = d[sp][armed] - d[g][armed]
        sat = np.mean(np.abs(d[out][armed]) > 0.39) * 100
        x = d[g][armed] - np.mean(d[g][armed])
        spec = np.abs(np.fft.rfft(x * np.hanning(len(x))))
        freqs = np.fft.rfftfreq(len(x), 1.0 / fs)
        band = freqs > 5
        peak = freqs[band][np.argmax(spec[band])] if band.any() else 0
        print(f"{AX[i]:>5}: rate error RMS {np.sqrt(np.mean(err ** 2)):6.1f} dps | output saturated {sat:4.1f} % "
              f"| gyro noise peak {peak:5.1f} Hz")

    hover = armed & (d["thr"] > 200)
    if hover.sum() > 50:
        m = [d[f"m{k}"][hover].mean() for k in range(1, 5)]
        names = ("M1 rear-right", "M2 front-right", "M3 rear-left", "M4 front-left")
        print("mean motor command while flying: " + ", ".join(f"{n} {v:.3f}" for n, v in zip(names, m)))
        front, rear = (m[1] + m[3]) / 2, (m[0] + m[2]) / 2
        left, right = (m[2] + m[3]) / 2, (m[0] + m[1]) / 2
        if abs(front - rear) > 0.03:
            print(f"  CG is towards the {'FRONT' if front > rear else 'REAR'} (diff {abs(front - rear):.3f}): move the battery the other way")
        if abs(left - right) > 0.03:
            print(f"  CG is towards the {'LEFT' if left > right else 'RIGHT'} (diff {abs(left - right):.3f})")

    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("(install matplotlib for plots)")
        return
    fig, axs = plt.subplots(4, 1, sharex=True, figsize=(12, 10))
    for i, (sp, g) in enumerate((("sp_r", "gx"), ("sp_p", "gy"), ("sp_y", "gz"))):
        axs[i].plot(t, d[sp], label="setpoint")
        axs[i].plot(t, d[g], label="gyro")
        axs[i].set_ylabel(f"{AX[i]} dps")
        axs[i].legend(loc="upper right")
    for k in range(1, 5):
        axs[3].plot(t, d[f"m{k}"], label=f"M{k}")
    axs[3].set_ylabel("motor cmd")
    axs[3].set_xlabel("s")
    axs[3].legend(loc="upper right")
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
