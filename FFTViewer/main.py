"""
plot_fft.py - capture raw mic samples from the Pico and plot time + FFT (REQ-AUD-09)

Install:  pip install pyserial numpy matplotlib
Usage: uv run main.py /dev/ttyACM0    (Linux)
Live view: asks the Pico for a new capture over and over (about 3 per second)
and redraws. Press 's' in the plot window to save the current frame as
capture_N.png and capture_N.csv for your report. Close the window to quit.

Close any other serial monitor first (only one program can open the port).
"""

import sys
import time

import matplotlib.pyplot as plt
import numpy as np
import serial

TONES = (1000.0, 1500.0)
FULL_SCALE = 2048.0


def capture(ser):
    ser.reset_input_buffer()
    ser.write(b"c")
    deadline = time.time() + 10
    while time.time() < deadline:
        line = ser.readline().decode(errors="ignore").strip()
        if line.startswith("BEGIN"):
            _, fs, n = line.split()
            fs, n = int(fs), int(n)
            data = []
            while len(data) < n:
                l = ser.readline().decode(errors="ignore").strip()
                if l == "END":
                    break
                if l.isdigit():
                    data.append(int(l))
            return fs, np.array(data, dtype=float)
    raise TimeoutError("No BEGIN from the Pico - is the firmware running?")


def spectrum(fs, raw):
    n = len(raw)
    x = raw - raw.mean()  # remove DC bias
    w = np.hanning(n)  # window to reduce leakage
    X = np.fft.rfft(x * w)
    f = np.fft.rfftfreq(n, 1 / fs)
    # Amplitude spectrum in dB relative to ADC full scale (dBFS)
    mag = np.abs(X) / (w.sum() / 2)
    db = 20 * np.log10(mag / FULL_SCALE + 1e-12)
    return f, db


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)

    with serial.Serial(sys.argv[1], 115200, timeout=2) as ser:
        time.sleep(0.5)
        fs, raw = capture(ser)  # first capture gives Fs and N for the axes
        n = len(raw)
        t_ms = np.arange(n) / fs * 1000
        show = t_ms <= 20  # time plot: first 20 ms only
        f, db = spectrum(fs, raw)

        fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 7))
        (line_t,) = a1.plot(t_ms[show], raw[show], ".-")
        a1.set(
            title="Raw ADC samples (first 20 ms)",
            xlabel="Time [ms]",
            ylabel="ADC counts",
            ylim=(0, 4095),
        )
        a1.grid(True)

        (line_f,) = a2.plot(f, db)
        for ft in TONES:
            a2.axvline(ft, color="r", ls="--", alpha=0.6)
        a2.set(
            xlabel="Frequency [Hz]",
            ylabel="Magnitude [dBFS]",
            xlim=(0, fs / 2),
            ylim=(-100, 0),  # fixed so frames are comparable
        )
        a2.grid(True)
        fig.tight_layout()

        state = {"raw": raw, "saved": 0}

        def on_key(event):
            if event.key == "s":
                k = state["saved"]
                fig.savefig(f"capture_{k}.png", dpi=120)
                np.savetxt(f"capture_{k}.csv", state["raw"], fmt="%d")
                print(f"saved capture_{k}.png / .csv")
                state["saved"] += 1

        fig.canvas.mpl_connect("key_press_event", on_key)
        plt.ion()
        plt.show()

        while plt.fignum_exists(fig.number):
            try:
                fs, raw = capture(ser)
            except TimeoutError as e:
                print(e)  # keep the window open and try again
                plt.pause(0.5)
                continue
            f, db = spectrum(fs, raw)
            peak = f[np.argmax(db[1:]) + 1]
            state["raw"] = raw
            line_t.set_ydata(raw[show])
            line_f.set_ydata(db)
            a2.set_title(f"FFT (Hann window), peak at {peak:.0f} Hz  -  's' saves")
            fig.canvas.draw_idle()
            plt.pause(0.01)  # lets the GUI handle events (keys, closing)


if __name__ == "__main__":
    main()
