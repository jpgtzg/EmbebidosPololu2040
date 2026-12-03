import pathlib
import urllib.request
import wave

import numpy as np
import sounddevice as sd

RATE = 48000
NOISE_SECONDS = 60
FILES = ("factory1", "machinegun")
NOISES = ("awgn",) + FILES
URL = "https://raw.githubusercontent.com/speechdnn/Noises/master/NoiseX-92/{}.wav"
FOLDER = pathlib.Path(__file__).resolve().parent / "noises"

def load_noise(name):
    path = FOLDER / f"{name}.wav"
    if not path.exists():
        FOLDER.mkdir(exist_ok=True)
        print(f"downloading {name}.wav ...")
        urllib.request.urlretrieve(URL.format(name), path)

    with wave.open(str(path)) as w:
        fs, width = w.getframerate(), w.getsampwidth()
        data = w.readframes(min(w.getnframes(), fs * NOISE_SECONDS))
    if width == 2:
        x = np.frombuffer(data, dtype="<i2").astype(float)
    else:
        x = np.frombuffer(data, dtype=np.uint8).astype(float) - 128.0
    x -= x.mean()

    n_out = int(round(len(x) * RATE / fs))
    y = np.fft.irfft(np.fft.rfft(x), n_out) * (n_out / len(x))

    return y / np.sqrt(np.mean(y**2))

class Mixer:

    def __init__(self):
        self.tone_hz = 1000.0
        self.tone_level = 0.0
        self.levels = {name: 0.0 for name in NOISES}
        self.noise = {name: load_noise(name) for name in FILES}
        self.pos = {name: 0 for name in FILES}
        self.phase = 0.0
        self.rng = np.random.default_rng()
        self.stream = sd.OutputStream(
            samplerate=RATE, channels=1, dtype="float32", callback=self.callback
        )
        self.stream.start()

    def callback(self, out, frames, time_info, status):
        step = 2 * np.pi * self.tone_hz / RATE
        y = self.tone_level * np.sqrt(2) * np.sin(self.phase + step * np.arange(frames))
        self.phase = (self.phase + step * frames) % (2 * np.pi)

        if self.levels["awgn"] > 0:
            y += self.levels["awgn"] * self.rng.standard_normal(frames)

        for name, x in self.noise.items():
            if self.levels[name] > 0:
                i = (self.pos[name] + np.arange(frames)) % len(x)
                y += self.levels[name] * x[i]
            self.pos[name] = (self.pos[name] + frames) % len(x)

        out[:, 0] = np.clip(y, -1.0, 1.0)

    def silence(self):
        self.tone_level = 0.0
        for name in self.levels:
            self.levels[name] = 0.0

    def close(self):
        self.stream.stop()
        self.stream.close()
