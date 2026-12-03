import tkinter as tk
from tkinter import ttk

from audio import NOISES, Mixer

F_MIN, F_MAX = 1000, 1500
LABELS = {"awgn": "White Gaussian (AWGN)", "factory1": "Factory 1",
          "machinegun": "Machine gun"}

def main():
    mixer = Mixer()
    root = tk.Tk()
    root.title("Tones + noise")
    root.columnconfigure(1, weight=1)

    freq = tk.IntVar(value=F_MIN)
    text = tk.StringVar(value=str(F_MIN))
    tone_on = tk.BooleanVar()
    tone_level = tk.DoubleVar(value=0.10)

    def update_tone(*_):
        mixer.tone_hz = freq.get()
        mixer.tone_level = tone_level.get() if tone_on.get() else 0.0

    def set_freq(value):
        freq.set(min(F_MAX, max(F_MIN, int(float(value)))))
        text.set(str(freq.get()))
        update_tone()

    def from_text(_):
        try:
            set_freq(text.get())
        except ValueError:
            text.set(str(freq.get()))

    ttk.Checkbutton(root, text="Tone", variable=tone_on, command=update_tone).grid(
        row=0, column=0, sticky="w", padx=8, pady=4)
    ttk.Scale(root, from_=F_MIN, to=F_MAX, variable=freq, length=320,
              command=set_freq).grid(row=0, column=1, sticky="ew")
    entry = ttk.Entry(root, textvariable=text, width=6)
    entry.grid(row=0, column=2, padx=4)
    entry.bind("<Return>", from_text)
    entry.bind("<FocusOut>", from_text)
    ttk.Label(root, text="Hz").grid(row=0, column=3, padx=(0, 8))

    presets = ttk.Frame(root)
    presets.grid(row=1, column=1, sticky="w")
    for name, hz in (("A: 1000 Hz", 1000), ("B: 1500 Hz", 1500)):
        ttk.Button(presets, text=name,
                   command=lambda f=hz: set_freq(f)).pack(side="left", padx=2)

    ttk.Label(root, text="Tone level").grid(row=2, column=0, sticky="w", padx=8)
    ttk.Scale(root, from_=0.0, to=0.5, variable=tone_level,
              command=update_tone).grid(row=2, column=1, sticky="ew", pady=4)

    controls = []
    for row, name in enumerate(NOISES, start=3):
        on = tk.BooleanVar()
        level = tk.DoubleVar(value=0.05)

        def update(*_, name=name, on=on, level=level):
            mixer.levels[name] = level.get() if on.get() else 0.0

        ttk.Checkbutton(root, text=LABELS[name], variable=on, command=update).grid(
            row=row, column=0, sticky="w", padx=8)
        ttk.Scale(root, from_=0.0, to=0.3, variable=level, command=update).grid(
            row=row, column=1, sticky="ew", pady=4)
        controls.append(on)

    def stop_all():
        for var in [tone_on, *controls]:
            var.set(False)
        mixer.silence()

    ttk.Button(root, text="Stop all", command=stop_all).grid(
        row=3 + len(NOISES), column=1, pady=8)

    root.mainloop()
    mixer.close()

if __name__ == "__main__":
    main()
