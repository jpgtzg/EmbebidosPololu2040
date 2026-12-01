#!/usr/bin/env python3
"""Waypoint recorder.

Listens to the vision stream (UDP broadcast, port 5000, JSON with a "markers"
list) that the LocalPositioning Pico W also receives, shows the robot marker's
live pose and records waypoints with a button. Rows are exported in the format
of ZumoFollower/waypoints.c.

The PC must be on the same Wi-Fi network as the vision stream.

    python3 waypoint_recorder.py            # real stream
    python3 waypoint_recorder.py --fake     # synthetic poses, no camera needed
"""
import argparse
import json
import math
import os
import socket
import threading
import time
import tkinter as tk
from collections import deque
from tkinter import filedialog, messagebox, ttk

HERE = os.path.dirname(os.path.abspath(__file__))
AUTOSAVE = os.path.join(HERE, "recorded_waypoints.json")
DEFAULT_SNIPPET = os.path.join(HERE, "recorded_waypoints.c")

# label -> C enum name used in ZumoFollower/waypoints.h
KINDS = {
    "Straight": "WP_STRAIGHT",
    "U entry": "WP_U_ENTRY",
    "U mid (apex)": "WP_U_MID",
    "U exit": "WP_U_EXIT",
    "C90 entry": "WP_C90_ENTRY",
    "C90 exit": "WP_C90_EXIT",
}
NEXT_KIND = {
    "U entry": "U mid (apex)",
    "U mid (apex)": "U exit",
    "U exit": "U entry",
    "C90 entry": "C90 exit",
    "C90 exit": "C90 entry",
    "Straight": "Straight",
}

AVG_WINDOW_S = 1.0
MIN_SAMPLES = 3


def wrap180(a):
    while a > 180.0:
        a -= 360.0
    while a <= -180.0:
        a += 360.0
    return a


def angle_diff(a, b):
    return wrap180(a - b)


def circular_mean_deg(angles):
    s = sum(math.sin(math.radians(a)) for a in angles)
    c = sum(math.cos(math.radians(a)) for a in angles)
    return math.degrees(math.atan2(s, c))


def parse_packet(data, marker_id):
    """Return (board_detected, (x_cm, y_cm, angle_deg) or None) or None if invalid."""
    try:
        msg = json.loads(data.decode("utf-8", "replace"))
    except ValueError:
        return None
    if not isinstance(msg, dict):
        return None
    board = bool(msg.get("board_detected", True))
    for m in msg.get("markers", []) or []:
        try:
            if int(m["id"]) == marker_id:
                return board, (float(m["x"]) * 100.0, float(m["y"]) * 100.0,
                               float(m["angle"]))
        except (KeyError, TypeError, ValueError):
            continue
    return board, None


def average_samples(samples):
    """samples: list of (t, x, y, angle). Returns dict with the mean pose and spread."""
    n = len(samples)
    mx = sum(s[1] for s in samples) / n
    my = sum(s[2] for s in samples) / n
    ma = circular_mean_deg([s[3] for s in samples])
    spread_cm = max(math.hypot(s[1] - mx, s[2] - my) for s in samples)
    spread_deg = max(abs(angle_diff(s[3], ma)) for s in samples)
    return {"x": mx, "y": my, "theta": ma, "n": n,
            "spread_cm": spread_cm, "spread_deg": spread_deg}


def format_rows(rows):
    lines = []
    for i, r in enumerate(rows, start=1):
        lines.append("    {%2d, %7.1ff, %7.1ff, %7.1ff, %-12s}," %
                     (i, r["x"], r["y"], r["theta"], KINDS[r["kind"]]))
    return "\n".join(lines)


def format_snippet(rows):
    return ("// Recorded with WaypointRecorder (%s). WP_COUNT must be %d.\n"
            "// id    x        y        theta    kind\n%s\n"
            % (time.strftime("%Y-%m-%d %H:%M:%S"), len(rows), format_rows(rows)))


class Source:
    """Collects pose samples from UDP or from a synthetic generator."""

    def __init__(self, marker_id):
        self.marker_id = marker_id
        self.lock = threading.Lock()
        self.samples = deque(maxlen=2000)
        self.packets = 0
        self.stamps = deque(maxlen=200)
        self.last_rx = None
        self.board = False
        self.marker_found = False
        self.error = ""
        self._stop = threading.Event()

    def _handle(self, board, pose):
        now = time.monotonic()
        with self.lock:
            self.packets += 1
            self.stamps.append(now)
            self.last_rx = now
            self.board = board
            self.marker_found = pose is not None
            if pose is not None:
                self.samples.append((now,) + pose)

    def start_udp(self, bind, port):
        def run():
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            except (AttributeError, OSError):
                pass
            s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            try:
                s.bind((bind, port))
            except OSError as e:
                self.error = "cannot bind %s:%d (%s)" % (bind, port, e)
                return
            s.settimeout(0.3)
            while not self._stop.is_set():
                try:
                    data, _ = s.recvfrom(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                parsed = parse_packet(data, self.marker_id)
                if parsed is not None:
                    self._handle(*parsed)
            s.close()
        threading.Thread(target=run, daemon=True).start()

    def start_fake(self):
        def run():
            t0 = time.monotonic()
            while not self._stop.is_set():
                t = time.monotonic() - t0
                x = 20.0 * math.cos(t * 0.3) + 0.15 * math.sin(t * 40)
                y = 20.0 * math.sin(t * 0.3) + 0.15 * math.cos(t * 37)
                a = wrap180(math.degrees(t * 0.3) + 90 + 0.5 * math.sin(t * 25))
                self._handle(True, (x, y, a))
                time.sleep(0.05)
        threading.Thread(target=run, daemon=True).start()

    def stop(self):
        self._stop.set()

    def snapshot(self):
        """(rate_hz, age_s, board, marker_found, latest_sample or None)."""
        now = time.monotonic()
        with self.lock:
            recent = [t for t in self.stamps if now - t <= 2.0]
            rate = (len(recent) - 1) / (recent[-1] - recent[0]) \
                if len(recent) >= 2 and recent[-1] > recent[0] else 0.0
            age = None if self.last_rx is None else now - self.last_rx
            latest = self.samples[-1] if self.samples else None
            return rate, age, self.board, self.marker_found, latest

    def window(self, seconds):
        now = time.monotonic()
        with self.lock:
            return [s for s in self.samples if now - s[0] <= seconds]


class App:
    def __init__(self, root, source):
        self.root = root
        self.src = source
        self.rows = []
        root.title("Waypoint recorder")
        root.minsize(620, 460)

        top = ttk.Frame(root, padding=10)
        top.pack(fill="x")
        self.status = tk.StringVar(value="waiting for packets...")
        ttk.Label(top, textvariable=self.status).pack(anchor="w")
        self.live = tk.StringVar(value="x = --   y = --   theta = --")
        ttk.Label(top, textvariable=self.live,
                  font=("TkFixedFont", 16, "bold")).pack(anchor="w", pady=(6, 2))
        self.message = tk.StringVar()
        ttk.Label(top, textvariable=self.message, foreground="#555").pack(anchor="w")

        ctl = ttk.Frame(root, padding=(10, 0))
        ctl.pack(fill="x")
        ttk.Label(ctl, text="Kind:").pack(side="left")
        self.kind = tk.StringVar(value="U entry")
        ttk.Combobox(ctl, textvariable=self.kind, values=list(KINDS),
                     state="readonly", width=14).pack(side="left", padx=6)
        self.rec_btn = ttk.Button(ctl, text="Record waypoint (Space)",
                                  command=self.record)
        self.rec_btn.pack(side="left", padx=6)
        ttk.Button(ctl, text="Delete selected",
                   command=self.delete_selected).pack(side="left", padx=6)
        ttk.Button(ctl, text="Clear", command=self.clear).pack(side="left")

        cols = ("id", "x", "y", "theta", "kind", "n", "spread")
        heads = ("ID", "x (cm)", "y (cm)", "theta (deg)", "kind", "samples",
                 "spread")
        self.tree = ttk.Treeview(root, columns=cols, show="headings", height=12)
        for c, h in zip(cols, heads):
            self.tree.heading(c, text=h)
            self.tree.column(c, width=80, anchor="center")
        self.tree.pack(fill="both", expand=True, padx=10, pady=10)

        bot = ttk.Frame(root, padding=(10, 0, 10, 10))
        bot.pack(fill="x")
        ttk.Button(bot, text="Save .c file...", command=self.save).pack(side="left")
        ttk.Button(bot, text="Copy C rows", command=self.copy).pack(side="left", padx=6)

        root.bind("<space>", lambda e: self.record())
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.load_autosave()
        self.tick()

    # ---- live display ----
    def tick(self):
        rate, age, board, found, latest = self.src.snapshot()
        if self.src.error:
            self.status.set("ERROR: " + self.src.error)
        elif age is None:
            self.status.set("no packets yet (is this PC on the vision Wi-Fi?)")
        else:
            self.status.set("%.1f packets/s | last %.1f s ago | board: %s | "
                            "marker: %s" % (rate, age, "yes" if board else "NO",
                                            "found" if found else "NOT FOUND"))
        fresh = age is not None and age < 1.0 and found and latest is not None
        if latest is not None and fresh:
            self.live.set("x = %7.1f   y = %7.1f   theta = %6.1f" %
                          (latest[1], latest[2], latest[3]))
        else:
            self.live.set("x = --   y = --   theta = --")
        self.rec_btn.state(["!disabled"] if fresh else ["disabled"])
        self.root.after(100, self.tick)

    # ---- recording ----
    def record(self):
        if "disabled" in self.rec_btn.state():
            return
        samples = self.src.window(AVG_WINDOW_S)
        if len(samples) < MIN_SAMPLES:
            self.message.set("only %d samples in the last %.0f s, hold the robot "
                             "still and try again" % (len(samples), AVG_WINDOW_S))
            return
        r = average_samples(samples)
        r["kind"] = self.kind.get()
        self.rows.append(r)
        self.kind.set(NEXT_KIND[r["kind"]])
        self.message.set("recorded P%d: %.1f, %.1f, %.1f (%d samples, spread "
                         "%.2f cm / %.1f deg)" % (len(self.rows), r["x"], r["y"],
                                                  r["theta"], r["n"],
                                                  r["spread_cm"], r["spread_deg"]))
        self.refresh_table()

    def delete_selected(self):
        sel = [self.tree.index(i) for i in self.tree.selection()]
        if not sel:
            return
        self.rows = [r for i, r in enumerate(self.rows) if i not in sel]
        self.refresh_table()

    def clear(self):
        if self.rows and messagebox.askyesno("Clear", "Delete all recorded waypoints?"):
            self.rows = []
            self.refresh_table()

    def refresh_table(self):
        self.tree.delete(*self.tree.get_children())
        for i, r in enumerate(self.rows, start=1):
            self.tree.insert("", "end", values=(
                "P%d" % i, "%.1f" % r["x"], "%.1f" % r["y"], "%.1f" % r["theta"],
                r["kind"], r["n"],
                "%.2f cm / %.1f deg" % (r["spread_cm"], r["spread_deg"])))
        self.autosave()

    # ---- persistence / export ----
    def autosave(self):
        try:
            with open(AUTOSAVE, "w") as f:
                json.dump(self.rows, f, indent=1)
        except OSError:
            pass

    def load_autosave(self):
        try:
            with open(AUTOSAVE) as f:
                rows = json.load(f)
            self.rows = [r for r in rows if r.get("kind") in KINDS]
            self.refresh_table()
            if self.rows:
                self.message.set("restored %d waypoints from the last session" %
                                 len(self.rows))
        except (OSError, ValueError):
            pass

    def save(self):
        if not self.rows:
            self.message.set("nothing to save")
            return
        path = filedialog.asksaveasfilename(
            initialdir=HERE, initialfile=os.path.basename(DEFAULT_SNIPPET),
            defaultextension=".c", filetypes=[("C files", "*.c"), ("All", "*")])
        if not path:
            return
        with open(path, "w") as f:
            f.write(format_snippet(self.rows))
        self.message.set("saved %d rows to %s" % (len(self.rows), path))

    def copy(self):
        if not self.rows:
            self.message.set("nothing to copy")
            return
        self.root.clipboard_clear()
        self.root.clipboard_append(format_rows(self.rows))
        self.message.set("copied %d C rows to the clipboard" % len(self.rows))

    def close(self):
        self.src.stop()
        self.root.destroy()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=5000)
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--marker", type=int, default=13, help="robot marker id")
    ap.add_argument("--fake", action="store_true", help="synthetic poses")
    args = ap.parse_args()

    src = Source(args.marker)
    if args.fake:
        src.start_fake()
    else:
        src.start_udp(args.bind, args.port)

    root = tk.Tk()
    App(root, src)
    root.mainloop()


if __name__ == "__main__":
    main()
