#!/usr/bin/env python3
"""Measure the cart's REAL velocity step response (tau_v) and the true
control-tick timing, using the firmware's `vstep` test hook (fw T1).

Why: Campaign B showed no LQR gain set balances past ~250 ms. The LQR
model assumes the cart reaches a commanded velocity with a 50 ms first-
order lag (tau_v) — never verified. This script measures it.

Modes:
  python tau_v.py --tick-only
      NO MOTION. Runs `vstep 0` (works un-homed): records control-tick
      timestamps only and reports the effective control rate and where
      the time goes. Safe to run with nobody at the rig.

  python tau_v.py --go
      MOVES THE CART. Full step-response campaign: homes if needed,
      recenters, then runs velocity steps at several amplitudes in both
      directions. Josh must be watching the rig.

  python tau_v.py --go --vel 5000 --dur 600
      Single custom step (also moves the cart).

Everything received is logged append-only to logs/vstep_*.jsonl.
A human-readable summary prints at the end and is saved as JSON.
"""

import argparse
import json
import math
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

from tuner.config import CONFIG
from tuner.transport import SerialTransport, find_port
from tuner.rig import Rig, RigError

# (velocity steps/s, drive ms) — durations chosen so the travel budget
# (vel*dur*1.3 + 600 steps) fits the ~6250-step usable half-track from
# center. Both directions are run for each amplitude.
CAMPAIGN = [
    (2000, 800),
    (5000, 600),
    (10000, 400),
    (16000, 250),
]

GAP_THRESHOLD_US = 15000   # a control-tick gap larger than this is "a stall"


class Session:
    def __init__(self, log_path):
        self.log_f = open(log_path, "a", encoding="utf-8", buffering=1)
        self.recs = []          # every record, in arrival order
        port = find_port(CONFIG.get("port"))
        self.transport = SerialTransport(port, CONFIG, read_only=False)
        self.rig = Rig(self.transport, on_record=self._on_record)

    def _on_record(self, rec):
        self.recs.append(rec)
        self.log_f.write(json.dumps(rec) + "\n")

    def connect(self):
        self.transport.start()
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            self.rig.pump(0.25)
            if self.rig.latest is not None:
                return
            # Board may be silent (bootloader trap) — one reset pulse.
            if time.monotonic() > deadline - 6:
                self.transport.reset_pulse()
                time.sleep(1.5)
        raise RigError("no telemetry within 10 s — is the rig on COM3?")

    def close(self):
        self.transport.stop()
        self.log_f.close()

    # ---------------- rig actions ----------------

    def ensure_homed(self):
        f = self.rig.fresh()
        if f.get("homed"):
            return
        print("Rig is not homed — homing now (cart will move).")
        self.rig.send("c home")
        ev = self.rig.wait_event(
            lambda e: e.get("ev") == "home", timeout=60, why="homing result")
        if ev.get("result") != "ok":
            raise RigError(f"homing fault: {ev}")
        # Homing ends by centering then going idle; wait for the episode.
        self.rig.wait_event(
            lambda e: e.get("ev") == "episode" and e.get("mode") == "Homing",
            timeout=30, why="homing episode")
        print(f"Homed: cmin={ev['cmin']} cmax={ev['cmax']} cctr={ev['cctr']}")

    def recenter(self):
        f = self.rig.fresh()
        cctr = f["cctr"]
        if abs(f["cart"] - cctr) <= 200:
            return
        self.rig.send(f"move {cctr}")
        # Short moves can start AND finish between telemetry frames —
        # judge by the episode event, never by sampled mode frames.
        self.rig.wait_event(
            lambda e: e.get("ev") == "episode" and e.get("mode") == "Move",
            timeout=30, why="recenter episode")

    def run_vstep(self, vel, dur_ms):
        """Run one vstep and return the parsed sample arrays."""
        start_idx = len(self.recs)
        self.rig.send(f"vstep {vel:g} {dur_ms}")
        ev = self.rig.wait_event(
            lambda e: e.get("ev") in ("vstep", "refuse"),
            timeout=dur_ms / 1000 + 8, why="vstep header")
        if ev.get("ev") == "refuse":
            raise RigError(f"vstep refused: {ev.get('why')}")
        self.rig.wait_event(
            lambda e: e.get("ev") == "vstep_end",
            timeout=10, why="vstep dump end")
        rows = []
        for rec in self.recs[start_idx:]:
            if rec.get("kind") == "text" and rec.get("raw", "").startswith("V,"):
                parts = rec["raw"].split(",")
                if len(parts) == 5:
                    try:
                        rows.append([int(p) for p in parts[1:]])
                    except ValueError:
                        pass  # corrupted line; logged raw anyway
        if len(rows) < 10:
            raise RigError(f"vstep dump too short ({len(rows)} samples)")
        a = np.array(rows, dtype=np.float64)
        return {"us": a[:, 0], "pos": a[:, 1], "fasvel": a[:, 2],
                "cmdvel": a[:, 3], "target": float(ev["target"]),
                "dur_ms": float(ev["dur"]), "n": int(ev["n"])}


# ---------------- analysis ----------------

def tick_stats(us):
    """Control-tick timing from consecutive sample timestamps."""
    dts = np.diff(us)                       # microseconds
    gaps = dts[dts > GAP_THRESHOLD_US]
    stats = {
        "n_ticks": int(len(dts)),
        "mean_dt_ms": float(dts.mean() / 1000),
        "median_dt_ms": float(np.median(dts) / 1000),
        "p95_dt_ms": float(np.percentile(dts, 95) / 1000),
        "max_dt_ms": float(dts.max() / 1000),
        "effective_hz": float(1e6 / dts.mean()),
        "n_gaps_over_15ms": int(len(gaps)),
        "gap_total_ms": float(gaps.sum() / 1000) if len(gaps) else 0.0,
    }
    # Are the big gaps periodic? Telemetry broadcasts every 100 ms; if the
    # gaps sit on a ~100 ms grid, the serial TX of the telemetry line is
    # the smoking gun for the ~140 Hz effective rate.
    gap_times = us[1:][dts > GAP_THRESHOLD_US]
    if len(gap_times) >= 3:
        spacing = np.diff(gap_times) / 1000  # ms
        stats["gap_spacing_median_ms"] = float(np.median(spacing))
    return stats


def step_analysis(run):
    """Fit the velocity step response of one vstep run."""
    t = (run["us"] - run["us"][0]) / 1e6          # s, t=0 at first sample
    pos = run["pos"]
    target = run["target"]
    drive_end = run["dur_ms"] / 1000

    # Measured velocity: central difference (steps/s), assigned per sample.
    v = np.gradient(pos, t)

    sign = 1.0 if target >= 0 else -1.0
    v_s = v * sign                                 # signed -> positive toward target
    tgt = abs(target)

    drive = (t > 0) & (t <= drive_end)
    t_d, v_d = t[drive], v_s[drive]

    def first_crossing(frac):
        thresh = frac * tgt
        idx = np.argmax(v_d >= thresh)
        if v_d[idx] < thresh:
            return None                            # never got there
        if idx == 0:
            return float(t_d[0])
        # linear interpolation between the straddling samples
        t0, t1 = t_d[idx - 1], t_d[idx]
        v0, v1 = v_d[idx - 1], v_d[idx]
        return float(t0 + (thresh - v0) * (t1 - t0) / (v1 - v0))

    t63 = first_crossing(0.632)
    t90 = first_crossing(0.90)
    t10 = first_crossing(0.10)

    # Best-fit first-order lag v(t) = tgt*(1-exp(-t/tau)) over the drive
    # window (what the LQR model assumes the plant is).
    taus = np.linspace(0.002, 0.3, 597)
    sse = [float(np.sum((v_d - tgt * (1 - np.exp(-t_d / tau))) ** 2))
           for tau in taus]
    tau_fit = float(taus[int(np.argmin(sse))])

    # If the response is really a constant-accel RAMP (slew/FAS limited),
    # the ramp slope is the honest description and tau depends on amplitude.
    accel = None
    if t10 is not None and t90 is not None and t90 > t10:
        accel = float(0.8 * tgt / (t90 - t10))     # steps/s^2

    # Steady-state check: did we actually reach the target?
    late = drive & (t > (t90 or drive_end * 0.7))
    v_steady = float(np.mean(v_s[late])) if late.any() else None

    # FAS ramp speed vs measured velocity (they diverge only if steps
    # were physically impossible — FAS is the step generator itself).
    fas_s = run["fasvel"] * sign
    fas_mismatch = float(np.max(np.abs(fas_s[drive] - v_d))) if drive.any() else None

    return {
        "target": target, "dur_ms": run["dur_ms"],
        "t63_ms": None if t63 is None else t63 * 1000,
        "t90_ms": None if t90 is None else t90 * 1000,
        "tau_fit_ms": tau_fit * 1000,
        "accel_fit_steps_s2": accel,
        "v_steady": v_steady,
        "fas_vs_meas_max": fas_mismatch,
        "tick": tick_stats(run["us"]),
    }


def print_step_summary(r):
    def fmt(x, nd=1):
        return "n/a" if x is None else f"{x:.{nd}f}"
    print(f"  target {r['target']:+8.0f} steps/s  drive {r['dur_ms']:.0f} ms | "
          f"t63 {fmt(r['t63_ms'])} ms  t90 {fmt(r['t90_ms'])} ms  "
          f"tau_fit {fmt(r['tau_fit_ms'])} ms | "
          f"accel {fmt(r['accel_fit_steps_s2'], 0)} steps/s^2 | "
          f"steady {fmt(r['v_steady'], 0)}")


def print_tick_summary(s):
    print(f"  ticks {s['n_ticks']}  mean dt {s['mean_dt_ms']:.2f} ms "
          f"({s['effective_hz']:.0f} Hz effective)  median {s['median_dt_ms']:.2f}  "
          f"p95 {s['p95_dt_ms']:.2f}  max {s['max_dt_ms']:.1f} ms")
    print(f"  gaps >15 ms: {s['n_gaps_over_15ms']} "
          f"(total {s['gap_total_ms']:.1f} ms)"
          + (f", median spacing {s['gap_spacing_median_ms']:.0f} ms"
             if "gap_spacing_median_ms" in s else ""))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tick-only", action="store_true",
                    help="no motion: control-tick timing only (un-homed OK)")
    ap.add_argument("--go", action="store_true",
                    help="confirm cart motion (someone must watch the rig)")
    ap.add_argument("--vel", type=float, help="single step: velocity steps/s")
    ap.add_argument("--dur", type=int, default=400, help="single step: drive ms")
    args = ap.parse_args()

    if not args.tick_only and not args.go:
        print("Refusing to move the cart without --go "
              "(use --tick-only for the no-motion timing test).")
        sys.exit(1)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_dir = Path(CONFIG["log_dir"])
    log_dir.mkdir(exist_ok=True)
    log_path = log_dir / f"vstep_{stamp}.jsonl"
    print(f"Logging to {log_path}")

    s = Session(log_path)
    summary = {"t": stamp, "runs": []}
    try:
        s.connect()
        print("Connected; telemetry flowing.")

        if args.tick_only:
            run = s.run_vstep(0, 1500)
            st = tick_stats(run["us"])
            print("\nControl-tick timing (no motion, 1.5 s):")
            print_tick_summary(st)
            summary["tick_only"] = st
        else:
            s.ensure_homed()
            plan = ([(args.vel, args.dur)] if args.vel is not None else
                    [(v * sgn, d) for v, d in CAMPAIGN for sgn in (1, -1)])
            print(f"\nStep-response campaign: {len(plan)} runs. WATCH THE RIG.")
            for vel, dur in plan:
                s.recenter()
                time.sleep(2.0)               # let the pendulum calm a little
                print(f"\nvstep {vel:+.0f} steps/s for {dur} ms ...")
                run = s.run_vstep(vel, dur)
                r = step_analysis(run)
                print_step_summary(r)
                print_tick_summary(r["tick"])
                summary["runs"].append(r)
            s.recenter()

            if summary["runs"]:
                print("\n==== tau_v summary ====")
                for r in summary["runs"]:
                    print_step_summary(r)
                t63s = [r["t63_ms"] for r in summary["runs"] if r["t63_ms"]]
                if t63s:
                    print(f"\nIf the response were first-order, tau_v would be "
                          f"the t63 values above. If t63 scales with amplitude, "
                          f"the plant is an accel-limited RAMP, not a lag — "
                          f"use the accel numbers to re-derive the model.")

        out = log_dir / f"tauv_summary_{stamp}.json"
        out.write_text(json.dumps(summary, indent=2))
        print(f"\nSummary saved to {out}")
    finally:
        s.close()


if __name__ == "__main__":
    main()
