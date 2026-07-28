#!/usr/bin/env python3
"""Overnight autonomous run (2026-07-26, authorized by Josh for ~10 h).

Staged so a broken swing-up cannot waste the night:

  Stage 0  session start: arm watchdog, home, zero, verify all gains
           (config: LQR 2861.82/526.83, supow 16000).
  Stage 1  catch-gate ladder at supow 16000 (90/120/150/200, gentle ->
           hot, 5 probes each): pick the gentlest gate with >=3/5
           catches. Fallback supow 14000 at gate 200. Nothing catches
           -> stop for the night. (Revised 00:35 after the first
           attempt proved supow<14000 cannot climb at all — see
           analysis/why_no_catch.py.)
  Stage 3  balance campaign (fresh study balance_c_postfix, space
           re-centered on the measured-model gains), one point at a
           time until the time budget runs out, with a 5-min
           driver-disabled cooldown every 45 min (spec section 9
           thermal rule) and a dead-campaign detector.
  Stage 4  confirmation: 3 trials at the best point, then RESTORE the
           baseline gains (non-negotiable #4).

Safety posture: firmware watchdog armed the whole time (1 s timeout,
heartbeats at 5 Hz from a dedicated thread); every abort lives in
firmware; TrialRunner stops the campaign on home faults, reboots,
watchdog events, or track-length drift; this script additionally stops
early on repeated rig errors or a dead swing-up, and ALWAYS ends with
idle + disarm + motor disabled + a written report.

End state: rig idle, watchdog disarmed, motor driver DISABLED.
Report: logs/overnight_report_<stamp>.md  (plus the usual JSONL logs).

Run:  python overnight.py [budget_hours]     (default 9.5)
"""

import ctypes
import json
import os
import statistics
import sys
import time
import traceback

from tuner.config import CONFIG
from tuner import transport
from tuner.rig import Rig, RigError
from tuner.safety import Heartbeat
from tuner.trial import TrialRunner, CampaignStop
from tuner.campaign import SwingCampaign, BalanceCampaign

COOLDOWN_EVERY_S = 45 * 60     # spec section 9: pause every 45 min...
COOLDOWN_FOR_S = 5 * 60        # ...for 5 min with the driver disabled
MAX_POINTS = 150               # TPE saturation cap for a 2-D space
DEAD_POINTS_STOP = 6           # consecutive all-miss points -> give up
STAGE4_RESERVE_S = 15 * 60     # keep this much budget for confirmation


def keep_awake(on):
    """Hold the system awake for the life of this process only (the same
    mechanism a video player uses). No system settings are changed; the
    OS reverts the moment the process exits."""
    ES_CONTINUOUS = 0x80000000
    ES_SYSTEM_REQUIRED = 0x00000001
    flags = ES_CONTINUOUS | (ES_SYSTEM_REQUIRED if on else 0)
    try:
        ctypes.windll.kernel32.SetThreadExecutionState(flags)
    except Exception as e:
        print(f"keep-awake call failed ({e}) — continuing anyway")


def main():
    budget_h = float(sys.argv[1]) if len(sys.argv) > 1 else 9.5
    t_end = time.monotonic() + budget_h * 3600
    CONFIG["controller"] = "lqr"

    stamp = time.strftime("%Y%m%d_%H%M%S")
    log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           CONFIG["log_dir"])
    os.makedirs(log_dir, exist_ok=True)
    jsonl_path = os.path.join(log_dir, f"overnight_{stamp}.jsonl")
    report_path = os.path.join(log_dir, f"overnight_report_{stamp}.md")
    log_file = open(jsonl_path, "a", buffering=1, encoding="utf-8")

    points = []                # campaign_point records, in order
    report = {
        "started": time.strftime("%Y-%m-%d %H:%M:%S"),
        "budget_h": budget_h, "stage": 0, "notes": [],
        "swing_check": None, "supow_sweep": [], "supow_used": None,
        "catch_used": None, "n_points": 0, "best": None,
        "confirmation": None, "stopped_because": None,
        "cooldowns": 0, "rig_errors": 0,
    }

    def note(msg):
        print(f"[overnight] {msg}")
        report["notes"].append(f"{time.strftime('%H:%M:%S')} {msg}")

    def log(obj):
        log_file.write(json.dumps(obj) + "\n")
        if "campaign_point" in obj:
            points.append(obj["campaign_point"])

    print(f"Overnight run — budget {budget_h} h, report -> {report_path}")
    print(f"JSONL -> {jsonl_path}")

    port = transport.find_port(CONFIG["port"])
    tp = transport.SerialTransport(port, CONFIG, read_only=False)
    tp.start()
    rig = Rig(tp, on_record=lambda rec: log({"stream": rec}))
    hb = Heartbeat(tp)
    hb.start()
    runner = TrialRunner(rig, CONFIG)
    swing = SwingCampaign(runner, CONFIG, log)
    camp = BalanceCampaign(runner, CONFIG, log)
    keep_awake(True)

    active_since = time.monotonic()

    def cooldown_if_due():
        nonlocal active_since
        if time.monotonic() - active_since < COOLDOWN_EVERY_S:
            return
        note("thermal cooldown: driver disabled 5 min")
        report["cooldowns"] += 1
        rig.send("c idle")
        time.sleep(0.5)
        rig.send("c disable")
        end = time.monotonic() + COOLDOWN_FOR_S
        while time.monotonic() < end:
            rig.pump(1.0)      # keep draining; heartbeats keep flowing
        rig.send("c enable")
        time.sleep(0.5)
        runner.home()          # cheap, and re-anchors the step count
        active_since = time.monotonic()

    def probes(n=6):
        """n swing probes at the CURRENTLY SET gains -> (catches, fences)."""
        c = f = 0
        for i in range(n):
            p = swing.probe()
            c += p["caught"]
            f += p["fence"]
            print(f"    probe {i + 1}/{n}: "
                  f"{'CATCH' if p['caught'] else 'miss'}"
                  f"{' +fence' if p['fence'] else ''}")
        return c, f

    try:
        # ---- stage 0 ----
        # A previous run's safe-shutdown leaves the motor driver DISABLED;
        # homing with a disabled driver counts 50k phantom steps and
        # reports "no_left_switch" (proven 2026-07-27 00:35). Enable and
        # VERIFY before anything that moves.
        rig.pump(1.5)
        rig.send("c enable")
        rig.wait_frame(lambda fr: fr.get("enabled") is True, 5,
                       "driver enabled")
        runner.session_start()
        report["supow_used"] = CONFIG["gains"]["common"]["supow"]
        report["catch_used"] = CONFIG["gains"]["common"]["catch"]

        # ---- stage 1: catch-gate ladder at supow 16000 ----
        # Diagnosis from the first overnight attempt (00:00-00:30, see
        # analysis/why_no_catch.py): supow < ~14000 cannot climb AT ALL
        # (42/42 probes stalled +-80 deg around hanging), while 16000
        # goes over the top constantly but rarely passes a 60 deg/s gate.
        # So: hold the proven supow=16000 and find the gentlest catch
        # gate that actually catches, gentle -> hot.
        report["stage"] = 1
        chosen_gate = None
        for gate in (90, 120, 150, 200):
            if time.monotonic() > t_end - STAGE4_RESERVE_S:
                raise CampaignStop("budget exhausted during gate ladder")
            cooldown_if_due()
            rig.set_verified("catch", gate)
            note(f"stage 1: gate ladder — supow=16000 catch={gate}")
            c, f = probes(5)
            report["supow_sweep"].append(
                {"supow": 16000, "catch": gate, "catches": c, "fences": f})
            note(f"  gate {gate}: {c}/5 catches, {f} fences")
            if c >= 3:
                chosen_gate = gate
                break
        if chosen_gate is None:
            # Last resort: slightly lower power at the hot gate (less
            # over-energization, maybe cleaner passes).
            cooldown_if_due()
            rig.set_verified("supow", 14000)
            rig.set_verified("catch", 200)
            note("stage 1 fallback: supow=14000 catch=200")
            c, f = probes(5)
            report["supow_sweep"].append(
                {"supow": 14000, "catch": 200, "catches": c, "fences": f})
            if c >= 3:
                CONFIG["gains"]["common"]["supow"] = 14000
                report["supow_used"] = 14000
                chosen_gate = 200
            else:
                raise CampaignStop(
                    "no catch gate works tonight even at supow 16000/14000 "
                    "— stopping rather than burning the night")
        CONFIG["gains"]["common"]["catch"] = chosen_gate
        report["catch_used"] = chosen_gate
        note(f"running the night at supow={report['supow_used']} "
             f"catch={chosen_gate}")

        # ---- stage 3: balance campaign, time-budgeted ----
        report["stage"] = 3
        note(f"stage 3: balance campaign until "
             f"T-{STAGE4_RESERVE_S / 60:.0f} min, supow="
             f"{report['supow_used']} catch={report['catch_used']}")
        best_trial = None
        dead_streak = 0
        rig_error_streak = 0
        while (time.monotonic() < t_end - STAGE4_RESERVE_S
               and report["n_points"] < MAX_POINTS):
            cooldown_if_due()
            try:
                best_trial = camp.run(1)
                rig_error_streak = 0
            except RigError as e:
                rig_error_streak += 1
                report["rig_errors"] += 1
                note(f"rig error #{rig_error_streak}: {e}")
                if rig_error_streak >= 3:
                    raise CampaignStop(
                        "3 consecutive rig errors — stopping early")
                # Recovery per spec: re-home, re-verify gains, continue.
                time.sleep(2.0)
                runner.home()
                runner.apply_gains()
                continue
            report["n_points"] += 1
            med = points[-1]["score"] if points else None
            if med is not None and med <= -800:
                dead_streak += 1
            else:
                dead_streak = 0
            if dead_streak >= DEAD_POINTS_STOP:
                raise CampaignStop(
                    f"{DEAD_POINTS_STOP} consecutive all-miss points — "
                    "swing-up degraded mid-night, stopping")

        # ---- stage 4: confirmation + restore baseline ----
        report["stage"] = 4
        if best_trial is not None:
            bp = best_trial.params
            report["best"] = {"params": bp, "score": best_trial.value}
            note(f"stage 4: confirming best {bp}")
            score, detail = camp.evaluate_point(bp["lqth"], bp["lqom"])
            report["confirmation"] = {"median_score": score, **detail}
            log({"confirmation": report["confirmation"],
                 "params": bp})
        report["stopped_because"] = "budget complete"

    except CampaignStop as e:
        report["stopped_because"] = f"CampaignStop: {e}"
        note(f"STOPPED: {e}")
    except Exception as e:
        report["stopped_because"] = f"{type(e).__name__}: {e}"
        note(f"UNEXPECTED ERROR: {e}")
        log({"traceback": traceback.format_exc()})
    finally:
        # Restore the baseline (non-negotiable #4) and leave the rig in
        # the safest possible state, best-effort at every step.
        try:
            g = CONFIG["gains"]["lqr"]
            rig.set_verified("lqth", g["lqth"])
            rig.set_verified("lqom", g["lqom"])
            note("baseline gains restored")
        except Exception as e:
            note(f"baseline restore failed ({e}) — gains reset on reboot "
                 "anyway")
        try:
            runner.damp(deep=True)
        except Exception:
            pass
        for cmd in ("c idle", "c disarm", "c disable"):
            try:
                tp.send_line(cmd)
                time.sleep(0.3)
            except Exception:
                pass
        keep_awake(False)
        hb.stop()
        tp.stop()

        # ---- morning report ----
        caught_ups = []
        for p in points:
            caught_ups.extend(p.get("upright_ms", []))
        lines = [
            f"# Overnight report — {report['started']}",
            "",
            f"- Stopped because: **{report['stopped_because']}**",
            f"- Reached stage: {report['stage']}",
            f"- Swing check: {report['swing_check']}",
            f"- supow sweep: {report['supow_sweep'] or '(not needed)'}",
            f"- Ran at: supow={report['supow_used']} "
            f"catch={report['catch_used']}",
            f"- Campaign points scored: {report['n_points']} "
            f"(cooldowns: {report['cooldowns']}, "
            f"rig errors: {report['rig_errors']})",
            f"- Best: {report['best']}",
            f"- Confirmation: {report['confirmation']}",
            "",
        ]
        if caught_ups:
            caught_ups.sort()
            med = statistics.median(caught_ups)
            lines += [
                f"## Balance upright_ms across all caught campaign trials",
                f"- n={len(caught_ups)}  median={med:.0f} ms  "
                f"max={max(caught_ups)} ms",
                f"- (Campaign B pre-fix reference: n=28, median 212 ms, "
                f"max 772 ms)",
                f"- all: {caught_ups}",
                "",
            ]
        lines += ["## Timeline", ""]
        lines += [f"- {n}" for n in report["notes"]]
        with open(report_path, "w", encoding="utf-8") as f_:
            f_.write("\n".join(lines) + "\n")
        log({"report": report})
        log_file.close()
        print(f"\nReport written: {report_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
