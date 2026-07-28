#!/usr/bin/env python3
"""Drift diagnosis + supow re-scan for the post-tightening drivetrain.

Part 1 — where does the count drift come from?
  home -> gentle jog into the RIGHT switch (slip A: switch repeatability,
  no dynamics) -> back off, gentle jog again (slip A2) -> 20 s full-power
  swing (no fence contact expected) -> gentle jog into right switch
  (slip B: drift accumulated DURING swinging) -> re-home.
  A/A2 ~ 0, B large  -> drift happens while swinging (motor/belt yields
                        under back-drive; manage it, don't chase it)
  A or A2 large      -> the switch trigger point itself wanders (hardware)

Part 2 — right-size the pump for the healthier drivetrain:
  4 swing probes each at supow 12000/13000/14000/16000, catch 90.
  Reports catches/fences per power. The gentlest power that climbs and
  catches is the new working point.

HUMAN WATCHING THE RIG.  Run: python diagnose_drift.py
"""
import json
import os
import time

from tuner.config import CONFIG
from tuner import transport
from tuner.rig import Rig, RigError
from tuner.safety import Heartbeat
from tuner.trial import TrialRunner, CampaignStop
from tuner.campaign import SwingCampaign

POWERS = [12000, 13000, 14000, 16000]
PROBES = 4


def main():
    CONFIG["controller"] = "lqr"
    CONFIG["gains"]["common"]["catch"] = 90

    log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           CONFIG["log_dir"])
    path = os.path.join(log_dir,
                        time.strftime("diagnose_%Y%m%d_%H%M%S.jsonl"))
    log_file = open(path, "a", buffering=1, encoding="utf-8")

    def log(obj):
        log_file.write(json.dumps(obj) + "\n")

    print(f"Drift diagnosis + supow scan. Logging to {path}\n")
    port = transport.find_port(CONFIG["port"])
    tp = transport.SerialTransport(port, CONFIG, read_only=False)
    tp.start()
    rig = Rig(tp, on_record=lambda rec: log({"stream": rec}))
    hb = Heartbeat(tp)
    hb.start()
    runner = TrialRunner(rig, CONFIG)
    swing = SwingCampaign(runner, CONFIG, log)

    def touch_right():
        """Gently jog into the right switch; return the slip the abort
        event reports; then back off 800 steps. Uses the slow manual
        speed so there is no dynamic overshoot to speak of."""
        rig.send("speed 40")                  # 40 mm/s, gentle
        ev_start = len(rig.events)
        rig.send("c softlim")                 # OFF so we can reach it
        rig.send("jog 1")
        ev = rig.wait_event(
            lambda e: e.get("ev") == "abort" and e.get("reason") == "limit",
            40, "gentle right-switch contact")
        rig.send("c softlim")                 # back ON
        f = rig.fresh(0.4)
        rig.send(f"move {f['cart'] - 800}")
        rig.wait_event(lambda e: e.get("ev") == "episode"
                       and e.get("mode") == "Move"
                       and e.get("id", -1) > ev.get("id", -1), 20, "back off")
        rig.send("speed 150")
        return ev.get("slip")

    try:
        rig.pump(1.5)
        rig.send("c enable")
        rig.wait_frame(lambda fr: fr.get("enabled") is True, 5, "enabled")
        runner.session_start()

        print("== PART 1: where does the drift come from? ==")
        a1 = touch_right()
        a2 = touch_right()
        print(f"  switch repeatability: slip A1={a1}  A2={a2} "
              f"(healthy: within ~±60)")

        rig.set_verified("supow", 16000)
        rig.set_verified("catch", 30)         # keep swinging
        ep = rig.fresh(0.4).get("ep", -1)
        print("  20 s full-power swing...")
        rig.send("c swing")
        rig.wait_new_mode("Swing-up", ep, 4, "swing start")
        time.sleep(20)
        rig.send("c idle")
        time.sleep(1.0)
        b = touch_right()
        print(f"  drift accumulated during swinging: slip B={b}")
        log({"drift_diag": {"a1": a1, "a2": a2, "b": b}})
        runner.home()
        rig.set_verified("catch", 90)

        print("\n== PART 2: supow scan at catch 90 ==")
        results = []
        for p in POWERS:
            rig.set_verified("supow", p)
            c = f = 0
            for i in range(PROBES):
                pr = swing.probe()
                c += pr["caught"]
                f += pr["fence"]
                print(f"  supow {p}, probe {i + 1}/{PROBES}: "
                      f"{'CATCH' if pr['caught'] else 'miss'}"
                      f"{' +fence' if pr['fence'] else ''}")
            results.append({"supow": p, "catches": c, "fences": f})
            log({"supow_scan": results[-1]})
            if c >= 3 and f == 0:
                print(f"  -> supow {p} is clean; stopping scan early")
                break

        print("\n== RESULTS ==")
        print(f"switch repeatability A1={a1} A2={a2}; swing drift B={b}")
        for r in results:
            print(f"supow {r['supow']}: {r['catches']}/{PROBES} catches, "
                  f"{r['fences']} fences")
    except (CampaignStop, RigError) as e:
        print(f"\nSTOPPED: {e}")
        log({"stopped": str(e)})
    finally:
        for cmd in ("c idle", "c disarm"):
            try:
                tp.send_line(cmd)
                time.sleep(0.3)
            except Exception:
                pass
        hb.stop()
        tp.stop()
        log_file.close()
    return 0


if __name__ == "__main__":
    import sys
    sys.exit(main())
