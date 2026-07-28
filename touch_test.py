#!/usr/bin/env python3
"""Right-switch trigger repeatability test (post-repair gate).
Home, then two gentle 40 mm/s touches of the right switch.
PASS: both slips within ±60 steps."""
import time

from tuner.config import CONFIG
from tuner import transport
from tuner.rig import Rig
from tuner.safety import Heartbeat
from tuner.trial import TrialRunner

port = transport.find_port(CONFIG["port"])
tp = transport.SerialTransport(port, CONFIG, read_only=False)
tp.start()
rig = Rig(tp, on_record=lambda rec: None)
hb = Heartbeat(tp)
hb.start()
runner = TrialRunner(rig, CONFIG)


def touch_right():
    rig.send("speed 40")
    rig.send("c softlim")
    ev = None
    try:
        rig.send("jog 1")
        ev = rig.wait_event(
            lambda e: e.get("ev") == "abort" and e.get("reason") == "limit",
            60, "gentle right-switch contact")
    finally:
        rig.send("c softlim")
    f = rig.fresh(0.4)
    rig.send(f"move {f['cart'] - 800}")
    rig.wait_event(lambda e: e.get("ev") == "episode"
                   and e.get("mode") == "Move"
                   and e.get("id", -1) > ev.get("id", -1), 20, "back off")
    rig.send("speed 150")
    return ev.get("slip")


try:
    rig.fresh(1.5)
    rig.send("c arm")
    rig.wait_frame(lambda f: f.get("armed") is True, 3, "armed")
    rig.send("c enable")
    rig.wait_frame(lambda f: f.get("enabled") is True, 5, "enabled")
    runner.home()
    a1 = touch_right()
    a2 = touch_right()
    ok = abs(a1) <= 60 and abs(a2) <= 60
    print(f"touch 1 slip = {a1}")
    print(f"touch 2 slip = {a2}")
    print(f"\nVERDICT: {'PASS — switch is trustworthy again' if ok else 'FAIL — still wandering'}")
finally:
    for cmd in ("c idle", "c disarm"):
        try:
            tp.send_line(cmd)
            time.sleep(0.3)
        except Exception:
            pass
    hb.stop()
    tp.stop()
