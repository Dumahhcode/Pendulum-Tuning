#!/usr/bin/env python3
"""Post-tightening slip verification: home -> 20 s of full-power
swing-up (catch 30, so it keeps pumping) -> home again. Reports any
limit/slip events during the swing and the track-length drift between
the two homings. Healthy: no limit events, drift within ~±60 steps."""
import time

from tuner.config import CONFIG
from tuner import transport
from tuner.rig import Rig
from tuner.safety import Heartbeat


def home(rig):
    ep = rig.fresh(0.4).get("ep", -1)
    rig.send("c home")
    ev = rig.wait_event(lambda e: e.get("ev") == "home", 60, "homing")
    if ev.get("result") != "ok":
        raise SystemExit(f"HOMING FAULT: {ev}")
    rig.wait_frame(lambda fr: fr.get("homed") and fr.get("mode") == "Idle",
                   20, "centered")
    return ev["cmax"] - ev["cmin"]


port = transport.find_port(CONFIG["port"])
tp = transport.SerialTransport(port, CONFIG, read_only=False)
tp.start()
rig = Rig(tp, on_record=lambda rec: None)
hb = Heartbeat(tp)
hb.start()
try:
    rig.fresh(1.5)
    rig.send("c arm")
    rig.wait_frame(lambda f: f.get("armed") is True, 3, "armed")
    rig.send("c enable")
    rig.wait_frame(lambda f: f.get("enabled") is True, 5, "enabled")

    track1 = home(rig)
    print(f"homing 1: track = {track1} steps")
    if abs(abs(rig.fresh(0.5).get("theta", 0)) - 180) > 40:
        raise SystemExit("encoder zero looks wrong — aborting")

    rig.set_verified("supow", 16000)
    rig.set_verified("catch", 30)
    ev_start = len(rig.events)
    ep = rig.fresh(0.4).get("ep", -1)
    print("20 s of full-power swing-up (the abusive load)...")
    rig.send("c swing")
    rig.wait_new_mode("Swing-up", ep, 4, "swing start")
    t0 = time.monotonic()
    while time.monotonic() - t0 < 20:
        rig.pump(0.25)
        if any(e.get("ev") == "abort" and e.get("reason") == "limit"
               for e in rig.events[ev_start:]):
            break
    rig.send("c idle")
    time.sleep(0.5)

    slips = [e for e in rig.events[ev_start:]
             if e.get("ev") == "abort" and e.get("reason") == "limit"]
    for s in slips:
        print(f"  LIMIT HIT during swing: which={s.get('which')} "
              f"slip={s.get('slip')}")
    if not slips:
        print("  no limit contact during the swing ✓")

    track2 = home(rig)
    drift = track2 - track1
    print(f"homing 2: track = {track2} steps  (drift {drift:+d})")
    rig.set_verified("catch", 90)
    verdict = "PASS" if (not slips and abs(drift) <= 100) else "FAIL"
    print(f"\nVERDICT: {verdict}  (healthy: no limit hits, |drift| <= 100)")
finally:
    for cmd in ("c idle", "c disarm"):
        try:
            tp.send_line(cmd)
            time.sleep(0.3)
        except Exception:
            pass
    hb.stop()
    tp.stop()
