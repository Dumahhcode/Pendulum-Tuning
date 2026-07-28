#!/usr/bin/env python3
"""One bare swing-up for human observation (no trial machinery).

Sets catch gate to 30 so it rarely catches and just keeps pumping;
swings for 12 s, then idles, restores the gate, disarms. Watchdog armed
throughout so a script death stops the rig within 1 s.
"""
import time

from tuner.config import CONFIG
from tuner import transport
from tuner.rig import Rig
from tuner.safety import Heartbeat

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
    f = rig.fresh(0.5)
    if not f.get("homed"):
        print("homing first...")
        ep = f.get("ep", -1)
        rig.send("c home")
        rig.wait_event(lambda e: e.get("ev") == "home"
                       and e.get("result") == "ok", 60, "homing")
        rig.wait_frame(lambda fr: fr.get("homed")
                       and fr.get("mode") == "Idle", 20, "centered")
    if abs(abs(rig.fresh(0.5).get("theta", 0)) - 180) > 40:
        raise SystemExit("encoder zero looks wrong — not swinging blind")
    rig.set_verified("supow", 16000)
    rig.set_verified("catch", 30)      # keep swinging, rarely catch
    ep = rig.fresh(0.4).get("ep", -1)
    print("SWINGING for 12 s — watch when the cart reverses "
          "vs where the rod is (horizontal = by design, "
          "below horizontal mid-climb = bug)")
    rig.send("c swing")
    rig.wait_new_mode("Swing-up", ep, 4, "swing start")
    time.sleep(12)
    rig.send("c idle")
    time.sleep(0.5)
    rig.set_verified("catch", 90)      # restore the working gate
    print("done — idled, gate restored to 90")
finally:
    for cmd in ("c idle", "c disarm"):
        try:
            tp.send_line(cmd)
            time.sleep(0.3)
        except Exception:
            pass
    hb.stop()
    tp.stop()
