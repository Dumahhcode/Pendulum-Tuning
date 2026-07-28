#!/usr/bin/env python3
"""Live switch-state watcher with stream liveness ticks (read-only).
Shows every limL/limR transition for 20 s plus an [alive] tick every
5 s proving telemetry is flowing. Press switches by hand to test."""
import time

from tuner.config import CONFIG
from tuner import transport
from tuner.rig import Rig

port = transport.find_port(CONFIG["port"])
tp = transport.SerialTransport(port, CONFIG, read_only=True)
tp.start()
rig = Rig(tp, on_record=lambda r: None)
print("20 s: press BOTH switches alternately, firm clicks")
last = {}
t0 = time.monotonic()
tick = 0.0
while time.monotonic() - t0 < 20:
    rig.pump(0.2)
    el = time.monotonic() - t0
    if rig.latest and el > tick:
        tick += 5.0
        print("  [alive] t=%4.1fs fw_ms=%s theta=%s"
              % (el, rig.latest.get("ms"), rig.latest.get("theta")))
    if rig.latest:
        for k in ("limL", "limR"):
            cur = rig.latest.get(k)
            if last.get(k) != cur:
                print("  %5.1fs  %s -> %s" % (el, k, cur))
                last[k] = cur
print("done")
tp.stop()
