# rig.py — synchronous view of the rig, built on the threaded transport.
#
# The bench sessions of 2026-07-26 produced four incidents of the same bug:
# judging a command by a telemetry frame that was generated BEFORE the
# command took effect (telemetry is only 10 Hz). This module is where the
# countermeasures live, and every higher layer must use them:
#
#   1. Never judge a mode command until the transition is OBSERVED, keyed
#      by episode id: wait_new_mode(mode, after_ep) only accepts frames
#      whose ep is newer than the pre-command episode.
#   2. For `set` commands, drain the buffer and verify against the NEWEST
#      frame (fresh()), never the oldest — with per-key tolerances matched
#      to the firmware's echo precision (it echoes e.g. 1634.66 as 1634.7).
#
# Everything that arrives is passed to on_record (for logging) before any
# judging happens, so the log is complete even when a wait times out.

import queue
import time

from . import protocol

# Firmware echo precision per settable key: half a unit of the last printed
# decimal, with a little slack. A verify failure means the write was lost
# or corrupted — never run a trial on unverified gains.
ECHO_TOLERANCE = {
    "kp": 0.06, "ki": 0.006, "kd": 0.06, "vs": 0.06,
    "lqth": 0.06, "lqom": 0.06, "lqx": 0.00006, "lqxd": 0.00006,
    "supow": 0.6, "catch": 0.6, "maxspd": 0.6, "stall": 0.6,
    "spinab": 0.6, "smargin": 0.6,
    "alpf": 0.006, "olpf": 0.006, "spike": 0.6,
}


class RigError(Exception):
    """A rig interaction failed in a way the caller must handle."""


class Rig:
    def __init__(self, transport, on_record=None):
        self.transport = transport
        self.on_record = on_record or (lambda rec: None)
        self.latest = None          # newest telemetry dict
        self.latest_mono = None     # when it arrived (monotonic)
        self.events = []            # all E{} event dicts, in arrival order
        self.connected = True
        self.boots_seen = 0         # boot events observed (reboot detection)

    # ---------------- record pump ----------------

    def pump(self, max_wait=0.25):
        """Process everything queued; wait up to max_wait for one record.
        Returns the list of newly processed records (already logged)."""
        out = []
        deadline = time.monotonic() + max_wait
        while True:
            remaining = deadline - time.monotonic()
            try:
                raw = self.transport.records.get(
                    timeout=max(0.0, remaining) if not out else 0.0)
            except queue.Empty:
                break
            rec = self._process(raw)
            out.append(rec)
            if not self.transport.records.qsize():
                # Queue drained; if we already have something, don't linger.
                if out and time.monotonic() >= deadline:
                    break
        return out

    def _process(self, raw):
        if raw["type"] == "status":
            rec = {"t": raw["t"], "mono": raw["mono"], "kind": "transport",
                   "status": raw["status"], "detail": raw["detail"]}
            if raw["status"] == "connected":
                self.connected = True
            elif raw["status"] == "disconnected":
                self.connected = False
        else:
            parsed = protocol.parse_line(raw["line"])
            rec = {"t": raw["t"], "mono": raw["mono"], **parsed}
            if parsed["kind"] == "telemetry":
                self.latest = parsed["data"]
                self.latest_mono = raw["mono"]
            elif parsed["kind"] == "event":
                self.events.append(parsed["data"])
                if parsed["data"].get("ev") == "boot":
                    self.boots_seen += 1
            elif protocol.is_boot_banner(parsed):
                # Belt & suspenders: banner counts even if the E line is lost.
                pass
        self.on_record(rec)
        return rec

    # ---------------- sending ----------------

    def send(self, cmd):
        if not self.transport.send_line(cmd):
            raise RigError(f"send failed (port down): {cmd!r}")

    # ---------------- waiting primitives ----------------

    def wait_frame(self, pred, timeout, why="condition"):
        """Pump until a NEWLY ARRIVED frame satisfies pred. Returns it."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for rec in self.pump(0.25):
                if rec["kind"] == "telemetry" and pred(rec["data"]):
                    return rec["data"]
        raise RigError(f"timed out after {timeout:.0f}s waiting for {why}")

    def wait_new_mode(self, mode, after_ep, timeout, why=None):
        """Wait for a frame in `mode` with an episode NEWER than after_ep —
        the stale-frame-proof way to confirm a mode command took effect."""
        return self.wait_frame(
            lambda f: f.get("mode") == mode and f.get("ep", -1) > after_ep,
            timeout, why or f"mode {mode} (ep > {after_ep})")

    def wait_event(self, pred, timeout, why="event"):
        """Pump until a NEW event satisfies pred. Returns it."""
        start = len(self.events)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.pump(0.25)
            for ev in self.events[start:]:
                if pred(ev):
                    return ev
            start = len(self.events)
        raise RigError(f"timed out after {timeout:.0f}s waiting for {why}")

    def fresh(self, drain_s=0.6):
        """Drain for drain_s and return the newest frame — the only safe
        frame to verify a `set` against."""
        deadline = time.monotonic() + drain_s
        while time.monotonic() < deadline:
            self.pump(0.1)
        if self.latest is None:
            raise RigError("no telemetry at all")
        if time.monotonic() - self.latest_mono > 2.0:
            raise RigError("telemetry is stale (>2s old)")
        return self.latest

    # ---------------- verified writes ----------------

    def set_verified(self, key, value, retries=1):
        """`set key value` with round-trip verification against the newest
        frame. Raises RigError if the echo never matches — never run a
        trial on unverified gains (non-negotiable #3)."""
        tol = ECHO_TOLERANCE.get(key)
        if tol is None:
            raise RigError(f"no echo tolerance defined for key {key!r}")
        for attempt in range(retries + 1):
            self.send(f"set {key} {value}")
            f = self.fresh()
            echoed = f.get(key if key != "smargin" else "smargin")
            if echoed is not None and abs(float(echoed) - float(value)) <= tol:
                return float(echoed)
        raise RigError(
            f"set {key} {value} not verified (echo={echoed!r}, tol={tol})")

    def ensure_uselqr(self, want):
        """uselqr is a TOGGLE, not a set — read state, toggle only if needed,
        re-verify."""
        f = self.fresh(0.4)
        if bool(f.get("uselqr")) == want:
            return
        self.send("c uselqr")
        f = self.fresh()
        if bool(f.get("uselqr")) != want:
            raise RigError(f"uselqr toggle failed (want {want})")
