# bench.py — manual bench-test driver. The command-line equivalent of
# clicking buttons in the browser UI, with telemetry watching built in.
#
# This is a HUMAN-SUPERVISED tool: someone must be at the rig, ready to
# kill power. It is not part of the autonomous tuner (that arrives with
# its own safety layers in Phase 2+).
#
# Usage:  python bench.py <step>
#   status      show one parsed telemetry frame
#   home        run homing, report the measured track + soft-limit window
#   jogleft     jog left until the firmware stops it; report where and why
#   jogright    same to the right
#   backstop    soft limits OFF, slow-jog into the left switch to prove the
#               hard stop still works, then soft limits back ON
#   swing       zero-from-hanging, then swing-up for up to 30 s; report
#               cart excursion vs the soft window and any switch contact
#   idle        send 'c idle' (stop everything)
#
# Every step ends by commanding idle, even on error/Ctrl+C.

import json
import sys
import time

import serial

PORT = "COM3"
BAUD = 115200


class Rig:
    def __init__(self):
        s = serial.Serial()
        s.port = PORT
        s.baudrate = BAUD
        s.timeout = 0.2
        # Deasserted control lines = no reset on open (see Phase 0 notes).
        s.dtr = False
        s.rts = False
        s.open()
        s.reset_input_buffer()
        self.ser = s
        self.buf = b""

    def send(self, line):
        print(f"  -> {line}")
        self.ser.write((line + "\n").encode())

    def frames(self, seconds):
        """Yield parsed telemetry dicts for the given duration."""
        t0 = time.monotonic()
        first_dropped = False
        while time.monotonic() - t0 < seconds:
            self.buf += self.ser.read(self.ser.in_waiting or 1)
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                line = raw.decode("utf-8", errors="replace").strip("\r")
                if not first_dropped:        # first line may be a fragment
                    first_dropped = True
                    continue
                if line.startswith("S{"):
                    try:
                        yield json.loads(line[1:])
                    except json.JSONDecodeError:
                        pass
                elif line:
                    print(f"  [firmware] {line}")

    def one_frame(self, timeout=3):
        for f in self.frames(timeout):
            return f
        raise RuntimeError("no telemetry received")

    def wait_mode(self, want, timeout=2.0):
        """Wait until telemetry reports the given mode. Telemetry is only
        10 Hz, so the first frame after sending a command is often STALE —
        generated before the command took effect. Judging that frame caused
        false 'went idle early' failures (bench bug, 2026-07-26). Always
        confirm the mode transition happened before judging the outcome."""
        for f in self.frames(timeout):
            if f["mode"] == want:
                return True
        return False

    def idle(self):
        try:
            self.send("c idle")
        except Exception:
            pass

    def close(self):
        self.idle()
        time.sleep(0.3)
        self.ser.close()


def show(f):
    print(f"  mode={f['mode']} theta={f['theta']:.1f} omega={f['omega']:.0f} "
          f"cart={f['cart']} ({f['cartmm']}mm) homed={f['homed']} "
          f"soft={f.get('soft')} smin={f.get('smin')} smax={f.get('smax')} "
          f"limL={f['limL']} limR={f['limR']}")


def step_status(r):
    show(r.one_frame())


def step_home(r):
    r.send("c home")
    # Must SEE homing start before waiting for it to finish — a stale
    # pre-command frame can still show homed=True from the previous homing.
    if not r.wait_mode("Homing"):
        print("Home command did not take — retry the step.")
        return
    for f in r.frames(40):
        if f["homed"] and f["mode"] == "Idle":
            print("HOMED.")
            show(f)
            track = f["cmax"] - f["cmin"]
            usable = f["smax"] - f["smin"]
            print(f"  track = {track} steps ({track/40.0:.0f} mm), "
                  f"usable inside soft limits = {usable} steps "
                  f"({usable/40.0:.0f} mm)")
            return
    print("TIMED OUT waiting for homing to finish — check the rig.")


def _jog(r, direction):
    name = "left" if direction < 0 else "right"
    lim_key = "limL" if direction < 0 else "limR"
    soft_key = "smin" if direction < 0 else "smax"
    r.send(f"jog {direction}")
    if not r.wait_mode("Move"):
        print("Jog command did not take (mode never became Move) — possible "
              "FastAccelStepper ignored-moveTo glitch. Retry the step.")
        return
    last = None
    for f in r.frames(30):
        last = f
        if f[lim_key]:
            print(f"FAIL: {lim_key} switch was PRESSED — soft limit did not "
                  f"stop the cart in time.")
            show(f)
            return
        if f["mode"] == "Idle":
            dist = abs(f["cart"] - f[soft_key])
            print(f"PASS: cart stopped itself jogging {name}.")
            show(f)
            print(f"  stopped {dist} steps ({dist/40.0:.1f} mm) from the "
                  f"soft boundary; switch not touched.")
            return
    print("TIMED OUT — cart still moving? Sending idle.")
    if last:
        show(last)


def step_jogleft(r):
    _jog(r, -1)


def step_jogright(r):
    _jog(r, +1)


def step_backstop(r):
    f = r.one_frame()
    if not f["homed"]:
        print("Home first (python bench.py home).")
        return
    print("Disabling soft limits, slow-jogging LEFT into the switch...")
    r.send("c softlim")
    r.send("speed 50")
    time.sleep(0.2)
    try:
        r.send("jog -1")
        if not r.wait_mode("Move"):
            print("Jog command did not take — retry the step.")
            return
        for f in r.frames(45):
            if f["limL"]:
                print("PASS: hard limit switch stopped the cart with soft "
                      "limits off.")
                show(f)
                break
            if f["mode"] == "Idle" and not f["limL"]:
                # Idle without the switch = something else stopped us.
                print("Unexpected: went idle before reaching the switch.")
                show(f)
                break
        else:
            print("TIMED OUT before reaching the switch.")
    finally:
        r.send("c softlim")   # soft limits back ON
        r.send("speed 150")
        # confirm re-enabled
        f = r.one_frame()
        print(f"  soft limits re-enabled: soft={f.get('soft')}, "
              f"jog speed restored.")


def step_swing(r):
    f = r.one_frame()
    if not f["homed"]:
        print("Home first (python bench.py home).")
        return
    print("Zeroing from hanging — pendulum must be HANGING STILL, hands off.")
    r.send("c zerohanging")
    time.sleep(1.0)
    f = r.one_frame()
    print(f"  after zero: theta={f['theta']:.1f} (should be near +/-180)")
    if abs(abs(f["theta"]) - 180.0) > 15:
        print("  theta is not near +/-180 — zero looks wrong, NOT swinging.")
        return
    print("Starting swing-up (30 s max). Watch the rig!")
    r.send("c swing")
    if not r.wait_mode("Swing-up"):
        print("Swing command did not take — retry the step.")
        return
    lo, hi = 10**9, -10**9
    hit = False
    caught = False
    try:
        for f in r.frames(30):
            lo = min(lo, f["cart"])
            hi = max(hi, f["cart"])
            if f["limL"] or f["limR"]:
                hit = True
                print("SWITCH CONTACT during swing-up!")
                show(f)
                break
            if f["mode"] in ("Balance", "LQR"):
                caught = True
                print("CAUGHT — handed off to balance. Letting it run 5 s...")
                for g in r.frames(5):
                    lo = min(lo, g["cart"])
                    hi = max(hi, g["cart"])
                break
            if f["mode"] == "Idle":
                print("Went idle (abort or fell). That's fine for this test.")
                break
    finally:
        r.send("c idle")
    f = r.one_frame()
    print(f"\nRESULT: cart ranged {lo}..{hi} steps; soft window "
          f"{f.get('smin')}..{f.get('smax')}; "
          f"switch contact: {'YES - FAIL' if hit else 'no'}; "
          f"caught upright: {caught}")
    margin_l = lo - f.get("smin", 0)
    margin_r = f.get("smax", 0) - hi
    print(f"  closest approach: {margin_l} steps past-left, "
          f"{margin_r} steps short-of-right (negative = crossed the "
          f"soft line while decelerating)")


STEPS = {"status": step_status, "home": step_home, "jogleft": step_jogleft,
         "jogright": step_jogright, "backstop": step_backstop,
         "swing": step_swing, "idle": lambda r: r.idle()}


def main():
    if len(sys.argv) != 2 or sys.argv[1] not in STEPS:
        print("usage: python bench.py "
              "[status|home|jogleft|jogright|backstop|swing|idle]")
        return 1
    r = Rig()
    try:
        STEPS[sys.argv[1]](r)
    finally:
        r.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
