# phase0.py — Phase 0: read-only telemetry logger.
#
# What it does:
#   - connects to the ESP32 over USB serial
#   - parses the S{...} telemetry stream and captures every free-text line
#   - writes everything to an append-only JSONL log, one line per record
#   - prints a one-line live summary every second
#
# What it does NOT do: send anything. Not one byte. The transport layer is
# opened in read-only mode and will raise an exception if any code tries.
#
# Run it:            python phase0.py
# Stop it:           Ctrl+C  (prints a summary and the Phase 0 gate verdict)
#
# Phase 0 gate (AUTOTUNER_HANDOFF.md section 7): runs 10 minutes with no
# parse errors, and values move sensibly when the pendulum is moved by hand.

import json
import os
import queue
import sys
import time

from tuner.config import CONFIG
from tuner import protocol, transport


def open_log_file():
    log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           CONFIG["log_dir"])
    os.makedirs(log_dir, exist_ok=True)
    name = time.strftime("phase0_%Y%m%d_%H%M%S.jsonl")
    path = os.path.join(log_dir, name)
    # buffering=1 = line buffered; we also flush explicitly per record so a
    # hard kill loses at most the record being written.
    return open(path, "a", buffering=1, encoding="utf-8"), path


def fmt_status(uptime_s, telem, counts):
    """One-line live summary from the most recent telemetry frame."""
    if telem is None:
        state = "waiting for first telemetry frame..."
    else:
        state = (f"mode={telem.get('mode', '?'):9s}"
                 f" theta={telem.get('theta', float('nan')):8.2f}"
                 f" omega={telem.get('omega', float('nan')):8.1f}"
                 f" cart={telem.get('cartmm', float('nan')):7.1f}mm"
                 f" homed={'Y' if telem.get('homed') else 'n'}"
                 f" limL={'!' if telem.get('limL') else '-'}"
                 f" limR={'!' if telem.get('limR') else '-'}")
    return (f"[{uptime_s:6.0f}s] {state}  "
            f"| frames={counts['telemetry']} text={counts['text']} "
            f"errors={counts['parse_error']}")


def main():
    print("Phase 0 telemetry logger — READ ONLY, sends nothing.")
    print("Close the Arduino Serial Monitor and the browser UI first;")
    print("only one program can hold the COM port.\n")

    try:
        port = transport.find_port(CONFIG["port"])
    except RuntimeError as e:
        print(str(e))
        return 1

    print(f"Using port: {port}")
    log_file, log_path = open_log_file()
    print(f"Logging to: {log_path}\n")

    tp = transport.SerialTransport(port, CONFIG, read_only=True)
    try:
        tp.start()
    except Exception as e:
        print(f"Could not open {port}: {e}")
        print("Most common cause: another program (browser UI, Serial "
              "Monitor) is holding the port.")
        return 1

    counts = {"telemetry": 0, "event": 0, "text": 0, "parse_error": 0}
    start_mono = time.monotonic()
    last_status_print = 0.0
    last_telem = None            # most recent parsed telemetry dict
    last_telem_mono = None       # when it arrived (monotonic)
    max_gap = 0.0                # longest observed gap between frames
    gap_warned = False           # so each gap warns once, not continuously
    boot_banners = 0
    connected = True
    connect_mono = time.monotonic()   # when the current connection opened
    pulsed_since_connect = False # one silent-recovery reset per connection
    last_pulse_mono = -1e9       # to suppress reboot warnings we caused

    def log_record(rec):
        log_file.write(json.dumps(rec) + "\n")
        log_file.flush()

    try:
        while True:
            try:
                rec = tp.records.get(timeout=0.25)
            except queue.Empty:
                rec = None

            now_mono = time.monotonic()

            if rec is not None and rec["type"] == "status":
                # Connect / disconnect / reset-pulse events from the transport.
                log_record({"t": rec["t"], "mono": rec["mono"],
                            "kind": "transport", "status": rec["status"],
                            "detail": rec["detail"]})
                if rec["status"] == "connected":
                    connected = True
                    connect_mono = rec["mono"]
                    pulsed_since_connect = False
                elif rec["status"] == "disconnected":
                    connected = False
                print(f"\n*** serial {rec['status']}: {rec['detail']}")

            elif rec is not None:
                parsed = protocol.parse_line(rec["line"])
                counts[parsed["kind"]] += 1
                out = {"t": rec["t"], "mono": rec["mono"], **parsed}
                log_record(out)

                if parsed["kind"] == "telemetry":
                    if last_telem_mono is not None:
                        gap = rec["mono"] - last_telem_mono
                        max_gap = max(max_gap, gap)
                    last_telem = parsed["data"]
                    last_telem_mono = rec["mono"]
                    gap_warned = False
                elif parsed["kind"] == "parse_error":
                    print(f"\n*** PARSE ERROR: {parsed['error']}\n"
                          f"    raw: {parsed['raw']!r}")
                elif protocol.is_boot_banner(parsed):
                    boot_banners += 1
                    expected = now_mono - last_pulse_mono < 8.0
                    if not expected and (boot_banners > 1
                                         or counts["telemetry"] > 0):
                        print("\n*** WARNING: board rebooted mid-session "
                              "(boot banner seen, and not one we caused "
                              "with a recovery reset).")

            # Silent-board recovery: connected but no telemetry for a while
            # -> the board is probably stuck in bootloader mode (a known
            # state on this hardware). Pulse the reset line once per
            # connection — same as pressing the RST button, sends no data.
            if connected and not pulsed_since_connect:
                since = now_mono - max(last_telem_mono or connect_mono,
                                       connect_mono)
                if since > CONFIG["silent_reset_s"]:
                    pulsed_since_connect = True
                    last_pulse_mono = now_mono
                    print("\n*** no telemetry since connect — pulsing reset "
                          "line to recover the board (same as pressing RST)")
                    tp.reset_pulse()

            # Telemetry silence check (spec treats >2 s as a disconnect).
            if (connected and last_telem_mono is not None and not gap_warned
                    and now_mono - last_telem_mono > CONFIG["telemetry_gap_warn_s"]):
                gap_warned = True
                print(f"\n*** WARNING: no telemetry for "
                      f"{now_mono - last_telem_mono:.1f}s while connected")

            # Live status line, once per status_period_s.
            if now_mono - last_status_print >= CONFIG["status_period_s"]:
                last_status_print = now_mono
                print(fmt_status(now_mono - start_mono, last_telem, counts))

    except KeyboardInterrupt:
        pass
    finally:
        tp.stop()
        log_file.close()

    # ---------------- summary + gate verdict ----------------
    dur = time.monotonic() - start_mono
    print("\n" + "=" * 60)
    print("PHASE 0 SUMMARY")
    print("=" * 60)
    print(f"  duration            {dur:8.0f} s")
    print(f"  telemetry frames    {counts['telemetry']:8d}"
          f"   ({counts['telemetry'] / dur if dur else 0:.1f}/s — expect ~10)")
    print(f"  event lines         {counts['event']:8d}")
    print(f"  free-text lines     {counts['text']:8d}")
    print(f"  parse errors        {counts['parse_error']:8d}")
    print(f"  longest frame gap   {max_gap:8.2f} s")
    print(f"  board reboots seen  {boot_banners:8d}")
    print(f"  log file            {log_path}")
    print()
    gate_time = dur >= 600
    gate_parse = counts["parse_error"] == 0 and counts["telemetry"] > 0
    print("  Phase 0 gate:")
    print(f"    ran >= 10 min:      {'PASS' if gate_time else 'not yet'}")
    print(f"    zero parse errors:  {'PASS' if gate_parse else 'FAIL'}")
    print("    values move when pendulum moved by hand:  <-- your call, "
          "watch the live theta/omega")
    print("=" * 60)
    return 0


if __name__ == "__main__":
    sys.exit(main())
