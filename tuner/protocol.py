# protocol.py — turns raw serial lines from the ESP32 into structured records.
#
# The firmware speaks three kinds of line (AUTOTUNER_HANDOFF.md section 2):
#
#   S{...json...}   telemetry, every 100 ms
#   E{...json...}   structured events (added in Phase 1a; parsed here already
#                   so the logger is ready for them)
#   anything else   free-text diagnostics (homing faults, abort messages,
#                   boot banner). These must be captured, never discarded —
#                   for several failure modes they are the only signal.
#
# Every parsed line becomes a dict with a "kind" field:
#   {"kind": "telemetry",   "data": {...}}
#   {"kind": "event",       "data": {...}}
#   {"kind": "text",        "raw": "..."}
#   {"kind": "parse_error", "raw": "...", "error": "..."}
#
# A parse error NEVER raises — the raw line is preserved in the record so
# nothing is ever lost, and the caller can count errors for the Phase 0 gate
# ("10 minutes with no parse errors").

import json

# The firmware prints this on boot. Seeing it mid-session means the board
# rebooted — e.g. our opening of the port reset it, or it crashed.
BOOT_BANNER_FRAGMENT = "Pendulum v3 boot"


def parse_line(line: str) -> dict:
    """Classify and parse one newline-stripped line from the ESP32."""
    if line.startswith("S{"):
        return _parse_json_line(line, "telemetry")
    if line.startswith("E{"):
        return _parse_json_line(line, "event")
    return {"kind": "text", "raw": line}


def _parse_json_line(line: str, kind: str) -> dict:
    try:
        data = json.loads(line[1:])   # strip the S / E prefix
    except json.JSONDecodeError as e:
        return {"kind": "parse_error", "raw": line, "error": str(e)}
    if not isinstance(data, dict):
        return {"kind": "parse_error", "raw": line,
                "error": "JSON was not an object"}
    return {"kind": kind, "data": data}


def is_boot_banner(record: dict) -> bool:
    """True if this record is the firmware's boot message."""
    return record["kind"] == "text" and BOOT_BANNER_FRAGMENT in record["raw"]
