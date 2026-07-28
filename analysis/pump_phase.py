"""Was the swing-up pump pushing the right way? For consecutive 10 Hz
frames in Swing-up mode, compare actual cart motion direction
(sign of delta-cart) against the pump law sign(omega*cos(theta))*swingSign.
Reports the mismatch fraction, split by |omega| (apex vs mid-swing) —
sign flicker near the apex is the early-reversal signature.

Usage: python analysis/pump_phase.py <log.jsonl> [more logs...]
"""
import json
import math
import sys

SWING_SIGN = -1.0

def frames(path):
    with open(path, encoding="utf-8") as f:
        for line in f:
            try:
                rec = json.loads(line).get("stream")
            except json.JSONDecodeError:
                continue
            if isinstance(rec, dict) and rec.get("kind") == "telemetry":
                yield rec["data"]

for path in sys.argv[1:]:
    match = mism = 0
    apex_match = apex_mism = 0
    prev = None
    for d in frames(path):
        if d.get("mode") != "Swing-up":
            prev = None
            continue
        if prev is not None and d.get("ep") == prev.get("ep"):
            dc = d["cart"] - prev["cart"]
            if abs(dc) >= 5:  # cart actually moving
                th = math.radians(prev["theta"])
                want = prev["omega"] * math.cos(th) * SWING_SIGN
                if abs(want) > 1e-6:
                    ok = (dc > 0) == (want > 0)
                    hot = abs(prev["omega"]) > 150   # mid-swing vs apex-ish
                    if ok:
                        match += 1
                        if not hot:
                            apex_match += 1
                    else:
                        mism += 1
                        if not hot:
                            apex_mism += 1
        prev = d
    tot = match + mism
    atot = apex_match + apex_mism
    print(f"{path}")
    if tot:
        print(f"  frames judged: {tot}   wrong-direction: {mism} "
              f"({100 * mism / tot:.1f}%)")
    if atot:
        print(f"  near-apex (|omega|<150): {atot}   wrong: {apex_mism} "
              f"({100 * apex_mism / atot:.1f}%)")
