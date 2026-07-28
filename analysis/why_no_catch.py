"""Why did 42 probes catch nothing? For every telemetry frame near the
top (|theta|<12), what omega was the pendulum carrying? And per swing
episode: peak_theta, upright_ms, outcome. Answers whether the failure is
'never reaches the top' or 'always passes too hot' — and what catch gate
WOULD have caught."""
import json
import sys
import glob

path = sys.argv[1] if len(sys.argv) > 1 else \
    sorted(glob.glob("logs/overnight_*.jsonl"))[-1]

near_top = []          # (|omega|, supow_at_the_time)
episodes = []
supow = None
theta_rest = []

with open(path, encoding="utf-8") as f:
    for line in f:
        try:
            rec = json.loads(line).get("stream")
        except json.JSONDecodeError:
            continue
        if not isinstance(rec, dict):
            continue
        d = rec.get("data")
        if rec.get("kind") == "telemetry" and isinstance(d, dict):
            supow = d.get("supow", supow)
            if d.get("mode") == "Swing-up" and abs(d.get("theta", 999)) < 12:
                near_top.append((abs(d.get("omega", 0)), supow))
            if d.get("mode") == "Idle":
                theta_rest.append(d.get("theta", 0))
        elif rec.get("kind") == "event" and isinstance(d, dict):
            if d.get("ev") == "episode" and d.get("mode") == "Swing-up":
                episodes.append((supow, d.get("outcome"), d.get("dur_ms"),
                                 d.get("upright_ms"), d.get("peak_theta"),
                                 d.get("peak_omega")))

print(f"log: {path}")
print(f"\nSwing episodes: {len(episodes)}")
print("supow | outcome        | dur_ms | upright_ms | peak_th | peak_om")
for e in episodes:
    print("  ".join(str(x) for x in e))

print(f"\nFrames near top (|theta|<12) during swing-up: {len(near_top)}")
if near_top:
    oms = sorted(o for o, _ in near_top)
    n = len(oms)
    print(f"  |omega| min={oms[0]:.0f}  p10={oms[n//10]:.0f}  "
          f"median={oms[n//2]:.0f}  p90={oms[9*n//10]:.0f}  max={oms[-1]:.0f}")
    for gate in (60, 90, 120, 150, 200, 250):
        k = sum(1 for o in oms if o < gate)
        print(f"  frames with |omega| < {gate}: {k}  ({100*k/n:.0f}%)")
    print("  by supow (frames < 200 deg/s / total):")
    for sp in sorted({s for _, s in near_top if s}):
        sub = [o for o, s in near_top if s == sp]
        k = sum(1 for o in sub if o < 200)
        print(f"    supow {sp:.0f}: {k}/{len(sub)}")

# encoder-zero sanity: hanging at rest should read ~ +-180
tail = [t for t in theta_rest[-100:]]
if tail:
    import statistics as st
    print(f"\nIdle-frame theta (last {len(tail)}): "
          f"median {st.median(tail):.1f} (healthy zero: ~ +-180)")
