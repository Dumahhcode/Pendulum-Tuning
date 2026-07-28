"""Compare tonight's post-fix LQR balance episodes against Campaign B's."""
import json
import glob

def lqr_episodes(path):
    out = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            try:
                rec = json.loads(line)
            except json.JSONDecodeError:
                continue
            inner = rec.get("stream", rec)
            if not isinstance(inner, dict):
                continue
            d = inner.get("data")
            if inner.get("kind") == "event" and isinstance(d, dict) \
                    and d.get("ev") == "episode" and d.get("mode") == "LQR" \
                    and d.get("caught"):
                out.append(d)
    # dedup by (id, ms)
    seen = set()
    uniq = []
    for e in out:
        k = (e.get("id"), e.get("ms"))
        if k not in seen:
            seen.add(k)
            uniq.append(e)
    return uniq

def summarize(name, eps):
    if not eps:
        print(f"{name}: no caught LQR episodes")
        return
    ups = sorted(e["upright_ms"] for e in eps)
    n = len(ups)
    med = ups[n // 2] if n % 2 else (ups[n//2 - 1] + ups[n//2]) / 2
    print(f"{name}: n={n}  median={med:.0f} ms  max={max(ups)} ms")
    print(f"   all upright_ms: {ups}")

camp = []
for p in sorted(glob.glob("logs/campaign_balance_*.jsonl")):
    camp.extend(lqr_episodes(p))
summarize("Campaign B (pre-fix, gate 60)", camp)

tonight = lqr_episodes("logs/trials_20260726_212253.jsonl")
summarize("Tonight (post-fix, new gains, gate 60)", tonight)

# catch conditions for tonight's episodes' preceding catch events
print("\nCampaign B upright_ms > 300:",
      sorted(e["upright_ms"] for e in camp if e["upright_ms"] > 300))
