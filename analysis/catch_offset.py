"""Pair catch events with the LQR episode that followed them: does catch
quality (omega, cart offset) predict upright_ms? And which gains made
Campaign B's outliers?"""
import json
import glob

def stream(path):
    with open(path, encoding="utf-8") as f:
        for line in f:
            try:
                rec = json.loads(line)
            except json.JSONDecodeError:
                continue
            yield rec.get("stream", rec), rec

def pairs_and_trials(paths):
    pairs = []          # (catch_omega, catch_offset, upright_ms, file)
    trials = []         # consolidated trial records with gains
    for p in paths:
        last_catch = None
        cctr = None
        for inner, full in stream(p):
            if not isinstance(inner, dict):
                continue
            if inner.get("kind") == "telemetry":
                cctr = inner["data"].get("cctr", cctr)
            elif inner.get("kind") == "event":
                d = inner["data"]
                if d.get("ev") == "catch":
                    last_catch = d
                elif (d.get("ev") == "episode" and d.get("mode") == "LQR"
                      and d.get("caught")):
                    if last_catch is not None and cctr:
                        off = abs(last_catch["cart"] - cctr)
                        pairs.append((abs(last_catch["omega"]), off,
                                      d["upright_ms"]))
                    last_catch = None
            if "trial" in full:
                trials.append(full["trial"])
    return pairs, trials

camp_pairs, camp_trials = pairs_and_trials(
    sorted(glob.glob("logs/campaign_balance_*.jsonl")))
ton_pairs, _ = pairs_and_trials(["logs/trials_20260726_212253.jsonl"])

print("Campaign B: catch_omega, catch_offset_steps -> upright_ms")
for om, off, up in sorted(camp_pairs, key=lambda x: -x[2]):
    print(f"  omega {om:6.1f}  offset {off:5.0f}  ->  {up:5.0f} ms")

print("\nTonight:")
for om, off, up in sorted(ton_pairs, key=lambda x: -x[2]):
    print(f"  omega {om:6.1f}  offset {off:5.0f}  ->  {up:5.0f} ms")

if camp_pairs:
    import statistics as st
    ups = [u for _, _, u in camp_pairs]
    offs = [o for _, o, _ in camp_pairs]
    n = len(camp_pairs)
    # crude split: below/above median offset
    mo = st.median(offs)
    lo = [u for _, o, u in camp_pairs if o <= mo]
    hi = [u for _, o, u in camp_pairs if o > mo]
    print(f"\nCampaign B: median upright for catch offset <= {mo:.0f}: "
          f"{st.median(lo):.0f} ms (n={len(lo)}), "
          f"> {mo:.0f}: {st.median(hi):.0f} ms (n={len(hi)})")

# gains behind the outliers, if trial records carry them
best = [t for t in camp_trials
        if isinstance(t, dict) and t.get("upright_ms", 0) > 300]
if best:
    print("\nCampaign B trials with upright > 300 ms:")
    for t in best:
        print("  ", {k: t.get(k) for k in
                     ("lqth", "lqom", "upright_ms", "score", "outcome")})
else:
    keys = set()
    for t in camp_trials[:5]:
        if isinstance(t, dict):
            keys.update(t.keys())
    print("\n(trial-record keys available:", sorted(keys)[:20], ")")
