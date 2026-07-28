#!/usr/bin/env python3
"""Filter-lag probe (2026-07-27) — the no-firmware test of the wall's
suspected mechanism.

Hypothesis: the ~200 ms balance wall is sensor latency — OMEGA_LPF 0.75
adds ~15 ms of lag (tau_fall is 182 ms) because the 0.35-deg encoder
quantization demands heavy smoothing. If lighter filtering helps before
noise hurts, latency is confirmed as the binding constraint and a proper
state estimator (firmware T3) is justified.

Design: fixed baseline gains + the proven swing regime (supow 16000,
catch 90); blocks of 6 trials at olpf 0.75 (baseline) / 0.6 / 0.5 /
0.35. Everything logged; per-block table at the end; abort_spin counts
reported (a noisier omega should show up there first).

Run (HUMAN WATCHING THE RIG):  python filter_probe.py
"""

import json
import os
import statistics
import sys
import time

from tuner.config import CONFIG
from tuner import transport
from tuner.rig import Rig, RigError
from tuner.safety import Heartbeat
from tuner.trial import TrialRunner, CampaignStop

BLOCKS = [
    {"olpf": 0.75, "label": "baseline (lag ~15 ms)"},
    {"olpf": 0.60, "label": "lag ~7.5 ms"},
    {"olpf": 0.50, "label": "lag ~5 ms"},
    {"olpf": 0.35, "label": "lag ~2.7 ms"},
]
TRIALS_PER_BLOCK = 6


def main():
    CONFIG["controller"] = "lqr"
    CONFIG["gains"]["common"]["supow"] = 16000
    CONFIG["gains"]["common"]["catch"] = 90

    log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           CONFIG["log_dir"])
    os.makedirs(log_dir, exist_ok=True)
    path = os.path.join(log_dir,
                        time.strftime("filter_probe_%Y%m%d_%H%M%S.jsonl"))
    log_file = open(path, "a", buffering=1, encoding="utf-8")

    def log(obj):
        log_file.write(json.dumps(obj) + "\n")

    print(f"Filter-lag probe — {len(BLOCKS)} blocks x {TRIALS_PER_BLOCK} "
          f"trials. Logging to {path}")
    print("A human must be watching the rig.\n")

    port = transport.find_port(CONFIG["port"])
    tp = transport.SerialTransport(port, CONFIG, read_only=False)
    tp.start()
    rig = Rig(tp, on_record=lambda rec: log({"stream": rec}))
    hb = Heartbeat(tp)
    hb.start()
    runner = TrialRunner(rig, CONFIG)

    results = []
    try:
        rig.pump(1.5)
        rig.send("c enable")
        rig.wait_frame(lambda fr: fr.get("enabled") is True, 5,
                       "driver enabled")
        runner.session_start()

        n = 0
        for block in BLOCKS:
            rig.set_verified("olpf", block["olpf"])
            print(f"\n===== block olpf={block['olpf']} ({block['label']}) "
                  f"=====")
            recs = []
            for i in range(TRIALS_PER_BLOCK):
                n += 1
                rec = runner.run_trial(n)
                rec["olpf"] = block["olpf"]
                log({"probe_trial": {k: rec[k] for k in
                                     ("trial", "olpf", "outcome", "caught",
                                      "score", "balance_episode")}})
                up = (rec["balance_episode"] or {}).get("upright_ms")
                print(f"  trial {i + 1}/{TRIALS_PER_BLOCK}: {rec['outcome']}"
                      + (f" upright={up}ms" if up is not None else ""))
                recs.append(rec)
            results.append((block, recs))

        # restore the firmware default before summarizing
        rig.set_verified("olpf", 0.75)

        print("\n================ SUMMARY ================")
        print("olpf  | catches | med upright | max | spin aborts | med score")
        summary = []
        for block, recs in results:
            caught = [r for r in recs if r["caught"]]
            ups = sorted((r["balance_episode"] or {}).get("upright_ms", 0)
                         for r in caught)
            spins = sum(1 for r in recs if r["outcome"] == "abort_spin")
            med_up = statistics.median(ups) if ups else None
            med_sc = statistics.median(r["score"] for r in recs)
            row = {"olpf": block["olpf"], "catches": len(caught),
                   "n": len(recs), "median_upright_ms": med_up,
                   "max_upright_ms": max(ups) if ups else None,
                   "spin_aborts": spins,
                   "median_score": round(med_sc, 1)}
            summary.append(row)
            print(f"{block['olpf']:.2f}  |  {len(caught)}/{len(recs)}  |  "
                  f"{med_up if med_up is not None else 'n/a'} ms  |  "
                  f"{max(ups) if ups else 'n/a'}  |  {spins}  |  {med_sc:.1f}")
        log({"summary": summary})
    except CampaignStop as e:
        print(f"\nSTOPPED: {e}")
        log({"stopped": str(e)})
    except RigError as e:
        print(f"\nRIG ERROR: {e}")
        log({"rig_error": str(e)})
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        for cmd in ("c idle", "c disarm"):
            try:
                tp.send_line(cmd)
                time.sleep(0.3)
            except Exception:
                pass
        hb.stop()
        tp.stop()
        log_file.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
