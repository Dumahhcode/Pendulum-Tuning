# phase2.py — Phase 2: supervised trial runner, fixed gains.
#
# Runs complete swing->catch->balance trials with the KNOWN-GOOD baseline
# gains and classifies each outcome from the firmware's episode summaries.
# No optimizer yet — the point of Phase 2 is to prove the trial machinery
# classifies outcomes correctly, 10 trials in a row, with a human watching.
#
# Run:   python phase2.py            (10 trials, per config)
#        python phase2.py 3          (just 3 trials)
# Stop:  Ctrl+C — cleanly idles and disarms the rig.
#
# A HUMAN MUST BE WATCHING THE RIG. The firmware watchdog (armed here)
# stops the rig if this program dies, but Phase 2 is explicitly the
# supervised phase — that's its gate in the spec.

import json
import os
import sys
import time

from tuner.config import CONFIG
from tuner import transport
from tuner.rig import Rig, RigError
from tuner.safety import Heartbeat
from tuner.trial import TrialRunner, CampaignStop


def open_log():
    log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           CONFIG["log_dir"])
    os.makedirs(log_dir, exist_ok=True)
    path = os.path.join(log_dir, time.strftime("trials_%Y%m%d_%H%M%S.jsonl"))
    return open(path, "a", buffering=1, encoding="utf-8"), path


def main():
    n_trials = int(sys.argv[1]) if len(sys.argv) > 1 else 10
    if len(sys.argv) > 2:
        if sys.argv[2] not in ("pid", "lqr"):
            print("controller must be 'pid' or 'lqr'")
            return 1
        CONFIG["controller"] = sys.argv[2]

    log_file, log_path = open_log()
    print(f"Phase 2 trial runner — {n_trials} trials, "
          f"controller={CONFIG['controller']}")
    print(f"Logging to: {log_path}")
    print("A human must be watching the rig.\n")

    def log(obj):
        log_file.write(json.dumps(obj) + "\n")
        log_file.flush()

    def log_stream(rec):
        log({"stream": rec})
        # Narrate firmware events live so the human watching the rig can
        # follow along; telemetry stays silent (10 Hz would be spam).
        if rec.get("kind") == "event":
            print(f"    [rig] {rec['data']}")
        elif rec.get("kind") == "transport":
            print(f"    [serial] {rec['status']} {rec['detail']}")

    port = transport.find_port(CONFIG["port"])
    tp = transport.SerialTransport(port, CONFIG, read_only=False)
    tp.start()
    rig = Rig(tp, on_record=log_stream)
    hb = Heartbeat(tp)
    hb.start()
    runner = TrialRunner(rig, CONFIG)

    results = []
    try:
        runner.session_start()
        log({"session": {"t": time.time(), "controller": CONFIG["controller"],
                         "gains": CONFIG["gains"], "trials_planned": n_trials}})
        for i in range(1, n_trials + 1):
            print(f"\n--- trial {i}/{n_trials} ---")
            rec = runner.run_trial(i)
            log({"trial": rec})
            results.append(rec)
            print(f"  outcome={rec['outcome']} caught={rec['caught']} "
                  f"score={rec['score']}"
                  + (f" upright={rec['balance_episode']['upright_ms']}ms"
                     if rec["balance_episode"] else
                     f" closest={rec['min_abs_theta']} deg"))
    except CampaignStop as e:
        print(f"\nCAMPAIGN STOPPED: {e}")
        log({"campaign_stop": str(e)})
    except RigError as e:
        print(f"\nRIG ERROR: {e}")
        log({"rig_error": str(e)})
    except KeyboardInterrupt:
        print("\ninterrupted — stopping cleanly")
    finally:
        try:
            tp.send_line("c idle")
            time.sleep(0.3)
            tp.send_line("c disarm")
            time.sleep(0.3)
        except Exception:
            pass
        hb.stop()
        tp.stop()
        log_file.close()

    if results:
        print("\n" + "=" * 62)
        print(f"{'#':>3} {'outcome':<18} {'caught':<7} {'score':>8} "
              f"{'dur s':>6}")
        print("-" * 62)
        for r in results:
            print(f"{r['trial']:>3} {r['outcome']:<18} "
                  f"{str(r['caught']):<7} {r['score']:>8.1f} "
                  f"{r['duration_s']:>6.1f}")
        caught_n = sum(1 for r in results if r["caught"])
        print("-" * 62)
        print(f"    catch rate {caught_n}/{len(results)}   "
              f"log: {log_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
