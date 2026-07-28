# phase4_swing.py — Phase 4, Campaign A: tune swing-up reliability.
#
# Searches supow (swing power) and catch (handoff gate) to maximize catch
# rate, using Optuna TPE. ~6 swing probes per point, ~2 min/point.
#
# Run:    python phase4_swing.py 12      (12 points ~ 25 min)
# Stop:   Ctrl+C — cleanly idles/disarms; the study RESUMES next run
#         (already-scored points are remembered in logs/optuna_swing.db).
#
# A HUMAN MUST BE WATCHING THE RIG.

import json
import os
import sys
import time

from tuner.config import CONFIG
from tuner import transport
from tuner.rig import Rig, RigError
from tuner.safety import Heartbeat
from tuner.trial import TrialRunner, CampaignStop
from tuner.campaign import SwingCampaign


def main():
    n_points = int(sys.argv[1]) if len(sys.argv) > 1 else 12

    log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           CONFIG["log_dir"])
    os.makedirs(log_dir, exist_ok=True)
    path = os.path.join(log_dir,
                        time.strftime("campaign_swing_%Y%m%d_%H%M%S.jsonl"))
    log_file = open(path, "a", buffering=1, encoding="utf-8")

    def log(obj):
        log_file.write(json.dumps(obj) + "\n")
        log_file.flush()

    print(f"Phase 4 Campaign A — swing reliability, {n_points} points")
    print(f"Logging to: {path}")
    print("A human must be watching the rig.\n")

    port = transport.find_port(CONFIG["port"])
    tp = transport.SerialTransport(port, CONFIG, read_only=False)
    tp.start()
    rig = Rig(tp, on_record=lambda rec: log({"stream": rec}))
    hb = Heartbeat(tp)
    hb.start()
    runner = TrialRunner(rig, CONFIG)
    camp = SwingCampaign(runner, CONFIG, log)

    try:
        runner.session_start()
        best = camp.run(n_points)
        print("\nTo adopt the winner as the new baseline, update "
              "'gains'->'common' in tuner/config.py with:")
        print(f"    {best.params}")
    except CampaignStop as e:
        print(f"\nCAMPAIGN STOPPED: {e}")
        log({"campaign_stop": str(e)})
    except RigError as e:
        print(f"\nRIG ERROR: {e}")
        log({"rig_error": str(e)})
    except KeyboardInterrupt:
        print("\ninterrupted — study is saved, rerun to resume")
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
    return 0


if __name__ == "__main__":
    sys.exit(main())
