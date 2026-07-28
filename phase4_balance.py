# phase4_balance.py — Phase 4, Campaign B: tune the LQR balance gains.
#
# 2-D search over lqth (angle gain) and lqom (omega gain), holding the
# swing/catch baseline fixed (Campaign A proved it optimal). Each point =
# 3 full swing->catch->balance trials (missed catches re-swung, not
# scored), median trial score. Optuna TPE, resumable sqlite study.
#
# Run:    python phase4_balance.py 10     (10 points ~= 30 trials ~= 40 min)
# Stop:   Ctrl+C — cleanly idles/disarms; rerun resumes the study.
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
from tuner.campaign import BalanceCampaign


def main():
    n_points = int(sys.argv[1]) if len(sys.argv) > 1 else 10
    CONFIG["controller"] = "lqr"      # this campaign tunes LQR

    log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           CONFIG["log_dir"])
    os.makedirs(log_dir, exist_ok=True)
    path = os.path.join(log_dir,
                        time.strftime("campaign_balance_%Y%m%d_%H%M%S.jsonl"))
    log_file = open(path, "a", buffering=1, encoding="utf-8")

    def log(obj):
        log_file.write(json.dumps(obj) + "\n")
        log_file.flush()

    print(f"Phase 4 Campaign B — LQR balance gains, {n_points} points")
    print(f"Logging to: {path}")
    print("A human must be watching the rig.\n")

    port = transport.find_port(CONFIG["port"])
    tp = transport.SerialTransport(port, CONFIG, read_only=False)
    tp.start()
    rig = Rig(tp, on_record=lambda rec: log({"stream": rec}))
    hb = Heartbeat(tp)
    hb.start()
    runner = TrialRunner(rig, CONFIG)
    camp = BalanceCampaign(runner, CONFIG, log)

    try:
        runner.session_start()
        best = camp.run(n_points)
        print("\nTo adopt the winner, update 'gains'->'lqr' lqth/lqom in "
              "tuner/config.py with:")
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
