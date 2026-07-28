# campaign.py — the optimizer layer (Phase 4).
#
# Campaign B (BalanceCampaign): 2-D search over LQR balance gains
# (lqth, lqom), swing/catch held at Campaign A's winner. Each point runs
# full trials with RETRY-UNTIL-CAUGHT (a missed swing is re-swung, up to
# 3 attempts) and takes the MEDIAN score of 3 caught trials — so the
# balance objective measures balance, not catch luck (Phase 3 design).
#
# Campaign A: swing reliability. Searches swing-up power (`supow`) and the
# catch gate (`catch`) to maximize catch rate — per the spec's ordering
# (and Phase 3's finding): with hot 170+ deg/s catches, balance gains
# barely matter, so swing/catch tunes FIRST.
#
# Optimizer: Optuna TPE (scikit-optimize is blocked by Windows Application
# Control on this machine — see the return handoff). The study persists to
# a sqlite file in logs/, so an interrupted campaign RESUMES: re-running
# with the same study name continues from every point already scored.
#
# Objective per point: K swing probes (swing -> catch or timeout -> stop,
# no balance phase), scored as
#     catch_rate  -  0.03 * fence_hits/K  -  small time bonus shaping
# Fence hits are penalized because a swing that catches by ricocheting off
# the fence is not a swing we want the optimizer to love.

import json
import statistics
import time

import optuna

from .trial import CampaignStop
from .rig import RigError


class SwingCampaign:
    def __init__(self, runner, config, log):
        self.runner = runner          # a TrialRunner (session already started)
        self.rig = runner.rig
        self.cfg = config
        self.ccfg = config["campaign_swing"]
        self.log = log

    def probe(self):
        """One swing attempt with the currently-set gains. Returns a dict."""
        runner, rig = self.runner, self.rig
        runner.damp()
        runner.recenter()
        runner.settle()
        f = rig.fresh(0.4)
        if not f["homed"]:
            runner.home()
            f = rig.fresh(0.4)
        ev_start = len(rig.events)
        pre_ep = f.get("ep", -1)
        rig.send("c swing")
        frame = rig.wait_new_mode("Swing-up", pre_ep, 4, "swing to start")
        swing_ep = frame["ep"]
        t0 = time.monotonic()
        caught = False
        fence = False
        while True:
            rig.pump(0.25)
            for e in rig.events[ev_start:]:
                if e.get("ev") == "watchdog":
                    raise CampaignStop("watchdog fired")
                if e.get("ev") == "catch" and e.get("id") == swing_ep:
                    caught = True
                if (e.get("ev") == "abort" and e.get("reason") == "limit"):
                    fence = True
            if caught or fence:
                break
            summary = next((e for e in rig.events[ev_start:]
                            if e.get("ev") == "episode"
                            and e.get("id") == swing_ep), None)
            if summary is not None:
                break
            if time.monotonic() - t0 > self.ccfg["swing_timeout_s"]:
                break
        rig.send("c idle")
        time.sleep(0.3)
        if fence:
            self.runner.home()
        return {"caught": caught, "fence": fence,
                "t_catch_s": round(time.monotonic() - t0, 1) if caught else None}

    def evaluate_point(self, supow, catch_v):
        rig = self.rig
        rig.set_verified("supow", supow)
        rig.set_verified("catch", catch_v)
        k = self.ccfg["repeats_per_point"]
        catches, fences, t_sum = 0, 0, 0.0
        for i in range(k):
            p = self.probe()
            catches += p["caught"]
            fences += p["fence"]
            if p["caught"]:
                t_sum += p["t_catch_s"]
            print(f"    probe {i + 1}/{k}: "
                  f"{'CATCH %.0fs' % p['t_catch_s'] if p['caught'] else 'miss'}"
                  f"{' +fence' if p['fence'] else ''}")
        rate = catches / k
        mean_t = (t_sum / catches) if catches else self.ccfg["swing_timeout_s"]
        # Small time-shaping term: between equal catch rates, prefer faster
        # catches (more trials/hour). Never worth more than one catch.
        score = (rate - 0.03 * (fences / k)
                 - 0.005 * mean_t)
        return score, {"catch_rate": rate, "fences": fences,
                       "mean_t_catch_s": round(mean_t, 1)}

    def run(self, n_points):
        space = self.ccfg["space"]
        optuna.logging.set_verbosity(optuna.logging.WARNING)
        study = optuna.create_study(
            direction="maximize",
            study_name=self.ccfg["study_name"],
            storage=self.ccfg["storage"],
            load_if_exists=True,
            sampler=optuna.samplers.TPESampler(seed=7),
        )
        done_before = len(study.trials)
        if done_before:
            print(f"resuming study: {done_before} points already scored")
        # Seed the known-good baseline first so the search starts anchored.
        if not done_before:
            study.enqueue_trial({"supow": 16000, "catch": 200})
        for i in range(n_points):
            t = study.ask()
            supow = t.suggest_int("supow", *space["supow"], step=500)
            catch_v = t.suggest_int("catch", *space["catch"], step=5)
            print(f"\n== point {i + 1}/{n_points}: supow={supow} "
                  f"catch={catch_v} ==")
            score, detail = self.evaluate_point(supow, catch_v)
            study.tell(t, score)
            rec = {"point": i + 1, "supow": supow, "catch": catch_v,
                   "score": round(score, 3), **detail, "t": time.time()}
            self.log({"campaign_point": rec})
            print(f"  -> score {score:.3f}  {detail}")
        best = study.best_trial
        print(f"\nBEST so far: {best.params}  score {best.value:.3f}")
        return best


class BalanceCampaign:
    def __init__(self, runner, config, log):
        self.runner = runner
        self.rig = runner.rig
        self.cfg = config
        self.ccfg = config["campaign_balance"]
        self.log = log
        self._trial_no = 0

    def one_caught_trial(self):
        """A full trial, re-swinging until it catches (bounded). Returns
        the trial record — the last attempt's record if nothing caught."""
        rec = None
        for attempt in range(self.ccfg["swing_retries"]):
            self._trial_no += 1
            rec = self.runner.run_trial(self._trial_no)
            if rec["caught"]:
                return rec
            print(f"    (no catch, swing retry "
                  f"{attempt + 1}/{self.ccfg['swing_retries']})")
        return rec

    def evaluate_point(self, lqth, lqom, point_i=1, n_points=1):
        rig = self.rig
        rig.set_verified("lqth", lqth)
        rig.set_verified("lqom", lqom)
        k = self.ccfg["repeats_per_point"]
        scores, uprights, outcomes = [], [], []
        for i in range(k):
            rec = self.one_caught_trial()
            scores.append(rec["score"])
            outcomes.append(rec["outcome"])
            if rec["balance_episode"]:
                uprights.append(rec["balance_episode"].get("upright_ms", 0))
            print(f"    trial {i + 1}: {rec['outcome']} "
                  f"score {rec['score']:.1f}"
                  + (f" upright {rec['balance_episode']['upright_ms']}ms"
                     if rec["balance_episode"] else ""))
            pct = 100.0 * (point_i - 1 + (i + 1) / k) / n_points
            print(f"PROGRESS: point {point_i}/{n_points}, "
                  f"trial {i + 1}/{k} — {pct:.0f}% of campaign")
        score = statistics.median(scores)
        return score, {"scores": scores, "outcomes": outcomes,
                       "upright_ms": uprights}

    def run(self, n_points):
        space = self.ccfg["space"]
        optuna.logging.set_verbosity(optuna.logging.WARNING)
        study = optuna.create_study(
            direction="maximize",
            study_name=self.ccfg["study_name"],
            storage=self.ccfg["storage"],
            load_if_exists=True,
            # seed=None (2026-07-27): overnight.py calls run(1) in a loop
            # for cooldown/budget control, and a FIXED seed re-created per
            # call made the startup sampler draw the IDENTICAL "random"
            # point every call — 9 consecutive repeats of lqth=2131/266
            # observed. Reproducibility of a noisy hardware objective was
            # illusory anyway.
            sampler=optuna.samplers.TPESampler(seed=None),
        )
        if not len(study.trials):
            # Anchor on the current config baseline (2026-07-26: the
            # measured-plant gains 2862/527; was hardcoded 3269/601).
            g = self.cfg["gains"]["lqr"]
            study.enqueue_trial({"lqth": int(round(g["lqth"])),
                                 "lqom": int(round(g["lqom"]))})
        else:
            print(f"resuming study: {len(study.trials)} points already")
        for i in range(n_points):
            t = study.ask()
            lqth = t.suggest_int("lqth", *space["lqth"], step=1)
            lqom = t.suggest_int("lqom", *space["lqom"], step=1)
            print(f"\n== point {i + 1}/{n_points}: lqth={lqth} "
                  f"lqom={lqom} ==")
            score, detail = self.evaluate_point(lqth, lqom, i + 1, n_points)
            study.tell(t, score)
            rec = {"point": i + 1, "lqth": lqth, "lqom": lqom,
                   "score": round(score, 2), **detail, "t": time.time()}
            self.log({"campaign_point": rec})
            print(f"  -> median score {score:.1f}  outcomes={detail['outcomes']}")
        best = study.best_trial
        print(f"\nBEST so far: {best.params}  score {best.value:.2f}")
        return best
