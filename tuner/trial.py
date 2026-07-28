# trial.py — runs one complete trial, start to finish, and classifies it.
#
# One trial: recenter -> settle -> (periodic re-zero) -> swing-up -> catch
# -> balance (capped) -> outcome -> recenter. The firmware's episode
# summaries (Phase 1a) are the source of truth for what happened; this
# module's job is orchestration and correlation by episode id, not
# reconstruction from 10 Hz telemetry.
#
# Failure-mode responses follow spec section 9:
#   limit hit / large slip  -> score, then RE-HOME (position count suspect)
#   home fault              -> stop the campaign (wiring/direction problem)
#   watchdog fired          -> stop (heartbeats failed = systemic problem)
#   board rebooted          -> stop (Phase 2; auto-recovery is later work)
#   homing track length drifts too far between homings -> warn, then stop

import time

from .rig import RigError
from . import scorer


class CampaignStop(Exception):
    """Something happened that a program must not push through."""


class TrialRunner:
    def __init__(self, rig, config):
        self.rig = rig
        self.cfg = config
        self.tcfg = config["trial"]
        self.trials_since_home = 0
        self.trials_since_zero = 0
        self.last_track_len = None
        self.usable_half = 1        # updated after each homing

    # ---------------- session setup ----------------

    def session_start(self):
        rig = self.rig
        f = rig.fresh(1.2)
        boots_at_start = rig.boots_seen
        print(f"connected: mode={f['mode']} homed={f['homed']} "
              f"armed={f.get('armed')}")
        rig.send("c arm")
        rig.wait_frame(lambda fr: fr.get("armed") is True, 3,
                       "watchdog armed")
        self.home()
        # The encoder zero is RAM-only and lost on every reboot/reflash —
        # always establish it fresh at session start (pendulum must hang).
        self.zero_now()
        self.apply_gains()
        self._boots_baseline = rig.boots_seen
        if rig.boots_seen != boots_at_start:
            raise CampaignStop("board rebooted during session setup")

    def apply_gains(self):
        """Write and round-trip-verify every gain for the chosen controller.
        Never run a trial on unverified gains (non-negotiable #3)."""
        rig = self.rig
        controller = self.cfg["controller"]
        rig.ensure_uselqr(controller == "lqr")
        for key, val in self.cfg["gains"][controller].items():
            rig.set_verified(key, val)
        for key, val in self.cfg["gains"]["common"].items():
            rig.set_verified(key, val)
        print(f"gains verified ({controller}): "
              f"{self.cfg['gains'][controller]} + {self.cfg['gains']['common']}")

    # ---------------- building blocks ----------------

    def home(self):
        rig = self.rig
        ep = rig.fresh(0.4).get("ep", -1)
        rig.send("c home")
        rig.wait_new_mode("Homing", ep, 5, "homing to start")
        home_ev = rig.wait_event(
            lambda e: e.get("ev") == "home",
            self.tcfg["home_timeout_s"], "homing result")
        if home_ev.get("result") != "ok":
            raise CampaignStop(f"HOMING FAULT: {home_ev}. A program cannot "
                               "fix wiring/direction problems — stopping.")
        rig.wait_frame(lambda f: f.get("homed") and f.get("mode") == "Idle",
                       20, "homing to finish centering")
        track = home_ev["cmax"] - home_ev["cmin"]
        self.usable_half = max(1, (home_ev["smax"] - home_ev["smin"]) // 2)
        if self.last_track_len is not None:
            drift = abs(track - self.last_track_len)
            if drift > self.tcfg["track_drift_stop_steps"]:
                raise CampaignStop(
                    f"track length changed {drift} steps between homings "
                    f"({self.last_track_len} -> {track}) — mechanical "
                    "problem, stopping.")
            if drift > self.tcfg["track_drift_warn_steps"]:
                print(f"  WARNING: track length drifted {drift} steps "
                      f"between homings")
        self.last_track_len = track
        self.trials_since_home = 0

    def recenter(self):
        rig = self.rig
        f = rig.fresh(0.4)
        if abs(f["cart"] - f["cctr"]) <= self.tcfg["recenter_deadband_steps"]:
            return
        ep = f.get("ep", -1)
        rig.send("c center")
        # Judge by the EPISODE EVENT, not sampled frames: at the corrected
        # (fast) speed a short recenter starts AND finishes between two
        # 10 Hz frames, so a mode-frame wait can miss it entirely.
        rig.wait_event(
            lambda e: e.get("ev") == "episode" and e.get("mode") == "Move"
            and e.get("id", -1) > ep, 20, "recenter episode")

    def damp(self, deep=False):
        """Actively brake the pendulum (Phase 1e firmware) instead of
        waiting for natural decay. deep=True runs until the firmware's
        near-stillness exit (needed before encoder zeroing); deep=False
        cuts damping off once the sway is modest (enough for swing-up).

        Runs up to 3 attempts and only returns satisfied when the pendulum
        is ACTUALLY calm — a damp episode can end early (e.g. an abort),
        and proceeding into swing-up with the pendulum still rotating
        pumps it to extreme speeds (bench: 1692 deg/s, fence hit)."""
        rig = self.rig
        target = 20 if deep else 60
        f = None
        for attempt in range(3):
            try:
                f = rig.fresh(0.4)
                if not f["homed"]:
                    return
                # Calm judgment over a ~1 s WINDOW: a single frame lies at
                # swing turning points (omega dips near zero twice a cycle
                # regardless of amplitude — this bit three separate times).
                if self._is_calm(target):
                    print(f"  damped{' deep' if deep else ''} "
                          f"(omega={f.get('omega', 0):.0f}"
                          + (f", attempt {attempt + 1}" if attempt else "")
                          + ")")
                    return
                ep = f.get("ep", -1)
                rig.send("c damp")
                rig.wait_new_mode("Damp", ep, 3, "damping to start")
                if deep:
                    rig.wait_frame(
                        lambda fr: fr.get("mode") == "Idle"
                        and fr.get("ep", -1) > ep,
                        self.tcfg["damp_timeout_s"], "deep damp")
                else:
                    # Persistence matters: instantaneous |omega| dips below
                    # 60 at every swing turning point (same trap the
                    # firmware's 40-tick rule solves) — require it to hold
                    # across several consecutive frames.
                    calm_run = 0

                    def calm_enough(fr):
                        nonlocal calm_run
                        if fr.get("mode") == "Idle" and fr.get("ep", -1) > ep:
                            return True    # firmware finished on its own
                        if (abs(fr.get("omega", 999)) < 60
                                and abs(fr.get("theta", 0)) > 120):
                            calm_run += 1
                        else:
                            calm_run = 0
                        return calm_run >= 4
                    rig.wait_frame(calm_enough,
                                   self.tcfg["damp_timeout_s"],
                                   "shallow damp")
                    rig.send("c idle")
            except RigError as e:
                print(f"  damp attempt {attempt + 1} trouble ({e})")
                rig.send("c idle")
        print(f"  damp gave up after 3 attempts "
              f"(omega={f.get('omega', 0) if f else '?'}) — "
              "settle gate will handle it")

    def _is_calm(self, omega_max, window_s=1.0):
        """True only if EVERY frame across ~one swing period is below
        omega_max while hanging — immune to the turning-point dip."""
        rig = self.rig
        deadline = time.monotonic() + window_s
        seen, ok = 0, True
        while time.monotonic() < deadline:
            for rec in rig.pump(0.2):
                if rec["kind"] == "telemetry":
                    seen += 1
                    f = rec["data"]
                    if not (abs(f.get("omega", 999)) < omega_max
                            and abs(f.get("theta", 0)) > 120):
                        ok = False
        return ok and seen >= 6

    def settle(self):
        """Wait until the pendulum sway is modest. Swing-up starts fine from
        residual sway (bench-verified), so this doesn't demand stillness."""
        thr = self.tcfg["settle_omega"]
        hold_frames = self.tcfg["settle_hold_frames"]
        ok = 0

        def calm(f):
            nonlocal ok
            ok = ok + 1 if abs(f.get("omega", 999)) < thr else 0
            return ok >= hold_frames
        try:
            self.rig.wait_frame(calm, self.tcfg["settle_timeout_s"],
                                f"pendulum sway < {thr} deg/s")
        except RigError:
            # Swing-up handles any starting state; a long-lived swing just
            # means slightly less consistent initial conditions this trial.
            print("  WARNING: settle timed out — proceeding anyway")

    def maybe_rezero(self):
        """Every N trials: re-zero the encoder so slow drift can't
        accumulate over a campaign."""
        if self.trials_since_zero < self.tcfg["rezero_every_trials"]:
            return
        self.zero_now()

    def zero_now(self):
        """Actively damp, wait for true stillness, zero-from-hanging,
        verify ±180."""
        rig = self.rig
        # Damping steers by theta, so it only works once a plausible zero
        # exists. After a reboot theta is RAW (hanging reads ~-45 here) and
        # damping deadlocks believing the rod is inverted (bench: 3x30 s
        # of nothing). Only damp when hanging reads roughly like hanging.
        f = rig.fresh(0.4)
        if abs(abs(f.get("theta", 0)) - 180.0) < 40:
            self.damp(deep=True)   # zeroing needs true stillness
        # 10 deg/s for 1 s: the zero averages 30 samples over 240 ms, so
        # this bounds the bias to ~1 degree. (6 deg/s for 1.5 s proved to
        # sit at the sensor noise floor — rest-state omega spikes to ~10 —
        # and stalled two sessions.)
        thr, ok = 10.0, 0
        print("  waiting for pendulum to hang still (zeroing)...")

        def still(f):
            nonlocal ok
            ok = ok + 1 if abs(f.get("omega", 999)) < thr else 0
            return ok >= 10
        try:
            rig.wait_frame(still, self.tcfg["rezero_still_timeout_s"],
                           "stillness for re-zero")
        except RigError:
            # Last resort: accept a slightly imperfect zero over a dead
            # campaign — but only if the pendulum is at least nearly calm.
            if not self._is_calm(20):
                raise
            print("  WARNING: zeroing with residual sway (~<=2 deg bias)")
        rig.send("c zerohanging")
        time.sleep(1.0)
        f = rig.fresh()
        if abs(abs(f["theta"]) - 180.0) > 10:
            raise CampaignStop(f"re-zero produced theta={f['theta']:.1f} "
                               "(expected ~±180) — encoder problem?")
        self.trials_since_zero = 0
        print("  re-zeroed encoder")

    # ---------------- the trial itself ----------------

    def run_trial(self, idx):
        rig = self.rig
        t_start = time.time()
        if rig.boots_seen != self._boots_baseline:
            raise CampaignStop("board rebooted mid-campaign — gains and "
                               "homing are gone. (Auto-recovery is a later "
                               "phase.)")
        if self.trials_since_home >= self.tcfg["rehome_every_trials"]:
            print("  periodic re-home")
            self.home()

        self.damp()      # pre-trial too: cheap if already calm
        self.recenter()
        self.settle()
        self.maybe_rezero()

        f = rig.fresh(0.4)
        if not f["homed"]:
            self.home()
            f = rig.fresh(0.4)
        ev_start = len(rig.events)
        pre_ep = f.get("ep", -1)

        # ---- swing-up ----
        rig.send("c swing")
        swing_frame = rig.wait_new_mode("Swing-up", pre_ep, 4,
                                        "swing-up to start")
        swing_ep = swing_frame["ep"]
        swing_t0 = time.monotonic()
        min_abs_theta = 999.0
        caught = False
        outcome = None
        swing_summary = None
        balance_summary = None

        while True:
            for rec in rig.pump(0.25):
                if rec["kind"] == "telemetry":
                    fr = rec["data"]
                    if fr.get("ep") == swing_ep:
                        min_abs_theta = min(min_abs_theta,
                                            abs(fr.get("theta", 999)))
            done, caught, outcome, swing_summary = self._check_swing_events(
                ev_start, swing_ep)
            if done:
                break
            if time.monotonic() - swing_t0 > self.tcfg["swing_timeout_s"]:
                rig.send("c idle")
                swing_summary = rig.wait_event(
                    lambda e: e.get("ev") == "episode"
                    and e.get("id") == swing_ep, 5, "swing episode summary")
                outcome = "no_catch_timeout"
                break

        # ---- balance (only if caught) ----
        if caught:
            balance_ep_id = swing_ep + 1
            bal_t0 = time.monotonic()
            while True:
                self._scan_fatal(ev_start)
                summary = self._find_episode(ev_start, balance_ep_id)
                if summary is not None:
                    balance_summary = summary
                    outcome = summary["outcome"]
                    break
                if (time.monotonic() - bal_t0
                        > self.tcfg["balance_cap_s"]):
                    rig.send("c idle")
                    balance_summary = rig.wait_event(
                        lambda e: e.get("ev") == "episode"
                        and e.get("id") == balance_ep_id, 5,
                        "balance episode summary")
                    outcome = "success_timecap"
                    break
                rig.pump(0.25)

        self._scan_fatal(ev_start)

        # ---- failure-table responses ----
        limit_hit = any(e.get("ev") == "abort" and e.get("reason") == "limit"
                        for e in rig.events[ev_start:])
        big_slip = any(e.get("ev") == "abort"
                       and abs(e.get("slip", 0)) > self.tcfg["slip_warn_steps"]
                       for e in rig.events[ev_start:])
        if limit_hit or big_slip:
            print(f"  limit/slip event -> re-homing "
                  f"(slip flag: {big_slip})")
            self.home()

        self.damp()
        self.recenter()
        self.trials_since_home += 1
        self.trials_since_zero += 1

        score, breakdown = scorer.score_trial(
            outcome, caught, balance_summary, min_abs_theta,
            self.usable_half, self.cfg)

        return {
            "trial": idx,
            "t": t_start,
            "controller": self.cfg["controller"],
            "gains": {**self.cfg["gains"][self.cfg["controller"]],
                      **self.cfg["gains"]["common"]},
            "outcome": outcome,
            "caught": caught,
            "score": round(score, 2),
            "score_breakdown": breakdown,
            "min_abs_theta": round(min_abs_theta, 1),
            "swing_episode": swing_summary,
            "balance_episode": balance_summary,
            "events": rig.events[ev_start:],
            "duration_s": round(time.time() - t_start, 1),
        }

    # ---------------- event scanning helpers ----------------

    def _find_episode(self, ev_start, ep_id):
        for e in self.rig.events[ev_start:]:
            if e.get("ev") == "episode" and e.get("id") == ep_id:
                return e
        return None

    def _check_swing_events(self, ev_start, swing_ep):
        """Returns (done, caught, outcome, swing_summary)."""
        self._scan_fatal(ev_start)
        caught = any(e.get("ev") == "catch" and e.get("id") == swing_ep
                     for e in self.rig.events[ev_start:])
        summary = self._find_episode(ev_start, swing_ep)
        if summary is None:
            return False, caught, None, None
        if summary["outcome"] == "catch":
            return True, True, None, summary
        # Swing ended without a catch — classify from the summary.
        outcome = {"abort_limit": "swing_limit",
                   "cmd_idle": "no_catch_timeout"}.get(
                       summary["outcome"], f"swing_{summary['outcome']}")
        return True, False, outcome, summary

    def _scan_fatal(self, ev_start):
        for e in self.rig.events[ev_start:]:
            if e.get("ev") == "watchdog":
                raise CampaignStop("firmware watchdog fired mid-trial — "
                                   "heartbeats failed; systemic problem.")
            if e.get("ev") == "home" and e.get("result") == "fault":
                raise CampaignStop(f"homing fault mid-trial: {e}")
