# Configuration for the pendulum autotuner laptop software.
#
# EVERYTHING you might want to change lives in this file. You should never
# need to edit the other .py files to adjust behavior.
#
# This is a plain Python dictionary: lines starting with # are comments,
# and each "key": value pair is one setting. Keep the commas.

CONFIG = {

    # ---------------- Serial port ----------------

    # Which COM port the ESP32 is on. None = auto-detect.
    # Auto-detect looks for an Espressif USB device (VID 0x303A) and only
    # succeeds if exactly one is found. If auto-detect fails, the program
    # prints every port it can see so you can set this explicitly,
    # e.g. "port": "COM3",
    "port": "COM3",

    "baud": 115200,

    # Whether to assert the DTR/RTS control lines when opening the port.
    # On this board those lines drive the ESP32's reset circuit through the
    # CH343 USB bridge, and TRANSITIONS on them can reboot the chip — in the
    # worst case into silent bootloader mode (diagnosed on the bench
    # 2026-07-26: this was why the logger connected but saw zero frames).
    # False = leave both lines deasserted, which is the no-transition,
    # no-reset state. Telemetry flows fine either way (bench-verified).
    "assert_dtr_rts": False,

    # If the port is open but no telemetry arrives for this many seconds,
    # pulse the reset line once (electrically identical to pressing the
    # board's RST button) to recover a board stuck silent in bootloader
    # mode. This writes no serial data.
    "silent_reset_s": 3.0,

    # Seconds to wait between reconnect attempts after a USB dropout.
    # Doubles on each failure up to the max.
    "reconnect_initial_s": 1.0,
    "reconnect_max_s": 10.0,

    # ---------------- Telemetry health ----------------

    # If no telemetry frame arrives for this many seconds while connected,
    # warn (spec section 9 treats >2 s of silence as a disconnect).
    "telemetry_gap_warn_s": 2.0,

    # ---------------- Logging ----------------

    # Folder for JSONL logs, relative to the project folder.
    "log_dir": "logs",

    # How often the live console summary line updates, seconds.
    "status_period_s": 1.0,

    # ---------------- Trials (Phase 2+) ----------------

    # Which balance controller trials use: "pid" or "lqr".
    "controller": "pid",

    # The gains a trial runs with. These are the KNOWN-GOOD BASELINE from
    # the original handoff — the fallback the optimizer must always be able
    # to return to. Every value is round-trip verified before each session.
    "gains": {
        "pid":    {"kp": 100.0, "ki": 0.0, "kd": 10.0, "vs": 100.0},
        # Re-derived 2026-07-26 (second time that day) from the MEASURED
        # plant: tau_v=0.02 s (vstep step-response campaign, after the T2
        # TX-buffer fix removed the 36 ms control blind spots). History:
        # 1634.66/300.31 (20 steps/mm world, never real) -> 3269.32/600.61
        # (correct scale, guessed tau_v=0.05) -> these (measured tau_v).
        "lqr":    {"lqth": 2861.82, "lqom": 526.83,
                   "lqx": 0.0707, "lqxd": 2.029},
        # catch=60 (2026-07-26, wall work resumed): gentle catches for the
        # balance-wall experiments — Campaign B's ~250 ms plateau was
        # measured at gate 60, so post-fix comparisons must use it too.
        # Restore 200 (Josh's preferred crisp swings) for swing-focused
        # or throughput work.
        # supow=16000 (2026-07-27 00:30, overnight diagnosis): the 12000
        # "duty-scaling" theory was WRONG — supow caps cart VELOCITY, and
        # below ~14000 the pump cannot beat friction at all: 42/42 probes
        # at 8000-13000 stalled at +-80 deg around hanging, zero frames
        # near the top (analysis/why_no_catch.py). 16000 climbs fine; the
        # post-fix problem is the CATCH GATE, not the power: at gate 60
        # the pendulum circulates instead of catching. overnight.py
        # ladders the gate (90/120/150/200) at supow 16000.
        "common": {"supow": 16000, "catch": 60},
    },

    "trial": {
        "swing_timeout_s": 25,        # no catch by then -> trial over
        "balance_cap_s": 20,          # balancing this long = success, stop
        "home_timeout_s": 40,
        # Settle = "not whipping around", NOT stillness — a light pendulum
        # takes minutes to truly still, and swing-up works from any state.
        # This only bounds the variance of trial starting conditions.
        "settle_omega": 150.0,        # deg/s
        "settle_hold_frames": 5,      # ~0.5 s below the threshold
        "settle_timeout_s": 45,       # on timeout: warn and proceed anyway
        "damp_timeout_s": 35,         # active damping (firmware caps at 30 s)
        "recenter_deadband_steps": 400,
        "rehome_every_trials": 20,    # unconditional re-home cadence
        "rezero_every_trials": 10,    # encoder re-zero cadence (needs stillness)
        "rezero_still_timeout_s": 90,
        "slip_warn_steps": 100,       # |slip| above this = stall suspected
        "track_drift_warn_steps": 150,   # bench: ±60 steps is normal
        "track_drift_stop_steps": 400,
    },

    # ---------------- Campaign A: swing reliability (Phase 4) ----------------

    "campaign_swing": {
        # Search space, bounded well inside the firmware clamps and
        # anchored around the known-good baseline (supow 16000, catch 200).
        "space": {
            "supow": (8000, 24000),   # swing power, steps/s
            "catch": (60, 250),       # handoff omega gate, deg/s
        },
        "repeats_per_point": 6,       # catch-rate resolution ~±20%/point;
                                      # TPE tolerates that noise
        "swing_timeout_s": 25,
        "study_name": "swing_a",
        # sqlite storage makes the campaign RESUMABLE across interruptions.
        "storage": "sqlite:///logs/optuna_swing.db",
    },

    # ---------------- Campaign B: LQR balance gains (Phase 4) ----------------

    "campaign_balance": {
        # Re-centered 2026-07-26 on the measured-plant baseline (2861.82 /
        # 526.83, tau_v=0.02) after the T2 loop fix. The old run's landscape
        # (plateau at moderate gains, degrading at weak lqth and at the
        # aggressive corner) was measured against the BLIND 138 Hz loop and
        # is superseded — hence a fresh study name so the old posterior
        # doesn't bias the new search.
        "space": {
            "lqth": (1500, 5000),
            "lqom": (250, 1100),
        },
        "repeats_per_point": 3,       # median-of-3 (Phase 3 noise floor)
        "swing_retries": 3,           # re-swing a missed catch, don't score it
        "study_name": "balance_c_postfix",
        "storage": "sqlite:///logs/optuna_balance.db",
    },

    # Scoring weights — see tuner/scorer.py for the reasoning behind each.
    "scoring": {
        "upright_cap_ms": 20000,      # matches balance_cap_s
        "w_time": 100.0,              # full-cap balance earns 100
        "w_angle": 30.0,              # mean |theta| of 45 deg would cost 30
        "w_cart": 30.0,               # riding the soft limit costs 30
        "abort_penalty": {
            "abort_angle": 10.0,      # ordinary fall
            "abort_spin": 40.0,       # runaway — heavier penalty
            "abort_limit": 30.0,      # walked into the fence hard stop
        },
        "never_caught_base": -1000.0, # never-caught sits far below any catch
    },
}
