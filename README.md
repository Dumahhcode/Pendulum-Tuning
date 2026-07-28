# Pendulum Autotuner — Laptop Software

Laptop-side software that tunes a physical inverted pendulum's balance
controller autonomously, plus the ESP32-S3 firmware it drives. Built in
phases with a hardware verification gate on every change (see
`AUTOTUNER_HANDOFF.md` §7).

**Status:** phases 0–4 complete and hardware-verified — the rig swings up,
catches, balances, scores, damps, recovers, and runs unattended optimizer
campaigns overnight (one 8-hour run: 106 optimizer points, 290 trials, zero
errors). Current work is breaking a structural ~200 ms balance ceiling that
gain tuning provably cannot fix; see `AUTOTUNER_HANDOFF_RETURN.md` — the
living build log, and the file to read first.

## One-time setup

Python 3 is already installed. The only package needed so far is `pyserial`
(already installed). If you ever move to a new machine:

```bash
pip install pyserial numpy
```

## Running Phase 0 (telemetry logger)

1. Plug in the ESP32 over USB. Power state doesn't matter for logging —
   USB-only is fine (the motor PSU can stay off).
2. **Close the Arduino Serial Monitor and the browser UI.** Only one
   program can hold the COM port.
3. From a terminal in this folder:

```bash
python phase0.py
```

4. Stop it with **Ctrl+C**. It prints a summary and the Phase 0 gate verdict.

### What you should see if it's working

- `Using port: COMx` — it auto-detects the ESP32. If it can't, it lists
  every port it found; put the right one in `tuner/config.py` as
  `"port": "COM3",` and run again.
- A status line updating every second, like:

```
[    12s] mode=Idle      theta=  179.85 omega=     0.2 cart=    0.0mm homed=n limL=- limR=-  | frames=118 text=2 errors=0
```

- With the pendulum hanging, `theta` should be near **+180 or −180**.
  Rock it by hand: `theta` follows and `omega` spikes while it moves.
- `frames` should climb by about **10 per second**.
- `errors` should stay **0**.

### The Phase 0 gate (before we build anything further)

- Run it for **10 minutes**: zero parse errors.
- Move the pendulum by hand and confirm `theta`/`omega` track it.
- Press each limit switch by hand and confirm `limL`/`limR` flip to `!`.

### Troubleshooting

| Symptom | Meaning / fix |
|---|---|
| `Could not open COMx ... Access is denied` | Something else holds the port. Close the browser UI tab and Arduino Serial Monitor. A previous logger may also still be running invisibly in the background — ask Claude to check. |
| Connected but `frames=0` | The board is sitting silent in bootloader mode (a port-open can knock it there). The logger now recovers automatically: after 3 s of silence it pulses the reset line — same as pressing RST — and telemetry starts. You'll see a `pulsing reset line` message. |
| `*** WARNING: board rebooted mid-session` | The board reset on its own (not from our recovery pulse). Tell Claude — this is worth knowing. |
| `*** PARSE ERROR` lines | Paste them to Claude. The raw line is preserved in the log. |
| `frames` stays 0 | Wrong port, or firmware not running. Check the boot messages appear when you press the board's reset button. |
| `*** serial disconnected` | USB dropout. The logger auto-reconnects and keeps logging; if it keeps happening, check the cable and Windows USB power settings (see §8 of the spec). |

## Running trials (Phase 2)

```bash
python phase2.py 10
```

Runs complete autonomous swing→catch→balance trials with the baseline
gains from `tuner/config.py`, classifying and scoring each from the
firmware's episode reports. **You must watch the rig** — this is the
supervised phase. Ctrl+C stops cleanly (idles and disarms). Each session
writes `logs/trials_*.jsonl`: the full serial stream plus one consolidated
record per trial (gains, outcome, score, episode summaries, events).

The firmware watchdog is armed for every session: if the program dies for
any reason, the rig stops itself within a second.

## Files

| File | What it is |
|---|---|
| `phase0.py` | Read-only telemetry logger (Phase 0) |
| `phase2.py` | Trial runner — run this for trials |
| `phase4_swing.py` / `phase4_balance.py` | Optimizer campaigns (Optuna TPE, resumable) |
| `overnight.py` | Staged unattended overnight driver (verify → campaign → confirm → safe shutdown + report) |
| `bench.py` | Manual bench-test steps (home/jog/backstop/swing) |
| `tau_v.py` | Cart velocity step-response + control-tick timing measurement |
| `filter_probe.py` | Filter-lag experiment (sweeps omega smoothing at fixed gains) |
| `diagnose_drift.py` | Splits limit-switch wander from real belt/motor slip |
| `verify_slip.py` / `touch_test.py` / `watch_switches.py` | Hardware health gates |
| `analysis/` | Offline log analysis scripts |
| `hardware/pcb/` | Carrier-board fab package (gerbers, ODB++, BOM/pick-and-place) — see its README |
| `tuner/config.py` | **All settings live here** — port, gains, trial caps, scoring weights |
| `tuner/rig.py` | Race-proof rig client (episode-id judging, verified writes) |
| `tuner/trial.py` | The trial state machine |
| `tuner/scorer.py` | Trial → score |
| `tuner/safety.py` | Heartbeat thread |
| `tuner/transport.py` | Serial port handling, reconnect, read-only enforcement |
| `tuner/protocol.py` | Parses `S{}` telemetry / `E{}` events / free text |
| `logs/` | One append-only `.jsonl` file per run (created automatically) |
| `AUTOTUNER_HANDOFF.md` | The spec this is being built from |
| `AUTOTUNER_HANDOFF_RETURN.md` | Living build log — divergences, bugs, results |
| `pendulum_handoff_full.md` | The original project handoff (hardware, history) |
| `pendulum_v3_serial.ino` | Current firmware — 1b soft limits + 1a events/episodes |
| `firmware_backups/` | Pre-change firmware backups (one per phase) |
| `pendulum_working_swing.ino` | Pre-strip backup — reference for soft limits |

## Reading the log

Each line of a `.jsonl` file is one JSON object:

- `"kind": "telemetry"` — one parsed `S{}` frame in `data`
- `"kind": "event"` — one parsed `E{}` event in `data` (Phase 1a firmware onward)
- `"kind": "text"` — a free-text firmware line (aborts, homing faults, boot) in `raw`
- `"kind": "parse_error"` — a line that failed to parse; original preserved in `raw`
- `"kind": "transport"` — connect/disconnect/reconnect events

Every record has `t` (wall-clock Unix time) and `mono` (monotonic seconds,
used for measuring gaps and durations).
