# Autotuner — Return Handoff (living document)

**Status: in progress — updated as the build proceeds, not written at the end.**
Written for a reader who has the hardware but no memory of the conversations.

---

## TL;DR

- **Phase 0 (read-only telemetry logger): built, hardware-verified, GATE
  PASSED** (2026-07-26). Functional run: theta/omega tracked hand movement
  including full rotations, both limit switches observed flipping in
  telemetry. Soak run: 10 continuous minutes, 6080 frames at exactly
  10.0/s, zero parse errors, zero disconnects, zero reboots, longest
  inter-frame gap 0.10 s. Run `python phase0.py`, see README.md.
- **Phase 1b (soft limits): done and hardware-verified** — including a
  fence-pinned full-power swing-up stress test with zero switch contact.
  Margin default 1400 steps (bench-measured). The original
  swing-up-hits-hard-stops problem is fixed.
- **Phase 1a (events + episodes): done and hardware-verified same day** —
  every reachable abort/catch/home/refuse event deliberately triggered and
  confirmed distinct and correct; episode summaries carry control-rate
  metrics. All firmware flashing done via arduino-cli from this machine.
- §8-checklist items already verified: soft limits both directions; hard
  switches as backstop; angle abort labelled event; spin abort labelled
  event (at lowered test threshold).
- **Phase 1c (heartbeat watchdog): done and hardware-verified same day** —
  laptop killed mid-swing with no cleanup; rig froze itself in under a
  second, visually confirmed.
- **Phase 1d (slip accounting): done and hardware-verified same day** —
  the spec's stall detector was physically impossible (no cart sensor; see
  divergence #4); replaced with ground-truth slip measurement at switch
  contact. **ALL FIRMWARE PHASES (1a–1d) COMPLETE.**
- **Phase 2 (trial runner): done, gate passed same day** — 10 consecutive
  autonomous trials, all correctly classified (confirmed by observation),
  automatic re-homes after limit hits, full JSONL logging. Baseline catch
  rate 5/10; all catches at the edge of the 200°/s gate and lost within
  400 ms — the tuner has real headroom to win.
- **Key discovery:** swing-up back-drives the stepper (negative slip up to
  −741 steps/37 mm per energetic swing) — see bug table. Consider raising
  motor current before overnight runs.
- **Phase 3 (repeatability): done same day** — catch rate 85%±8%,
  caught-score σ=10 vs 30–50-point effect sizes: **optimization is
  viable**. 3 repeats per balance point; swing-reliability campaign first.
  81 trials/hour measured.
- **Phase 1e (active damping, Josh's request): done same day** — inverse
  energy pump, deep/shallow split; caught-trial cycle down to 19 s (Phase
  3's 81 trials/hr was measured WITHOUT damping — real throughput is now
  higher).
- **Phase 1f (calibration correction): done same day** — the drivetrain is
  GT2 40T (40 steps/mm), NOT 32T HTD5 (20 steps/mm) as all prior docs
  claimed. Ruler-verified. LQR gains regenerated (2× theta/omega). See
  divergence #0 — all mm figures in older notes are 2× overstated.
- **Phase 4: both campaigns RUN.** Campaign A: hand-tuned swing baseline
  is optimal. Swing-up over-rotation limiter added mid-campaign (Josh
  spotted helicoptering — swing-up was the last unguarded regime); gentle
  catches (~58°/s at gate 60) now reliable and the trial default.
  Campaign B: 2-D LQR search honestly reports gains are NOT the current
  lever — balance hits a structural ~250 ms wall regardless of gains.
- **Phase T1 (vstep tau_v test hook): done, gate PASSED 2026-07-26.**
  New `vstep <vel> <ms>` drives the exact commandSpeed() path balance
  uses while recording (micros, pos, FAS ramp vel, slewed cmd) per
  control tick to RAM, then dumps `V,` lines from Idle. `vstep 0` =
  no-motion tick-timing probe; `c vdump` re-dumps. `tau_v.py` is the
  laptop driver/analyzer. Motion gate: 8/8 clean step-response runs,
  Josh watching, correct recenter between each.
- **The ~140 Hz control-tick mystery: SOLVED and FIXED (T2, same day).**
  Cause (measured with `vstep 0`): the scheduler was fine (median tick
  exactly 5.00 ms) but the ~550-byte S{} telemetry line at 115200 baud
  BLOCKED loop() ~36 ms per 10 Hz frame — ESP32 HardwareSerial has no
  software TX buffer by default, and the gaps sat exactly on the 101 ms
  telemetry grid. Every balance trial to date ran with the controller
  blind a third of the time. Fix: `Serial.setTxBufferSize(2048)` before
  `Serial.begin` (fw T2). Verified: 198 Hz effective, ZERO gaps >15 ms,
  max tick 6.0 ms — including under full-speed motion.
- **tau_v MEASURED (both before and after the TX fix): the plant is an
  accel-limited RAMP, not a first-order lag.** t63 scales with
  amplitude (post-fix: 5 ms @2000 steps/s, 27 @5000, 41 @10000,
  60 @16000; effective accel ~150–180k steps/s² ≈ 4 m/s², symmetric,
  steady-state exact). Corrections ≤2000 steps/s complete in ~1 tick.
  The old tau_v=0.05 guess was ~2.5× pessimistic in balance's operating
  band; linear surrogate tau_v=0.02 adopted in `lqr_gains.py` (comment
  there documents the measurement). New gains derived and set as the
  config LQR baseline: **lqth 2861.82, lqom 526.83** (softer than the
  3269/601 the faulty model produced), lqx/lqxd unchanged.
- **First post-fix supervised LQR session (6 trials, new gains, gate 60,
  2026-07-26 evening): inconclusive on the wall, and it surfaced a real
  side effect.** Catches 2/6: upright 454 ms and 96 ms. Honest framing:
  454 is 93rd-percentile of Campaign B's 28 caught episodes (median 212,
  outliers 369/390/501/772) — achieved from the largest catch offset on
  record (4861 steps), so promising but n=2 proves nothing. The side
  effect: swing-up is now OVER-energized (see bug table: T2 raised pump
  duty ~43%; three fence hits with record back-drive slips to −1552).
  supow scaled 16000→12000 in config, PENDING hardware verification.
- **OVERNIGHT CAMPAIGN C RUN (2026-07-27 01:22–09:22, Josh-authorized,
  fully autonomous via `overnight.py`): 106 TPE points × median-of-3,
  290 caught trials, ZERO rig errors, 9 thermal cooldowns (5 min driver-
  off per 45 min), safe end state (idle/disarmed/disabled/baseline
  restored).** Ran at supow 16000 / catch 90 — the overnight gate ladder
  proved gate 60 unreachable post-fix and supow<14000 cannot climb at
  all (see bug table). **Result: the wall is CONFIRMED structural, not
  gains — second time, now with the clean 198 Hz loop and measured-model
  gains.** Broad plateau −31…−45 across lqth 1500–5000 / lqom 250–1100;
  nominal best 4558/372 (−31.4) FAILED its confirmation triple (median
  −61) — plateau noise, caught by the confirmation stage working as
  designed. Median upright 202 ms at gate 90 (pre-fix: 212 ms at gate
  60); tail thicker post-fix: 15 trials ≥440 ms, max 843 ms.
- **New prime suspect (2026-07-27 morning analysis): encoder resolution,
  not dynamics.** The PWM encoder resolves ~0.35°/count, so raw omega
  differencing at 200 Hz carries ~70°/s of quantization noise — that is
  WHY the firmware needs OMEGA_LPF 0.75 (~15 ms lag) + median-of-5, and
  why raising lqom amplifies noise as fast as it adds damping (the
  plateau's mechanism). Next levers, in order: a firmware state
  estimator (complementary/Kalman at 200 Hz, using commanded cart accel
  as the model input) to replace brute-force filtering; a cheap
  no-firmware probe first (supervised olpf/alpf sweep at fixed gains);
  better encoder hardware as the long-term fix. Phase 5 unattended runs
  remain gated on §8 (USB selective suspend still enabled).
- One real bug found and fixed on day one — see the bug table (board
  silently stuck in bootloader mode; logger now auto-recovers).

## Phase log

| Phase | State | Verified on hardware? |
|---|---|---|
| 0 — telemetry logger | built | **yes — gate passed 2026-07-26** |
| 1b — soft limits (done first, out of spec order) | done | **yes — gate passed 2026-07-26** |
| 1a — E{} events + episodes | done | **yes — gate passed 2026-07-26** (home-fault events untested — would need a wiring change to trigger) |
| 1c — heartbeat watchdog | done | **yes — gate passed 2026-07-26** (killed mid-swing, cart froze <1 s, visually confirmed by Josh) |
| 1d — stall handling (redesigned: slip accounting, see divergences) | done | **yes — gate passed 2026-07-26** (clean contact −3 steps vs forced stall +1729, cross-checked against hold duration) |
| 1e — active damping (added at Josh's request, not in spec) | done | **yes — 2026-07-26** (deep damp ~15 s to near-still for zeroing; shallow ~5 s between trials; caught-trial cycle down to 19 s vs 44 s) |
| 1f — GT2-40T calibration correction (see divergence #0) | done | **yes — 2026-07-26**, ruler-verified 4000 steps = 100 mm; LQR gains regenerated; 2 clean trials after |
| 2 — trial runner (fixed gains, supervised) | done | **yes — gate passed 2026-07-26**: 10/10 trials correctly classified (Josh confirmed against direct observation) |
| 3 — repeatability characterization | done | **yes — 2026-07-26**, 20 autonomous trials; see results section |
| 4 — optimizer | **Campaign A RUN (2026-07-26, 12 points × 6 probes, supervised): the hand-tuned baseline supow=16000/catch=200 won outright** (0.956, 6/6, no fences); every deviation worse. Fence-hit rate rises steeply with power ≥18k (back-drive slip) and tight gates (70–155) starve within the 25 s timeout. Study resumable in `logs/optuna_swing.db` (survived one crash mid-run, resumed with zero loss). LQR live-tested first time: 696 ms best-of-day on a gentle catch. **Campaign B RUN (10 points × 3 median-of-3 LQR trials, gentle catch=60, zero crashes): landscape is a broad plateau at −36…−40 for moderate gains (best 2393/223 at −35.9, statistically tied with 3 others), degrading at extremes (weak lqth −47, aggressive corner −48…−57). Headline: NO gain set balances past ~250 ms even from ~58°/s catches — the bottleneck is structural, not gains.** Prime suspects, in order: the un-verified tau_v=50 ms cart-velocity model (the original handoff §11 flagged exactly this: "if LQR underperforms, measure the real velocity step response"), the ~140 Hz effective control tick, and angle/omega filter lag. Study in `logs/optuna_balance.db` | yes (2-D supervised gate: honestly reported as not improving) |
| T1 — vstep tau_v test hook (first balance-wall change) | done | **yes — gate passed 2026-07-26**: no-motion path (`vstep 0` dump + tick stats) and motion path (8/8 step-response runs, Josh watching) |
| T2 — serial TX buffer (the 140 Hz fix) | done | **yes — 2026-07-26**: tick timing re-measured before/after — 138 Hz with 36 ms gaps on the telemetry grid → 198 Hz, zero gaps >15 ms, max 6.0 ms, held under full-speed motion |
| C — overnight balance campaign, post-fix (`overnight.py`, study `balance_c_postfix`) | **RUN 2026-07-27**, 106 points / 290 caught trials / 0 rig errors over 8 h autonomous | yes (Josh authorized overnight; staging caught two setup bugs first — see bug table). Verdict: plateau again, best failed confirmation; wall ≈ unchanged (median 202 ms @ gate 90). Gains are exonerated; suspicion moves to encoder noise/filter lag |
| 5 — overnight | not started (§8 checklist + Vref decision first) | — |

## Architecture as built

Phase 2 completed the laptop stack through the trial runner:

- `tuner/rig.py` — synchronous rig client over the threaded transport.
  Home of the race-proof primitives every layer must use:
  `wait_new_mode(mode, after_ep)` (episode-id-keyed transition
  confirmation) and `fresh()` (drain-then-newest for `set` verification,
  with per-key `ECHO_TOLERANCE` matched to firmware echo precision).
- `tuner/safety.py` — heartbeat thread, fixed 5 Hz timer, dies with the
  process (which is the point — the firmware watchdog then idles the rig).
- `tuner/trial.py` — the trial state machine: recenter → settle →
  (periodic re-zero) → swing → catch → balance (capped) → classify from
  episode summaries → failure-table responses (re-home on limit/slip,
  CampaignStop on home-fault/watchdog/reboot) → recenter.
- `tuner/scorer.py` — episode summary → scalar; weights in config.
- `phase2.py` — CLI; append-only JSONL per session (full raw stream +
  one consolidated record per trial).

Phase 0 established the bottom two layers of the spec's §4 stack:

- `tuner/transport.py` — port auto-detect (Espressif VID 0x303A), reader
  thread with manual line framing (not `readline()` — it can return partial
  lines on timeout), reconnect with exponential backoff, and a `read_only`
  flag enforced in code so Phase 0 physically cannot transmit.
- `tuner/protocol.py` — S{}/E{}/free-text classification. Parse errors never
  raise; the raw line is preserved in the log record.
- `tuner/config.py` — all settings in one dict.

## Divergences from the spec (§ = AUTOTUNER_HANDOFF.md)

*The most important section. Updated whenever reality disagrees with the spec.*

0. **THE MECHANICAL SCALE IN ALL PRIOR DOCUMENTATION WAS WRONG (found
   2026-07-26, by Josh).** The transmission is a **GT2 belt (2 mm pitch)
   with a 40-tooth pulley = 80 mm/rev = 40 steps/mm** — not the 32T HTD5 /
   160 mm/rev / 20 steps/mm that `pendulum_handoff_full.md` documents.
   The old handoff's warning that "40 steps/mm comments are stale" was
   exactly backwards. **Ruler-verified:** a commanded 4000 steps moved the
   cart a measured ~100 mm. Consequences:
   - Every millimeter figure in earlier sections of THIS document is 2×
     overstated; the step values are authoritative. True numbers: track
     ≈ 384 mm, soft margin 1400 steps = 35 mm, max back-drive slip
     −741 steps ≈ 18.5 mm, top speed 20000 steps/s = 500 mm/s.
   - PID trials were unaffected (PID is unit-agnostic, tuned in steps).
   - The deployed LQR gains were computed for a world that didn't exist:
     regenerated with `lqr_gains.py` at 40 steps/mm — `lqth 3269.32`,
     `lqom 600.61` (exactly 2× old), `lqx`/`lqxd` unchanged (unit-free).
     Old LQR gains were never used in a trial, so no data is contaminated.
   - Firmware constants fixed (Phase 1f flash); mm speeds ("speed 150")
     now deliver true mm/s (previously half).
   - **Spec §6's LQR search ranges must double for lqth/lqom**: use
     lqth 1600–6000, lqom 200–1400, anchored at the new baseline.

1. **§2 "c swing silently does nothing if !homed" is subtly wrong.**
   Reading the firmware: `startSwingUp()` sets `mode = SWING_UP`
   unconditionally; `controlSwingUp()` just returns early when `!homed`.
   So the rig enters Swing-up mode and **sits there forever doing nothing** —
   a hang state, not a no-op. The trial runner must check `homed` before
   sending `c swing`, and needs a swing-up timeout regardless.
2. **§3.4 proposed stall detector guards the wrong moves.** The proposal
   compares `|commanded velocity|` (i.e. `fasCmdVel`) against position
   change — but `fasCmdVel` is 0 during *position* moves (homing hunts,
   recentering), which is exactly where a mechanical jam is most likely.
   Plan: use FastAccelStepper's own ramp speed
   (`getCurrentSpeedInMilliHz()`, signed) as "commanded", which is valid in
   both velocity and position moves. To be designed properly in Phase 1d.
3. **Phase 0 "sends nothing" carries one deliberate nuance.** The logger
   still transmits no serial *data* (enforced in code), but it may pulse the
   reset **control lines** to recover a silent board (see bug table). A
   reset pulse is the same electrical act as pressing the RST button.
   Consequence for later phases: any reconnect/recovery path must assume
   the board may have rebooted (homed=false, gains back to defaults) —
   which the spec's "re-verify all gains and re-home after reconnect" rule
   (§4) already covers. The rule is now known to be load-bearing, not
   precautionary.
4. **§3.4 stall detection is physically impossible as specified — the
   biggest divergence in the project.** The spec's algorithm compares
   commanded velocity against "the derivative of cart position", but there
   is no cart position sensor: `cart` IS the generated step count.
   Held-belt stalls skip motor steps silently while the count keeps
   climbing — commanded and "measured" agree *by construction*. Replaced
   with **slip accounting**: at every limit-switch contact (the only
   ground-truth position reference), the abort event reports
   `slip = |count − true switch position|`. Bench: −3 steps clean vs
   +1729 forced-stall, matching the hold duration. Laptop-side trial
   timeouts + periodic re-homing cover live stalls; true live detection
   awaits TMC2209 StallGuard (UART wiring, spec §11). The spec's
   "≥3 stalls in 10 trials → stop campaign" rule maps to "repeated
   large-slip limit events or track-length inconsistency across homings".
5. **Round-trip gain verification needs tolerances, not equality.**
   Telemetry echoes gains at fixed decimal precision (`lqth` 1 decimal,
   `lqx` 4 decimals, `supow` 0 decimals — see `broadcastState()`). E.g.
   `set lqth 1634.66` echoes as `1634.7`. The verifier must compare within
   half a unit of last printed decimal per key. Spec §2.1 doesn't mention this.

## Firmware changes made

**Phase 1b — soft limits (2026-07-26), in `pendulum_v3_serial.ino`.**
Done *before* 1a (spec order swapped): smallest change, fixes the live
swing-up-hits-hard-stops problem, and makes 1a's deliberate-abort bench
tests safer. All logic mined verbatim from `pendulum_working_swing.ino`:

- Globals `softLimitsOn` (default true), `softMargin` (600 steps = 30 mm at
  the real 20 steps/mm — the stale "40 steps/mm" comment was NOT copied),
  `softMin`/`softMax` computed at every homing.
- `blockedDir()`: soft-limit check after the hard-switch check. Because it
  runs inside `commandSpeed()`, velocity modes (balance/swing-up) get their
  velocity zeroed WITHOUT the mode aborting — pinned at the edge, still
  controlling, can drive away. This is the behavior that makes swing-up
  survivable.
- `checkLimits()`: position moves (jog/moveTo) hard-stop + go idle at the
  soft boundary. Homing is exempt (it deliberately seeks the switches).
- `serviceHoming()` right-switch success branch recomputes the window.
- Serial: `c softlim` toggle, `set smargin <n>` (0–5000, re-derives window
  immediately if homed). Telemetry adds `soft`, `smargin`, `smin`, `smax`.
- Boot banner now says `1b: soft limits` so a successful flash is
  verifiable from the serial stream.
- Backup of the pre-change firmware:
  `firmware_backups/pendulum_v3_serial_pre1b.ino`.

**Bench results (2026-07-26, all driven over serial by Claude with Josh
watching the rig; `bench.py` is the driver):**

- Homing, jog-to-fence both directions, and the hard-backstop check (fence
  off, slow jog into the switch) all passed.
- The margin watch-item proved real: at the original 600-step (30 mm)
  margin, a swing-up staged near the fence **hit the switch** — measured
  632 steps of dynamic overshoot past the fence. The hard backstop caught
  it (failed safe). At 1200 steps the same stress test passed with 978
  steps of measured overshoot; **default baked into firmware: 1400 steps
  (70 mm)**, ~40% headroom, 629 mm of track still usable.
- The stress test also proved the pin-and-keep-swinging behavior: cart
  pinned at the fence for 8.6 s of full-power swing-up, mode never
  aborted, no switch contact, and it still caught upright afterward.
- Flashing was done via the Arduino IDE's bundled `arduino-cli`
  (`build/pendulum_v3_serial/` is the clean single-.ino build folder; the
  project root can't be a sketch folder — it has two .ino files).

## Serial protocol as implemented

**Additions over spec §2 (Phase 1a/1b, all verified on hardware):**

Telemetry `S{}` new keys: `soft` (bool), `smargin`, `smin`, `smax` (soft
limits), `spinab` (spin-abort threshold), `ep` (episode id), `ms`
(firmware millis, for event correlation).

New commands: `c softlim` (toggle soft limits), `set smargin <0-5000>`,
`set spinab <200-2000>` (spin-abort threshold — settable so the abort path
can be tested; reverts to 900 on reboot), `c hb` (heartbeat), `c arm` /
`c disarm` (watchdog gate; emits `E{"ev":"armed"}`/`{"ev":"disarmed"}`).
Telemetry also adds `armed`. Watchdog fires `E{"ev":"watchdog"}` and an
episode with outcome `watchdog`.

Behavior changes: `c swing`, `c center`, and `c damp` while un-homed now
emit `E{"ev":"refuse","cmd":...,"why":"not_homed"}` instead of silently
doing nothing / hanging in Swing-up.

Phase 1e adds: `c damp` mode (telemetry mode string `Damp`), `set dapow`,
telemetry key `dapow`, episode outcomes `damped` / `damp_timeout`.

Run-off detection (final, two layers, both bench-verified live):
`E{"ev":"revs","n":,omega,id,ms}` — the revolution counter (Josh's
design): 3+ consecutive same-direction passes through vertical = rotation
by definition, any speed; forces the swing-up/damp coast timers and emits
once per burst (reset by a direction reversal in the hanging region, and
at swing/damp start). Sits behind the speed tripwire (fast pass near
vertical) which reacts within one control tick. Trial default `catch`
restored to 200 (original swing crispness — Josh's preference; gate-60
findings retained for the balance-wall work).

Phase T1 adds (2026-07-26): `vstep <vel> <ms>` — velocity step-response
test hook. Idle only; vel clamped to ±userMaxSpeed, dur 100–1500 ms;
vel≠0 requires homed AND the travel budget (|vel|·dur·1.3 + 600 steps)
to fit inside the soft window from the current position, else
`refuse why=travel`; vel=0 is allowed un-homed (no motion — pure tick
timing). Mode string `Vstep` (full episode summary on exit; soft/hard
limits and checkLimits all stay active). After braking it emits
`E{"ev":"vstep","n":,"target":,"dur":,"ms":}` followed by `n` lines
`V,<us_since_first_sample>,<pos_steps>,<fas_ramp_steps_s>,<cmd_steps_s>`
and `E{"ev":"vstep_end"}` (dump is blocking serial from Idle, ~2 s max —
queued heartbeats are processed before the watchdog check afterward).
`c vdump` re-dumps the last buffer from Idle (e.g. after a limit abort
cut a run short).

Event lines (`E{...}` prefix), all with `ms` and (where relevant) episode
`id`:

- `{"ev":"boot","fw":"1a"}` — on boot; reconnect logic can detect reboots
- `{"ev":"abort","reason":"angle"|"spin"|"limit","which":"L"|"R","slip":n,theta,omega,cart}`
  (`which`/`slip` on limit aborts only; slip is steps of count-vs-reality
  drift measured at switch contact — see Phase 1d)
- `{"ev":"catch",theta,omega,cart}` — swing-up handed off to balance
- `{"ev":"home","result":"ok",cmin,cmax,cctr,smin,smax}` / `{"result":"fault","detail":...}`
- `{"ev":"refuse","cmd","why"}`
- `{"ev":"episode",id,mode,outcome,dur_ms,upright_ms,peak_theta,sum_abs_theta,n,peak_cart_dev,caught}`
  — emitted at every active-mode exit (Swing-up/Balance/LQR/Move/Homing),
  accumulated at the control rate. Outcomes seen in verification:
  `ok, done, cmd, cmd_idle, catch, soft_stop, abort_limit, abort_angle,
  abort_spin, home_fault` (also possible: `estop, enabled`).

Every mode change goes through one `setMode()` chokepoint, so no
transition can skip episode accounting.

**Phase 1a — events + episode summaries (2026-07-26), same file.**
Verified by deliberately triggering every reachable event on hardware:
un-homed refusals, home-ok, Move/done, Move/soft_stop, limit abort (fence
off, slow jog into switch), angle abort (balance-from-hold, tipped past
45°), spin abort (at a temporarily lowered 400°/s threshold — see bug
table for why), and a full swing→catch→balance chain including a
caught-then-fell-in-247ms episode with `caught:true`. Bench observations
recorded during verification:

- Effective control tick during balance ≈ 140–160 Hz, not the nominal
  200 Hz (episode `n` vs `dur_ms`). Controllers use measured dt so this is
  not itself a bug, but worth investigating before LQR retuning.
- A hand-flick cannot reach 900°/s filtered omega within the 45° window —
  the angle abort always wins (636 and 787°/s attempts). Hence `set
  spinab`: testable threshold, reboot-safe default of 900.
- Home-fault events are implemented but untestable without deliberately
  miswiring a switch; left for an opportunistic test if a homing fault
  ever occurs naturally.

**Phase 1c — heartbeat watchdog (2026-07-26), same file.**
`c hb` refreshes the timestamp (checked first in the command chain — it
arrives at 5 Hz); `c arm`/`c disarm` gate it so manual/browser use is
unaffected (disarmed by default, and on boot). Timeout 1000 ms → single-shot:
emits `E{"ev":"watchdog"}`, disarms itself, `goIdle("watchdog")`. Telemetry
adds `armed`. Verified three ways: (1) disarmed + silent for 3 s → nothing
fires; (2) armed + heartbeats → stays armed, then heartbeats stopped with
the port open → fired at 0.91 s, event observed; (3) the real gate: armed,
swing-up running, laptop process killed with `os._exit` (no cleanup) →
reconnect shows Idle/disarmed/frozen, Josh visually confirmed the cart
froze dead ~1 s into the count with the rod coasting free.

The §4 "serial TX might block the loop" worry is resolved for this rig:
the CH343 UART bridge drains the ESP32's TX at line rate regardless of
whether the USB host reads, so a dead laptop cannot stall `loop()` — and
test (3) demonstrated the watchdog firing exactly in that condition.

**Phase 1d — slip accounting (2026-07-26), same file.** See divergence #4
for why the spec's stall detector was impossible and what replaced it.
Limit abort events now carry `"slip"` (normalized: positive = step count
overran the physical cart; only meaningful when homed). No timer-based
detector exists, so there is nothing to false-fire at soft limits (the 1b
fence-pinning stress produced zero spurious events).

**Bench observation for Phase 2:** measured track length (`cmax`) wandered
across the session's homings: 15375 → 15367 → 15351 → 15335 → 15279 →
15247 → 15271 (±60 steps ≈ 3 mm). Switch mechanical repeatability, most
likely. The laptop's cross-homing consistency check needs a tolerance of
roughly ±100 steps before it cries wolf.

**Phase 1e — active damping (2026-07-26, Josh's request), same file.**
New `DAMP` mode: the exact inverse of swing-up's energy pump (same
`swingSign` convention, direction negated), with effort capped
proportionally to |omega| (`DAMP_OMEGA_VEL` = 50 steps/s per deg/s) so the
cart nudges gently near stillness instead of lurching. `c damp` (refuses
un-homed), `set dapow` (500–40000, default 12000, echoed as `dapow`).
Exit: |omega| < 8°/s AND |theta| > 120° (hanging) for 10 ticks — the theta
condition prevents a false "damped" at the apex of a near-inverted swing,
where omega is also ~0. 20 s firmware timeout (`damp_timeout` outcome).
Emits normal episode summaries.

Bench: from a violent over-the-top state to hanging-calm in 14.5 s (vs
60+ s natural decay). Refined same day: exit needs 40 ticks (~200 ms) of
sustained calm; two-level laptop scheme (`deep` before zeroing, shallow
between trials, both with retry-until-actually-calm). **The mode went
through a five-bug helicopter saga before reaching its final form — read
that bug-table row before touching controlDamp().** Final regime logic:
coast while rotating (top-crossing seen within 1.2 s, timer reset at damp
start), brake hard while swinging, spin abort only while driving, no
damping without a plausible encoder zero. Caught-trial cycle ~19–34 s
(depending on post-fall rotation) vs the pre-damping 44 s mean.

## Scoring function as implemented

`tuner/scorer.py`, weights in `tuner/config.py` under `"scoring"`:

- Caught trials: `w_time·(upright_ms capped at 20 s)/cap − w_angle·(mean
  |theta|/45°) − w_cart·(peak_cart_dev/usable_half) − abort_penalty`.
  Weights 100/30/30; penalties angle 10, limit 30, spin 40. Reasoning:
  time upright dominates (that IS the objective); angle/cart terms
  distinguish tidy from sloppy balancing; spin is penalized hardest
  because a runaway is the helicopter failure class.
- Never-caught trials: −1000 + progress bonus (0–100, from the closest
  |theta| to upright seen at 10 Hz during swing-up). Keeps every
  never-caught trial far below every caught one while giving swing-up
  tuning a gradient.
- Verified orderings from real data: full-cap clean balance ≈ +96;
  caught-then-fell ≈ −30 to −50; never-caught ≈ −900 to −995.

**Phase 2 baseline session (10 trials, PID 100/0/10/100, supow 16000,
catch 200):** catch rate 5/10; every catch occurred at 150–195°/s (the
very edge of the catch gate) and fell within 100–400 ms; 4 swing-ups hit
the right fence/switch; 1 swing never entered the catch window in 25 s.
Trial duration 13–62 s (mean ≈ 35 s), matching the spec's budget.

## Phase 3 repeatability results

**Measured 2026-07-26, 20 consecutive autonomous trials, baseline PID
gains (log: `logs/trials_20260726_174742.jsonl`):**

- **Catch rate 17/20 = 85%** (binomial σ ±8% at n=20). NOTE: an earlier
  10-trial session measured 50% with identical gains — the difference
  tracks the number of slip/fence events (4 vs 1), so back-driving slip is
  the main session-to-session non-stationarity. Motor-current increase is
  the mitigation to explore.
- **Caught-trial score: mean −39.8, σ 10.0**, range [−67.6, −28.9].
- Upright time: median 87 ms, max 696 ms — baseline balance never
  survives a hot catch. Catch omega mean 172°/s (gate 200; min seen 59).
- Throughput: mean 44 s/trial → **81 trials/hour** (spec §10 predicted
  80–150 ✓). An 8-hour night ≈ 650 trials.

**Noise-floor conclusions (the Phase 3 gate decision):**

1. Within caught trials, σ=10 while the differences worth finding are
  30–50+ points (any gain set holding even 1–2 s scores ≈ −10 to +5 vs
  the current −40). Signal ≫ noise: **Bayesian optimization is viable.**
2. The caught/uncaught mixture is bimodal (−40 vs −900) — a raw
  per-point mean would be dominated by catch-rate luck. **Phase 4 design:
  (a) tune swing reliability first (score = catch rate over ~10 swings
  per point, exactly the spec's ordering); (b) for the balance campaign,
  retry swing-up until caught (cap ~3 attempts) and score only the
  balance episodes — removing catch noise from the balance objective.**
3. **Repeats per balance point: 3** (SEM ≈ 6 points → resolves ~1.5 s of
  upright-time difference), median-of-3 to shrug off outliers.

## tau_v measurement results (2026-07-26, fw T1 vstep hook)

Step response through the exact balance drive path (commandSpeed →
slew → FAS), measured velocity from position derivative at the control
rate. AFTER the T2 TX fix (the numbers that describe the rig going
forward):

| target (steps/s) | t63 (ms) | t90 (ms) | effective accel (steps/s²) |
|---|---|---|---|
| ±2000 | 5.0 | 5.0–5.7 | ~1 tick, accel unmeasurably high |
| ±5000 | 26.6 | 31.3–31.7 | ~150k |
| ±10000 | 40.4–42.8 | 49.9–54.1 | ~163–178k |
| ±16000 | 58.9–61.1 | 84.8–86.3 | ~157–164k |

- **Shape: constant-accel ramp** (t63 ∝ amplitude), NOT first-order lag.
  Effective accel ~150–180k steps/s² ≈ 4 m/s², symmetric, steady-state
  speeds exact (no step loss).
- BEFORE the TX fix the same test showed accel ~110–155k and t63 up to
  70 ms at 16000 — the 36 ms TX stalls froze the command staircase
  mid-ramp. That was the plant Campaign B actually fought.
- Model consequence: linear surrogate tau_v = V_typical/a_max ≈ 0.02 s
  for balance's 2000–5000 steps/s operating band (was 0.05, unverified).
  `lqr_gains.py` updated; new baseline gains lqth 2861.82 / lqom 526.83
  set in config (history preserved in the config comment).

## Bugs encountered and root causes

| Bug | Root cause | Fix |
|---|---|---|
| **Logger connected to COM3 but received zero frames, indefinitely** | The board's USB is a **CH343 UART bridge** (VID 1A86), and its DTR/RTS lines drive the ESP32's auto-reset circuit. Transitions on those lines during a port open can reset the chip — and if IO0 is low when EN rises, it lands in **bootloader (download) mode**, which is totally silent. The board sat in that state across reconnects; nothing was wrong with the port, cable, or firmware. Diagnosed by holding the port open and probing line states: telemetry flows in every steady state; only transitions matter. | Transport opens with DTR/RTS **deasserted** (no-transition state), and if the port is open but silent for 3 s it issues one **reset pulse** (RTS pulse with DTR low — guarantees a boot into the app, not the bootloader; electrically identical to pressing RST). `transport.reset_pulse()`, config `silent_reset_s`. |
| **Bench script three times judged a command by a telemetry frame emitted BEFORE the command took effect** (10 Hz stream, stale frame). Symptoms: two false "jog went idle early" failures, then a false "re-homed" success — which let the script send `move` DURING the real homing, silently hijacking it, leaving the rig un-homed | At 10 Hz, the first frame(s) after sending a command usually predate its effect. There is no episode/command ID in telemetry yet to correlate against | `wait_mode()` in bench.py: after any mode command, first confirm the mode transition actually appears in telemetry, THEN judge the outcome. A 4th incident during 1a: a `set spinab` round-trip verify read a pre-command frame and reported the write as failed when it had succeeded — so for `set` commands the rule is **drain the buffer and verify against the NEWEST frame**. Phase 2 trial runner must be built on both rules; Phase 1a's episode IDs and `ms` field exist precisely to make this robust |
| **Swing-up "frozen" — mode Swing-up, cart never moves, forever** | Rig was un-homed (see above) and `controlSwingUp()` silently returns when `!homed`, while `startSwingUp()` enters the mode regardless. Confirmed on hardware — this is spec-divergence #1 proven real. (An earlier "swing-up can't self-start from a still hang" theory was WRONG — retracted; two tests started fine from a settled hang) | Laptop must check `homed` before `c swing` and carry a no-progress timeout. Firmware refusal + event line is worth adding in 1a |
| **Motion commands sent during HOMING silently cancel/hijack it** | `processSerialLine` accepts `move`/`step`/`jog` in any mode; they overwrite `mode` and the target mid-hunt | Laptop rule: after `c home`, send NOTHING except telemetry reads until `homed && Idle` is confirmed via observed mode transitions |
| **Soft margin 600 steps: switch contact during fence-pinned swing-up** | Fence zeroes commanded velocity only once the cart is past the line; from 16000 steps/s the slew + FAS decel needs up to ~980 steps to physically stop | Margin default raised to 1400 steps (70 mm), bench-measured headroom ~40% |
| **`c swing` write timed out during the first crash test** | Two threads (heartbeat sender + main script) wrote to the same pyserial port concurrently — pyserial writes are not thread-safe on Windows | All serial writes go through one lock, heartbeats included. **Hard rule for the Phase 2 safety monitor**: one write path, serialized |
| **All mm figures 2× wrong; LQR gains half-strength** | The project inherited "32T HTD5, 160 mm/rev, 20 steps/mm" from `pendulum_handoff_full.md`; the physical hardware is GT2 2 mm × 40T = 80 mm/rev = 40 steps/mm. Nobody had ruler-checked a commanded move until Josh questioned the pulley | Firmware constants corrected (1f), `lqr_gains.py` corrected and gains regenerated, ruler verification (4000 steps → measured ~100 mm) now the standard check after any drivetrain change. Lesson: **verify the mechanical scale against a physical measurement, not documentation** — same class of error as the original stale-comment trap, one level deeper |
| **Swing-up repeatedly hit the right switch with large NEGATIVE slip (−153 → −741 steps within single sessions)** | The pendulum's reaction forces during energetic swings BACK-DRIVE the stepper — the motor skips backwards, the cart physically outruns its step count by up to 37 mm per swing. The soft fence is placed by count, so it drifts out of position DURING a swing-up; the physical switch (ground truth) catches it every time. This is the deep cause of the original "swing-up slams the stops" problem | Bench-visible via 1d slip accounting. Mitigations, in order: raise TMC2209 motor current (Vref pot at ~1.2 A vs 1.7 A rated — Josh's call, thermal check required); re-home more often (runner already re-homes after every limit/slip event); optionally lower swing power. NOT yet resolved — open item |
| **Phase 2 settle gate demanded near-stillness and timed out** (15°/s sustained ≈ ±3° amplitude; a light low-friction pendulum takes minutes to damp that far after a fall) | Threshold chosen from intuition, not from the pendulum's damping time constant | Settle = "not whipping" (150°/s for 0.5 s), timeout warns and proceeds — swing-up handles any starting state (bench-proven). Initial-condition variance is Phase 3's business |
| **Damp mode HELICOPTERED the pendulum** (spotted by Josh watching the rig; invisible in logs because Damp episodes carried no metrics) — followed by a five-bug fix chain | (1) Velocity-style inverse-pumping only removes energy from SWINGS; on a full ROTATION the per-pass accelerate/stop pulse nets ~zero or feeds it (−733→+954°/s in 0.7 s once instrumented). (2) First fix (speed-gated hold) froze the cart at the bottom of big swings — exactly where damping has leverage — and barely damped. (3) The new in-damp spin abort fired on NATURAL post-fall rotation while the cart was parked (gravity alone exceeds 900°/s). (4) Damping before the encoder was zeroed deadlocked — raw theta ~50° reads as "top half", hold forever. (5) The laptop's shallow-damp exit had no persistence and false-triggered on the momentary near-zero omega at swing turning points | Final design, all bench-verified: regime detector = "rod crossed the top within 1.2 s → rotating → coast; else swing → brake hard in the bottom half"; timer reset pessimistically at damp start; spin abort armed only while actively driving (`currentCmdVel > 500`); laptop skips damping when the zero isn't plausible and requires 4 consecutive calm frames; `peak_omega` added to all episode summaries so this class of misbehavior can never hide again. **Meta-lesson: an unmetered mode is an unwatched mode — and human eyes on the rig caught what the logs couldn't** |
| **Recenter judged "did not start" and killed the campaign** | At the corrected (2× faster) speeds, a 400-step recenter starts AND finishes inside one 10 Hz telemetry gap — a mode-frame wait can miss the whole move | Judge short motions by EPISODE EVENTS (always emitted at mode exit), never by sampled mode frames. Fifth and final member of the stale/sampled-telemetry bug family |
| **Helicoptering during SWING-UP** (spotted by Josh in both Phase 4 campaigns — swing-up was the last unguarded regime) | `controlSwingUp` pumped UNCONDITIONALLY: a missed catch went over the top and was re-fed on the way down — sustained circulation at 1100–1700 deg/s for the whole 25 s probe, driving the back-drive slip and fence hits | **Over-rotation limiter (2026-07-26):** a FAST pass near vertical (\|theta\|<30° AND \|omega\|>350°/s) marks over-energized; pumping pauses for 1.2 s per fast pass. Legitimate build-up apexes at near-zero omega and never trips it. Bench: normal catch unaffected; the provocation test (catch=30, formerly guaranteed helicopter) instead CAUGHT at 27 deg/s. **Side discovery: the limiter makes tight catch gates viable — gate 60 produced catches at ~58 deg/s. Campaign A's supow/catch conclusions predate this change and are partially obsolete** |
| **Control loop ran at ~140 Hz instead of 200 — every balance trial to date had the controller blind ~36 ms of every 100** | ESP32 HardwareSerial has NO software TX buffer by default (only the 128-byte hardware FIFO). The ~550-byte S{} telemetry line at 115200 baud needs ~48 ms of wire time, so `broadcastState()`'s println blocked loop() ~36 ms per 10 Hz frame. Found via the T1 `vstep 0` tick probe: median tick exactly 5.00 ms but gaps of ~36 ms spaced exactly 101 ms apart (the telemetry grid) | `Serial.setTxBufferSize(2048)` before `Serial.begin` (fw T2). Re-measured: 198 Hz effective, zero gaps >15 ms, max 6.0 ms, held during full-speed vstep motion. Lesson: **a blocking print inside a control loop is a latency bug you cannot see in the printed data itself — measure tick timing from inside** |
| **First post-T2 trial session: swing-up over-energized at gate 60 — 2/6 catches, repeated `revs` events, 3 right-fence hits with the biggest back-drive slips ever (−1152 / −1510 / −1552 steps)** | Post-fix, supow 16000 sends the rod over the top constantly (swing episodes showed 908–969 ms inside the 12° window!) but almost never below the 60 deg/s gate — it CIRCULATES instead of catching, drifting into fences. The first countermeasure ("scale supow by the 138/198 duty ratio → 12000") was **WRONG and is retracted**: supow caps cart *velocity*, not per-tick impulse, and the overnight sweep proved supow 8000–13000 cannot climb AT ALL — 42/42 probes stalled ±80° around hanging, zero frames near the top (`analysis/why_no_catch.py`, encoder zero verified healthy) | Keep supow=16000 (the only power that climbs) and raise the CATCH GATE until catches resume — overnight.py v2 ladders 90/120/150/200 and runs the balance campaign at the gentlest gate that works. Two lessons: **a latency fix re-tunes every controller tuned around the latency**, and **verify the mechanism of a "scaling law" before trusting the arithmetic** — the 138/198 ratio was dimensional plausibility, not physics |
| **Overnight v2 died at stage 0: HOMING FAULT `no_left_switch` — looked exactly like a broken switch/wiring at 00:35 with nobody watching** | Not hardware: the previous overnight run's safe-shutdown deliberately leaves the motor driver DISABLED, and the relaunch homed without re-enabling it. FastAccelStepper generates steps regardless of the ENA pin, so telemetry showed the count marching 50 000 phantom steps (cart physically still, both switches genuinely unpressed) until the homing travel guard fired | overnight.py stage 0 now sends `c enable` and VERIFIES `enabled:true` in telemetry before anything that moves. Lesson: **any script that can follow a safe-shutdown must re-assert the preconditions the shutdown tore down** — and a homing fault's first differential is "is the driver even enabled?" |
| **Overnight campaign scored the SAME point 9 times in a row (lqth 2131/lqom 266)** | overnight.py calls `BalanceCampaign.run(1)` in a loop (for cooldown/budget control), and each call re-created `TPESampler(seed=11)`. During Optuna's random-startup phase a freshly re-seeded sampler draws the IDENTICAL "random" point every call | `seed=None` (reproducibility of a noisy hardware objective was illusory anyway). Detected at the first cooldown pulse-check and restarted with only ~35 min lost — the repeats even doubled as a free 9-repeat noise-floor measurement. Lesson: **re-creating a seeded sampler per ask() silently degrades the search to a fixed sequence — check point diversity early in any long campaign** |
| **The great slip chase (2026-07-27 daytime): fence-hit slips grew from −1552 to −2321 steps; belt re-tension helped for exactly one 20 s test; Vref 1.7→2.12 V (1.2→1.5 A) helped marginally; switch brackets checked solid — nothing stuck** | TWO overlapping causes, separated by `diagnose_drift.py`: (1) **the right limit switch's trigger point wanders ±400 steps (±10 mm) between GENTLE, dynamics-free touches** — the lever is damaged/fatigued from a day of high-speed fence impacts. Since homing calibrates everything off that trigger, fence placement, cartCenter, track-length checks, and every slip number were measured against a wobbling ruler. A "late" trigger (+451) proves it is mechanical, not electrical noise. (2) Genuine back-drive step loss during hard swinging remains (~1168 steps per 20 s of full-power pumping at 1.5 A, measured against a fresh reference) | Right switch replacement/lever repair (Josh, hardware) — then re-verify with the touch-repeatability test (two gentle touches within ±60). Lessons: **when three plausible fixes change nothing, stop fixing and start discriminating** — and **before trusting any drift metric, verify the reference it is measured against**. `diagnose_drift.py` (touch-touch-swing-touch) is the discriminator; keep it |
| "Two copies of the logger running" confusion while diagnosing | On this machine `python` resolves through the WindowsApps app-execution alias, which spawns the real interpreter as a child — every invocation shows as **two** python.exe processes. Also, a logger whose terminal window is closed keeps running invisibly and holds the COM port. | Awareness (kill by command-line match, expect pairs). Later phases: a single-instance lock file may be worth adding. |

## Things tried that did not work

*(none yet)*

## Open items

- **The ~250 ms balance wall is the project's next real problem** — gain
  search alone cannot break it (Campaign B, 30 trials). Ordered plan,
  updated 2026-07-26 after the T1 hook landed:
  1. ~~tau_v motion measurement~~ — DONE 2026-07-26, before AND after the
     TX fix (logs `vstep_20260726_2115*.jsonl`, summaries
     `tauv_summary_*.json`). Plant = accel-limited ramp, ~150–180k
     steps/s² post-fix; ≤2000 steps/s corrections complete in ~1 tick.
  2. ~~Control-tick fix~~ — DONE same day (fw T2, see bug table).
     138 Hz → 198 Hz, zero gaps, verified under motion.
  3. ~~Morning wall session / Campaign C~~ — DONE overnight 2026-07-27
     (106 points, see TL;DR). Gains exonerated twice; wall ≈ 200 ms
     stands. Analysis tools in `analysis/` (`why_no_catch.py` diagnosed
     the swing-up regression; `analyze_wall.py`, `catch_offset.py` for
     distributions; trials-log filenames hardcoded at the bottoms).
  3.5. **BLOCKING EVERYTHING (2026-07-27 midday): replace/repair the
     right limit switch** — trigger point wanders ±400 steps between
     gentle touches (see the slip-chase bug-table row). Until fixed,
     homing, fences, cartCenter, and slip numbers are all unreliable.
     After the fix: `python diagnose_drift.py` part 1 must show two
     touches within ±60 before anything else runs. Also from that
     session: genuine swing back-drive loss is ~1168 steps / 20 s of
     full-power pumping even at 1.5 A (Vref now 2.12 V) — frequent
     re-homing remains load-bearing; the filter probe
     (`filter_probe.py`) is still the next experiment once the switch
     is trustworthy. Supow scan on the tightened drivetrain reconfirmed
     only 16000 climbs-and-catches (12–14k: 0/12 combined).
  4. **THEN: attack the sensor path — the wall's likely mechanism is
     encoder quantization (~0.35°/count → ~70°/s raw derivative noise at
     200 Hz) forcing OMEGA_LPF 0.75 ≈ 15 ms of lag (tau_fall is only
     182 ms).** Two-step plan:
     a. No-firmware probe (supervised, ~30 min): fixed gains, sweep
        `set olpf` 0.5 / 0.6 / 0.75 (and alpf 0.4/0.6) × ~6 trials each.
        If lower lag beats the noise cost anywhere, latency is confirmed
        as the binding constraint.
     b. Firmware T3 candidate (design with Josh first): replace
        median-of-5 + double LPF with a proper 200 Hz state estimator
        (complementary or steady-state Kalman on theta/omega, using
        commanded cart accel as model input). This is the biggest
        remaining software lever; hardware lever is a better encoder.
  5. Damp mode is duty-affected by T2 exactly like swing-up (same
     per-tick pump, inverse sign). It worked all night (290 trials!)
     but "gave up after 3 attempts" regularly; if damping looks harsh
     or weak, revisit dapow — but note the supow lesson: verify the
     mechanism before scaling by ratios.
  6. Vref/motor-current increase — the record −1552-step back-drive slip
     strengthens the case (swing-up issue, not balance: tau_v showed
     steady speeds are reached exactly). Josh's call, thermal check
     required, before the next overnight.
  7. §8 status (read-only check, night of 2026-07-26): **USB selective
     suspend ENABLED on AC and DC — must be disabled before further
     unattended runs** (Power Options, or Josh approves a powercfg
     command). AC sleep timeout 0 ✓; DC sleep 3 min → keep the laptop
     plugged in. Note: the overnight run held the system awake via
     SetThreadExecutionState (process-scoped, no settings changed) and
     survived 8 h with zero disconnects despite the suspend setting.
  8. overnight.py is now a proven pattern (staged verification →
     time-budgeted campaign → confirmation → safe end state + report).
     Reuse it for future nights; it caught three real setup traps in one
     night (dead swing regime, disabled driver, Optuna re-seed repeats —
     all in the bug table).
- Campaign methodology notes: retry-until-caught + median-of-3 worked
  well; gentle catch=60 tripled upright times vs hot catches (206–267 ms
  vs 87 ms median) and is now the trial default.
- Decide with Josh before overnight work: raise TMC2209 Vref (~1.2 A →
  toward 1.7 A rated) to fight swing-up back-driving slip; re-check driver
  temperature after 30 min continuous (§8 item).
- Catch quality: all baseline catches happen at the edge of the 200°/s
  gate and immediately fall. `catch` (and `supow`) are the first knobs the
  Phase 4 swing-reliability campaign should search — likely large wins.
- (superseded notes for the Phase 2 build follow)
- Phase 2 rules used in the build, bench-proven: confirm
  every mode transition before judging (stale-frame trap, 4 incidents);
  drain-then-verify newest frame for `set` round-trips; one locked serial
  write path shared with the heartbeat thread; check `homed` before
  `c swing`; never send motion commands during homing; re-home after any
  limit event; nudge the cart before swing-up only if needed (retracted —
  swing-up starts fine from a still hang); cross-homing track-length check
  with ±100 step tolerance; treat `slip` > ~100 as a stall signal.
- ~~Investigate the ~140–160 Hz effective control tick~~ — RESOLVED
  2026-07-26 (measured via `vstep 0`): the scheduler is fine (median dt
  exactly 5.00 ms); the loss is 36 ms of blocking serial TX per 10 Hz
  telemetry frame. See TL;DR and ordered plan item 2. (The earlier
  `lastControlUs = now` drift theory was a minor secondary effect at
  most — dt between normal ticks is clean.)
- ~~scikit-optimize~~ — RESOLVED: installs but its scikit-learn DLLs are
  blocked by Windows Application Control on this machine (`DLL load
  failed... An Application Control policy has blocked this file`).
  **Optuna 4.9 TPESampler adopted instead** (pure Python, smoke-tested,
  handles noisy objectives; sqlite storage gives resumable studies).
  `phase4_swing.py` / `tuner/campaign.py` are the pattern for Campaign B.
- ~~Serial TX blocking question~~ — resolved during 1c: the CH343 UART
  bridge drains TX regardless of the host; watchdog demonstrably fires
  with a dead laptop (see Phase 1c notes).

## File manifest

| File | Purpose |
|---|---|
| `phase0.py` | Phase 0 entry point |
| `tau_v.py` | Velocity step-response + tick-timing measurement (fw T1 vstep hook). `--tick-only` = no motion; `--go` = moves the cart |
| `analysis/` | Offline log analysis: `analyze_wall.py` (caught-LQR upright_ms distributions), `catch_offset.py` (catch state → balance outcome pairing), `why_no_catch.py` (swing-episode / near-top-omega diagnosis) |
| `overnight.py` | Staged autonomous overnight driver: swing verification → gate ladder → time-budgeted balance campaign with thermal cooldowns → confirmation → safe end state + markdown report. Proven 2026-07-27 (8 h, 0 rig errors) |
| `bench.py` | Human-supervised bench-test driver (home/jog/backstop/swing steps with telemetry judging; the `wait_mode` pattern lives here) |
| `build/pendulum_v3_serial/` | Clean single-.ino sketch folder for arduino-cli compile/flash |
| `firmware_backups/` | Pre-change firmware, one per phase |
| `tuner/config.py` | All laptop-side settings |
| `tuner/transport.py` | Serial transport (reader thread, reconnect, read-only) |
| `tuner/protocol.py` | Line parser |
| `README.md` | Install / run / read-the-log guide |
| `logs/*.jsonl` | Per-run append-only logs |
| `pendulum_v3_serial.ino` | Current firmware (untouched) |
| `pendulum_working_swing.ino` | Pre-strip reference (soft limits, old supervisor) |
| `lqr_gains.py` | LQR gain calculator (untouched) |
| `AUTOTUNER_HANDOFF.md` | Build spec |
| `pendulum_handoff_full.md` | Original project handoff |
