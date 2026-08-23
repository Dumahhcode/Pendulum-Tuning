# Fresh-eyes review — Pendulum-Tuning

Independent review of the repo as cloned from GitHub, by a reader who read the
three handoffs and then the code, with no memory of the sessions that wrote it.

Method: seven parallel subsystem reviewers, then one adversarial verifier per
finding whose job was to *refute* it against the actual code. 79 candidate
findings, **72 survived, 7 were refuted and dropped**. The headline items below
I then re-derived and re-verified myself, numerically, before writing them here.

---

## Part 1 — One bug probably explains the ~200 ms balance wall

The project's biggest open problem is that no LQR gain set balances past
~200 ms, "proven" twice (Campaign B, 30 trials; Campaign C, 106 points /
290 trials). The handoff concludes the wall is structural and moves suspicion to
encoder quantisation. **There is a much simpler explanation: the LQR feedback
sign is inverted, so the balance controller has never been balancing.**

### 1.1 CRITICAL — `controlLQR` applies the LQR law with the wrong sign

`pendulum_v3_serial.ino:835`

```cpp
float velSteps = -( lqrKtheta * theta + lqrKomega * omega
                  + lqrKx * xErr + lqrKxdot * xDot );
```

with all four gains constrained non-negative (`ino:1147-1150`) and deployed as
`lqth 2861.82, lqom 526.83, lqx 0.0707, lqxd 2.029`.

Running `lqr_gains.py` unmodified reproduces those exact numbers, so the model
and the deployed gains agree. But the Riccati solution it computes is

```
ARE optimal K (SI) : [-4.0993, -0.7546, -0.0707, -2.0290]      # u = -K·x
firmware effective : [+4.0993, +0.7546, +0.0707, +2.0290]      # ratio: -1.0
```

The firmware's effective gain vector is **exactly −1× the optimal one**. Feeding
the firmware's actual law back into the script's own plant model:

```
closed-loop poles, deployed sign : +17.26,  -0.023,  -5.51,  -47.6   -> UNSTABLE
closed-loop poles, correct sign  : -0.071,  -5.245 ± 0.768j,  -53.5  -> stable
```

The culprit is `lqr_gains.py:169-173`:

```python
# Sign convention: the firmware computes
#     velSteps = -(Ktheta*theta + Komega*omega + Kx*x + Kxdot*xdot)
# matching the existing PID's negated-output convention (which was fixed
# earlier on hardware). Emit magnitudes with that sign folded in.
SIGN = -1.0
```

The comment matches the two controllers on the *shape* `-( ... )`. It should have
matched them on the *effective coefficient of theta*, and there they are opposite:

| controller | code | effective law | sign of θ term |
|---|---|---|---|
| PID | `err = setpoint - theta;` `pidOutput = -(Kp*err + Ki*I - Kd*omega)` | `velSteps = +velScale·(Kp·θ + Kd·ω)` | **positive** |
| LQR | `velSteps = -(lqrKtheta*theta + ...)` | `velSteps = −lqth·θ − lqom·ω − …` | **negative** |

PID moves the cart *toward* the lean. LQR moves it *away*. They cannot both be
right, and PID's sign is the one that was fixed empirically on hardware
(`pendulum_handoff_full.md` §7: "PID drove the cart the wrong way → negate the
overall PID output").

**Three independent lines of evidence say PID is right and LQR is wrong:**

1. **The maths.** All four ARE gains are negative; `SIGN = -1.0` flips them
   positive; the firmware's single leading minus then implements `u = +K·x`
   — positive feedback.
2. **Internal contradiction.** The two firmware controllers disagree, and the
   LQR one was added later and shipped as "untested on hardware"
   (`pendulum_handoff_full.md` §0).
3. **The swing-up law independently pins the hardware's sign convention.**
   For the model's convention (`ω̇ = (g/L)·sinθ − (1/L)·a·cosθ`), energy is
   *added* when `a` opposes `ω·cosθ`. The firmware computes
   `dir = sign(ω·cosθ) · swingSign` with `swingSign = -1`, i.e. `-sign(ω·cosθ)`
   — exactly the energy-adding direction. And `swingSign = -1` was determined
   *on the rig* ("the default +1 made the cart fight the swing and remove
   energy"). So the hardware's θ/cart-direction relationship is the one
   `lqr_gains.py` assumes — which makes PID correct and LQR inverted.

**Why this fits the wall so well.** `tau_fall` is 182 ms. Campaign C's median
`upright_ms` is 202 ms. `upright_ms` counts time inside `|θ| < 12°`, the same
window as the catch gate — so it is essentially measuring "how long before the
pendulum leaves the window it was caught in". Uncontrolled, from a realistic
catch state (θ₀≈0, ω₀ 60–90 °/s), that is 125–175 ms; from a very clean catch it
reaches ~1 s, which matches the 843 ms best-ever. A gain-independent plateau at
roughly the free-fall time is the signature of a balance loop that is
contributing nothing — and no search over `lqth`/`lqom` can fix a sign.

**A 30-second bench test settles it.** Hold the rod upright by hand, press
"LQR from hold", and tilt it slightly. If the cart runs *away* from the lean, the
sign is inverted. Do this before trusting any of the wall analysis.

**Fix.** Drop the leading minus at `ino:835` (`velSteps = +( ... )`). That keeps
all four gains positive, so the firmware clamps, the Campaign B search space, and
the `AUTOTUNER_HANDOFF.md` §2.2 "LQR gains are clamped non-negative" note all
stay valid. Flipping `SIGN` in `lqr_gains.py` instead would make all four gains
negative, which the clamps at `ino:1147-1150` would silently zero.

### 1.2 HIGH — the LQR's fourth state is the controller's own previous output

`pendulum_v3_serial.ino:833` — `float xDot = fasSpeed();`

`fasSpeed()` returns `fasCmdVel` (`ino:284`), which `commandSpeed()` sets to the
slew-limited *command* (`ino:544-546`). So the `lqxd` term feeds the previous
tick's command back into this tick's command, with gain 2.029 and exactly one
tick of delay. `AUTOTUNER_HANDOFF.md` §2.1 warns about this substitution for
stall detection; nobody applied the warning to the LQR state vector.

Because the loop gain exceeds 1, the recursion is unconditionally unstable and is
bounded only by `VEL_SLEW`. Simulating the firmware's exact arithmetic:

```
S = 0 (perfectly upright, centred), start 300 steps/s:
  -609, 1235, -765, 1235, -765, 1235, -765, ...   sustained, never decays

S = 2862 steps/s (a steady 1° tilt), start 0:
  -2000, 0, -2000, 0, -2000, 0, ...               intended DC value: -945

same with lqxd = 0.9 (gain < 1):
  ..., -1517, -1496, -1515, -1498                 intended -1506  ✓ converges
```

So whenever LQR is active the velocity command carries a **±1000 steps/s,
~100 Hz square wave**, and a steady 1° tilt is delivered as a 0/−2000 chatter
instead of a smooth −945. FastAccelStepper is told to reverse roughly every
5 ms, which it cannot follow, so the delivered motion is a heavily attenuated
smear of the intended correction.

This compounds 1.1: between an inverted sign and a self-cancelling limit cycle,
the honest description of the balance loop is *"it does approximately nothing"* —
which is exactly the observed plateau.

**No-firmware test, ~10 minutes supervised:** `lqxd` is settable (clamp 0–20) and
already has an `ECHO_TOLERANCE` entry, so `set lqxd 0.5` (or `0`) works today
with no reflash. Run a handful of trials at fixed `lqth`/`lqom`. **Do this
*after* the sign test**, not before — they interact.

**Fix.** Use `stepper->getCurrentSpeedInMilliHz()/1000` for the `xDot` state
(keep `fasCmdVel` for the slew limiter's own bookkeeping), and/or re-derive the
gains in discrete time. The continuous design's velocity-loop pole sits at
`-(1+Kxd)/tau_v = -151 rad/s` — a 6.6 ms time constant against a 5 ms sample
period, which is far too fast to discretise safely regardless of the sign.

### 1.3 Neither knob was ever in the search

Dumping the Optuna studies confirms it — `lqx` and `lqxd` were never varied:

```
balance_b          trials= 11  {RUNNING:1, COMPLETE:10}   params=['lqom','lqth']
balance_c_postfix  trials=117  {COMPLETE:117}             params=['lqom','lqth']
```

So both bugs were present, identical, in all 127 scored points across both
campaigns. "Gains are exonerated" is true only of the two gains that were
searched.

---

## Part 2 — The optimizer was fed data it should not have been

### 2.1 CRITICAL — never-caught trials are scored into the balance median

`tuner/campaign.py:152-186`. `one_caught_trial()` returns the *last* attempt's
record when all 3 swing retries miss, and `evaluate_point()` medians it in
alongside real balance scores — the exact opposite of the module docstring and
the Phase 3 design ("retry swing-up until caught … and score only the balance
episodes — removing catch noise from the balance objective").

A never-caught trial scores ≈ −950 against a balance signal that lives in ±100.
**This already changed a published conclusion.** From
`logs/overnight_report_20260727_012223.md`:

```
Confirmation: {'median_score': -61.13,
               'scores':   [-61.13, -31.26, -980.44],
               'outcomes': ['abort_angle', 'abort_angle', 'swing_limit']}
```

The third sample never caught. With it in the set, the median is −61.13 and the
best point "failed confirmation". The two genuine balance samples were −61.13
and −31.26, and −31.26 essentially *reproduces* the campaign's −31.4. The
conclusion may still hold, but it is far weaker than the report states.

**Fix.** Return `None` from `one_caught_trial()` after the retry cap; require ≥2
caught trials before scoring a point; otherwise `study.tell(t, state=FAIL)`.

### 2.2 MEDIUM — `SwingCampaign` still creates a seeded sampler

`tuner/campaign.py:118` — `TPESampler(seed=7)`. This is the exact bug the
handoff records as found and fixed, but the fix only landed in
`BalanceCampaign` (`campaign.py:202`, `seed=None`, with a comment explaining
why). `SwingCampaign` is called the same way and has already produced repeated
points in `logs/optuna_swing.db`.

### 2.3 HIGH — `study.ask()` with no `tell()` on the exception path

`tuner/campaign.py:127` and `:213`. Any `RigError`/`CampaignStop` between
`ask()` and `tell()` leaves the trial `RUNNING` in sqlite forever. Both studies
already carry one (`balance_b`, `swing_a`). Worse, the baseline-anchor gate is
`if not len(study.trials)` — a single leaked `RUNNING` trial makes a fresh study
look non-empty, so **the known-good baseline point is never enqueued** and the
night runs unanchored.

---

## Part 3 — Holes that would end (or silently degrade) an unattended run

### 3.1 HIGH — the firmware watchdog is never re-armed

`pendulum_v3_serial.ino:1279-1280`:

```cpp
if (autonomyArmed && millis() - lastHeartbeatMs > HEARTBEAT_TIMEOUT_MS) {
    autonomyArmed = false;   // single-shot: no event spam, laptop re-arms
```

The firmware explicitly delegates re-arming to the laptop. The laptop never does
it: `c arm` is sent once, in `TrialRunner.session_start()` (`tuner/trial.py:44`),
and nowhere else. One USB dropout longer than 1 s — and USB selective suspend is
still enabled per the handoff's own open item 7 — fires the watchdog, disarms,
and the campaign then resumes and runs the remaining hours **with the dead-man
switch permanently off**. `armed` is in every telemetry frame, so this is cheap
to detect.

### 3.2 CRITICAL — reconnect re-verifies nothing

`tuner/rig.py:46,76,78`. `self.connected` is written in three places and **read
nowhere in the repo**. The spec's rule — "on reconnect, re-verify all gains and
re-home before resuming", which the handoff itself calls "load-bearing, not
precautionary" (divergence #3) — is not implemented. If a reconnect follows a
board reset that `boots_seen` misses, `run_trial()` repairs `homed` but never
re-writes gains, and on a rebooted board `useLQR` reverts to `false`
(`ino:88`) — so the campaign would be scoring **PID** trials and telling Optuna
they were the `lqth`/`lqom` point it asked for.

Related, same failure surface: the boot-banner fallback in `Rig._process`
(`rig.py:89-91`) is a bare `pass` under a comment promising "belt & suspenders:
banner counts even if the E line is lost". Reboot detection rests entirely on the
`E{"ev":"boot"}` line — which the transport's own `_drop_next_line`
(`transport.py:172,219`) discards after every open.

### 3.3 HIGH — the motor driver is enabled without verification, or not at all

The handoff's own lesson is "any script that can follow a safe-shutdown must
re-assert the preconditions the shutdown tore down". It was applied in exactly
one place:

- `overnight.py:153-156` (stage 0) — enables **and verifies**. Correct.
- `overnight.py:130` (after each thermal cooldown) — enables, `sleep(0.5)`,
  then homes, **without verifying**. Nine chances per night.
- `phase2.py`, `phase4_swing.py`, `phase4_balance.py`, `tau_v.py` — never enable
  at all. Run any of these the morning after an overnight (which ends with the
  driver disabled) and homing counts 50 000 phantom steps and dies with
  `no_left_switch`, i.e. a message that points at wiring.

**Fix, one place:** move enable+verify into `TrialRunner.session_start()` before
`self.home()`, and use the same pattern in `cooldown_if_due()`.

### 3.4 HIGH — position moves ignore `motorEnabled` in firmware

`pendulum_v3_serial.ino:549`. `commandSpeed()` guards on `motorEnabled`;
`commandTarget()` does not. `move`, `step`, `jog` and `c center` therefore march
the step counter with the driver off and the cart stationary — no fault, no
event, `homed` still true. This is the root cause of the documented overnight
stage-0 failure, and the recorded fix was laptop-side only. Guarding
`commandTarget()` fixes the whole class.

---

## Part 4 — What I checked and found correct

Worth recording, because several of these are things the handoff worries about:

- **Episode attribution is sound end to end.** `emitCatch()` fires *before*
  `setMode()` (`ino:1402-1403`), so the catch event carries the swing episode id;
  `setMode()` increments `epId` exactly once on that transition (`ino:686`); so
  `balance_ep_id = swing_ep + 1` (`trial.py:316`) is exactly right, and every
  lookup is id-matched and sliced from a per-trial `ev_start`.
- **The scoring formula matches the documented one term for term**, and the units
  line up: `peak_cart_dev` and `usable_half` are both steps from the same origin.
- **Every echo tolerance is correct.** I checked all 17 `ECHO_TOLERANCE` entries
  against `broadcastState()`'s printed precision. All are correctly just wider
  than half the last printed decimal.
- **No config value or search bound is outside a firmware clamp**, and every
  `suggest_int` step divides its range exactly, so no two optimizer points
  collapse onto one physical value.
- **The slip arithmetic is correct on both switches** (`ino:373-377`) — positive
  really does mean the count overran the cart.
- **The watchdog cannot fire twice and is not defeated by the vstep dump.**
- **`lqr_gains.py`'s A/B matrices, Q/R, Riccati solve and unit conversions are
  all correct**, and it reproduces the deployed gains to 6 significant figures.
  The one defect is `SIGN`.
- **`setMode()` really is a single chokepoint** — no bare `mode =` assignment
  exists outside it, so no transition can skip episode accounting.
- The two firmware copies are currently byte-identical (md5 `0d6fb9c2…`).

Seven candidate findings were **refuted** by the verification pass and are not
reported, including one of my own (that the catch handoff's `currentCmdVel = 0`
defeats the slew limiter — the swing-up command is near zero at catch time
because `effort = (1-cos θ)/2 ≈ 0.011` at 12°, so the premise was wrong by two
orders of magnitude).

---

## Part 5 — Suggested order of work

1. **Bench-test the LQR sign** (30 s, by hand). Everything else in the wall
   investigation is downstream of the answer.
2. If inverted: fix `ino:835`, re-flash, re-run a short supervised LQR session.
   Expect the wall to move a lot. If it does, Campaigns B and C need re-running
   and their conclusions retracted.
3. Then `set lqxd 0.5` / `0` sweep (no reflash needed) to size the velocity-loop
   limit cycle, before touching the encoder/filter plan.
4. Move enable+verify into `session_start()`; add watchdog re-arm; make reconnect
   set a `needs_reverify` flag that `run_trial()` consumes.
5. Fix the never-caught-in-median scoring and the `ask`/`tell` leak before the
   next campaign — otherwise the next night produces the same class of data.
6. The encoder-quantisation hypothesis in the handoff's open items is still
   plausible and worth keeping, but it should be re-tested *after* 1–3, not
   before. Right now it is being blamed for something two sign/feedback bugs
   would produce on their own.

---

## Appendix — the other 58 verified findings

Every row below was confirmed against the code by a second agent whose
instruction was to refute it. Ordered by severity.

| sev | location | finding |
|---|---|---|
| high | `diagnose_drift.py:97` | diagnose_drift.py runs the 20 s swing blind and reports a contaminated, mislabelled drift number |
| high | `pendulum_v3_serial.ino:895` | Swing-up and damp velocities are never clamped to the 20000 steps/s envelope; supow search reaches 24000 |
| medium | `README.md:113` | Two firmware copies, one reviewed and one flashed, with nothing keeping them in sync |
| medium | `bench.py:58` | bench.py's frames() discards a line on every call, and backstop's 'confirm' confirms nothing |
| medium | `filter_probe.py:95` | filter_probe.py leaves olpf at the last block's value if anything goes wrong |
| medium | `filter_probe.py:106` | filter_probe.py's headline 'med score' mixes caught and never-caught trials |
| medium | `lqr_gains.py:198` | lqr_gains.py's own sanity checks are structurally unable to catch the sign bug |
| medium | `overnight.py:216` | cooldown_if_due() and the whole gate ladder sit outside the 3-strikes RigError recovery, so one transient rig error ends the night |
| medium | `overnight.py:245` | Any early CampaignStop discards the entire night's best result - report['best'] is only assigned inside stage 4 |
| medium | `pendulum_v3_serial.ino:81` | Firmware's built-in LQR gains are the superseded tau_v=0.05 set, and its comment claims otherwise |
| medium | `pendulum_v3_serial.ino:401` | No encoder-liveness check: a dead PWM line freezes theta, and a frozen theta near upright scores a perfect trial |
| medium | `pendulum_v3_serial.ino:470` | Median-of-5 operates on wrapped 0..360 raw angles with no circular handling |
| medium | `pendulum_v3_serial.ino:1125` | `c softlim` is a blind toggle with no absolute form, and one caller can leave the fence permanently OFF |
| medium | `pendulum_v3_serial.ino:1127` | `c zerocart` moves the position origin but leaves homed=true and the soft fence at stale coordinates |
| medium | `pendulum_v3_serial.ino:1183` | Motion and mode commands are still accepted during HOMING - the documented hijack bug is unfixed in firmware |
| medium | `tau_v.py:54` | tau_v.py drives the cart with no watchdog armed and never enables the driver |
| medium | `touch_test.py:30` | touch_test.py's finally block can leave soft limits DISABLED |
| medium | `tuner/transport.py:158` | send_line() can block forever: no write_timeout is set, and it blocks while holding the single write lock |
| medium | `tuner/trial.py:38` | session_start() never asserts `c enable`, so phase2/phase4_swing/phase4_balance/tau_v home with a possibly-disabled driver |
| medium | `tuner/trial.py:75` | A fast homing fault raises RigError instead of CampaignStop, and the recovery re-homes into the fault |
| medium | `tuner/trial.py:280` | Watchdog / home-fault events that arrive between trials fall outside every events[ev_start:] window and are never scanned |
| medium | `verify_slip.py:22` | verify_slip.py's drift number cannot detect slip accumulated during the swing |
| low | `AUTOTUNER_HANDOFF_RETURN.md:400` | Return handoff's damping numbers contradict the firmware (6 vs 8 deg/s, 30 s vs 20 s timeout) |
| low | `README.md:87` | README's file table and install instructions omit files and packages that the documented workflows need |
| low | `analysis/analyze_wall.py:42` | analysis scripts hardcode input paths, glob unfiltered, and resolve relative to CWD |
| low | `overnight.py:214` | The time budget is only checked between campaign points, and a cooldown can eat 5 of the 15 reserved minutes after that check |
| low | `pendulum_ui_serial.html:62` | Duplicate DOM id `v-spd` makes the mm/s slider write into the steps/s readout |
| low | `pendulum_v3_serial.ino:157` | Dead constants and comments that contradict the code they sit on |
| low | `pendulum_v3_serial.ino:158` | `maxspd` / userMaxSpeed is advertised as the speed ceiling but bounds nothing except vstep |
| low | `pendulum_v3_serial.ino:259` | Stale-scale comment, contradicted safety-layer header, and several write-only variables |
| low | `pendulum_v3_serial.ino:446` | Spike-guard reject advances lastEncodeUs, so the next omega sample is computed with a dt that is 2x-6x too small |
| low | `pendulum_v3_serial.ino:817` | startDamp() does not reset the revolution counter, so run-off during damping goes unreported |
| low | `pendulum_v3_serial.ino:891` | Swing-up and damp are the only controllers with no speed clamp; 'set maxspd' limits nothing outside the vstep hook |
| low | `pendulum_v3_serial.ino:1097` | `c balance` / `c lqr` are accepted un-homed, running with no soft fence and a bogus LQR centering reference |
| low | `pendulum_v3_serial.ino:1109` | `c zero` / `c zerohanging` are accepted in any mode: 240 ms of blind loop() plus a discontinuous theta jump |
| low | `pendulum_v3_serial.ino:1311` | Revolution counter counts the +/-270 theta snap as a pass through vertical, so it trips at 1.5 revolutions and its reported n is not a revolution count |
| low | `pendulum_v3_serial.ino:1311` | Revolution counter double-counts: the ±270 deg theta wrap is indistinguishable from a real zero crossing |
| low | `pendulum_v3_serial.ino:1348` | peak_theta / sum_abs_theta treat theta beyond 180 as farther from upright than 180 |
| low | `pendulum_v3_serial.ino:1422` | dampCalm is a function-static that survives across damp episodes |
| low | `pendulum_v3_serial.ino:1422` | `static int dampCalm` leaks across DAMP episodes and can end the next damp after a single tick |
| low | `pendulum_v3_serial.ino:1422` | controlDamp's `dampCalm` counter is a function-static that survives across damp episodes |
| low | `phase0.py:148` | phase0's silent-board recovery reboots a demonstrably-alive board after any 3 s telemetry gap, then suppresses its own reboot warning |
| low | `tau_v.py:74` | tau_v.py reset-pulses the board repeatedly, contradicting its own comment |
| low | `tuner/campaign.py:84` | SwingCampaign probe t_catch_s is measured at return time - it includes the post-catch idle sleep and, after a fence, an entire 40 s homing cycle |
| low | `tuner/campaign.py:220` | overnight.py's run(1)-per-iteration makes every logged point read "point 1" and every progress line read "point 1/1" |
| low | `tuner/config.py:99` | RETURN doc's damping constants do not match the firmware the code times against |
| low | `tuner/config.py:123` | Optuna storage paths are CWD-relative while every other path is __file__-relative - resume silently breaks or the run crashes |
| low | `tuner/rig.py:26` | dapow is settable and echoed by the firmware but has no ECHO_TOLERANCE entry, so the documented next damping experiment will hard-fail |
| low | `tuner/rig.py:65` | pump()'s queue-drained / deadline block is dead code; max_wait is not the total bound the docstring promises |
| low | `tuner/rig.py:155` | set_verified contains a no-op key remap that documents a mapping it does not perform |
| low | `tuner/transport.py:33` | Port auto-detect filters on the Espressif VID, but this board enumerates as a CH343 (VID 0x1A86) - the documented auto-detect can never succeed |
| low | `tuner/transport.py:112` | reset_pulse leaves DTR/RTS in a state the config did not ask for and cannot flush the reader's half-line, so recovery can manufacture a parse error |
| low | `tuner/trial.py:96` | Cross-homing track-length check only compares consecutive homings, so cumulative drift is invisible |
| low | `tuner/trial.py:172` | damp() prints "gave up after 3 attempts" even when the third attempt succeeded |
| low | `tuner/trial.py:255` | A failed re-zero never advances trials_since_zero, so it retries on every subsequent trial |
| low | `tuner/trial.py:285` | run_trial() has no try/finally, so an exception during swing-up leaves the pendulum being pumped |
| low | `tuner/trial.py:311` | Swing timeout unconditionally overwrites the real episode outcome, including a catch |
| low | `tuner/trial.py:341` | big_slip is dead code - only limit aborts carry a slip field |
