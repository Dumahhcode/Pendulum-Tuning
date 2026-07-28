# Pendulum Autotuner — Technical Handoff

**Audience:** the AI agent (Claude Code) building this program, working alongside Josh on his Windows laptop with the physical rig attached.

**Companion document:** `pendulum_handoff_full.md` — the existing project handoff covering hardware, wiring, firmware architecture, and project history. **Read it before this one.** This document does not repeat it. Section references like "§8" refer to that document.

---

## 0. What is being built

A laptop-side program that autonomously tunes the balance controller of a physical inverted pendulum, unattended, overnight.

The operator runs one command, walks away, and returns to a set of tuned gains plus a log of every trial. The program must handle — without human intervention — swing-up, catch, balance, failure, recentering, re-homing, stalls, and runaway aborts.

**This is not a program that reasons its way out of novel problems.** Every failure mode it will encounter is already known and documented (§7, §8). The autonomy comes from enumerating those failures ahead of time and writing an explicit response to each, then wrapping the whole thing in an optimizer. The intelligence is in the search, not in improvised recovery.

### The division of authority — the single most important design rule

```
ESP32 (real-time layer)          Laptop (supervisory layer)
─────────────────────────        ──────────────────────────
encoder read @ 200 Hz            reads telemetry @ 10 Hz
control law @ 200 Hz             sets gains between trials
step generation (hardware)       decides what to try next
limit switch enforcement         scores completed trials
angle / spin / stall aborts      logs everything
ALWAYS CAN STOP                  CAN ONLY SUGGEST
```

The laptop is never in the safety path. It cannot be — USB serial at 10 Hz with OS scheduling jitter is not a control loop. Every abort lives in firmware. If the laptop crashes, unplugs, or hangs, the rig must fail safe on its own.

**Corollary:** the optimizer will deliberately try gain sets that fail. That is its job. The firmware safety layer is therefore load-bearing in a way it has never been before — it is about to be exercised hundreds of times a night with no one watching.

---

## 1. Current state — what exists

| File | Status |
|---|---|
| `pendulum_v3_serial.ino` | Current firmware. FastAccelStepper, PID + LQR, serial control. **No soft limits, no auto supervisor** (stripped per §8) |
| `pendulum_working_swing.ino` | Pre-strip backup. **Has soft limits and the `serviceAuto()` supervisor** — mine this for code to restore |
| `pendulum_ui_serial.html` | Browser UI over Web Serial |
| `lqr_gains.py` | Computes LQR gains from physical parameters. Verified working; output matches deployed gains |

### Known-good baseline gains (§9, confirmed by re-running `lqr_gains.py`)

```
lqrKtheta = 1634.66     lqrKomega = 300.31
lqrKx     = 0.0707      lqrKxdot  = 2.031
Kp = 100   Ki = 0   Kd = 10   velScale = 100
swingUpPower = 16000    swingSign = -1.0
```

These are the fallback. The optimizer must always be able to return here.

### The live problem this project must not inherit

Swing-up currently drives the cart into the physical hard stops. Diagnosed: `controlSwingUp()` is **byte-identical** between the current and pre-strip firmware — the swing-up logic did not change. What changed is that **soft limits were removed**, and they were the thing keeping swing-up inside the track. See §3.2.

---

## 2. Serial protocol — verified against firmware source

**Port:** USB CDC, **115200 baud**, newline-terminated ASCII, 8N1.
**Only one program may hold the port.** Close the Arduino Serial Monitor and the browser UI before connecting.
On Windows this is typically `COM3`, but do not hardcode it — enumerate and let it be configured.

### 2.1 Telemetry — ESP32 → laptop

Emitted every **100 ms (10 Hz)** as a single line prefixed with `S`, followed by JSON:

```
S{"theta":1.23,"omega":-4.5,"cart":1200, ... }
```

Strip the leading `S`, parse the rest as JSON. **Lines not starting with `S` are free-text diagnostics** (see §2.3) and must be captured, not discarded.

| Key | Type | Units | Meaning |
|---|---|---|---|
| `theta` | float | deg | Angle from upright. 0 = upright, ±180 = hanging. Continuous (no ±180 wrap) |
| `omega` | float | deg/s | Angular velocity, low-passed |
| `cart` | int | steps | Cart position, absolute step count |
| `cartmm` | float | mm | Same, converted (20 steps/mm) |
| `spd` | float | steps/s | **Commanded** speed, absolute value — see warning below |
| `spdmm` | float | mm/s | Same, converted |
| `cmin` | int | steps | `limLeftPos` — left switch position, set at homing |
| `cmax` | int | steps | `limRightPos` — right switch position, set at homing |
| `cctr` | int | steps | `cartCenter` — midpoint, set at homing |
| `kp` `ki` `kd` `vs` | float | — | PID gains + velScale (echoed back) |
| `alpf` `olpf` `spike` | float | — | Filter settings (echoed back) |
| `maxspd` | float | steps/s | `userMaxSpeed` ceiling |
| `stall` | float | steps/s | `stallThreshold` — **display only, see §3.4** |
| `catch` | float | deg/s | `catchOmega` handoff gate |
| `uselqr` | bool | — | Swing-up hands off to LQR (true) or PID (false) |
| `lqth` `lqom` `lqx` `lqxd` | float | — | LQR gains (echoed back) |
| `supow` | float | steps/s | `swingUpPower` |
| `swsign` | float | ±1 | Swing-up energy direction |
| `enabled` | bool | — | Motor driver enabled |
| `homed` | bool | — | Homing calibration valid |
| `limL` `limR` | bool | — | Limit switch pressed (true = pressed) |
| `mode` | string | — | One of: `Idle` `Jog` `Move` `Homing` `Swing-up` `Balance` `LQR` `E-STOP` |

> ⚠️ **`spd` is commanded velocity, not measured.** `fasSpeed()` returns the tracked `fasCmdVel` variable. It reflects what the firmware asked for, not what the motor did. **Stall detection must therefore compare commanded `spd` against the derivative of `cart`, never against `spd` alone.** During position moves (jog/move) `fasCmdVel` is 0 even while the cart is moving — this already caused a real bug (§7).

> ⚠️ **Gains are echoed in telemetry.** This is the round-trip verification path: after sending `set lqth 1500`, confirm the next frame reports `"lqth":1500.0`. The firmware does not acknowledge `set` commands. **Every gain write must be verified this way before a trial starts.** A silently dropped byte otherwise means you score a trial against the wrong gains — which poisons the optimizer with data it cannot distinguish from noise.

### 2.2 Commands — laptop → ESP32

**Mode verbs:** `c <verb>`

| Command | Effect | Notes |
|---|---|---|
| `c home` | Full re-home sequence | Always re-homes; sets `homed=false` first |
| `c center` | Move to `cartCenter` | Requires `homed` |
| `c swing` | Start swing-up | Silently does nothing if `!homed` |
| `c balance` | Start PID balance, resets integral | |
| `c lqr` | Start LQR balance | |
| `c uselqr` | **Toggle** LQR handoff | Not a set — read `uselqr` to confirm state |
| `c idle` | Stop, go idle | Hard-stops the stepper |
| `c enable` / `c disable` | Motor driver enable | |
| `c estop` | Emergency stop | Disables driver, mode → E-STOP |
| `c reset` | `ESP.restart()` | 100 ms delay then reboot |
| `c zero` | Zero encoder at current position (30 samples) | Blocks ~240 ms |
| `c zerohanging` | Zero from hanging (adds 180°) | Blocks ~240 ms |
| `c flipswing` | **Toggle** `swingSign` | |
| `c zerocart` | Set current position as step 0 | |
| `c flipdir` | Toggle direction, clears `homed` | Requires re-home |

**Parameter sets:** `set <key> <value>`

| Key | Range (enforced by firmware) | Meaning |
|---|---|---|
| `kp` `ki` `kd` `vs` | **UNBOUNDED** ⚠️ | PID gains + velScale |
| `lqth` | 0 – 20000 | LQR angle gain |
| `lqom` | 0 – 5000 | LQR omega gain |
| `lqx` | 0 – 5 | LQR cart position gain |
| `lqxd` | 0 – 20 | LQR cart velocity gain |
| `supow` | 500 – 40000 | Swing-up power |
| `catch` | 30 – 800 | Handoff omega gate |
| `maxspd` | 500 – 40000 | Speed ceiling |
| `stall` | 500 – 40000 | Stall threshold (display only) |
| `alpf` `olpf` | 0 – 0.95 | Angle / omega low-pass |
| `spike` | 5 – 180 | Spike guard, deg |

> ⚠️ **`kp` `ki` `kd` `vs` have no firmware-side clamp.** `set kp 1e9` is accepted. The optimizer must enforce its own bounds on these. Do not rely on the firmware to catch them.

> ⚠️ **LQR gains are clamped non-negative.** The sign convention lives in the firmware's `velSteps = -( ... )`. The optimizer must search only non-negative values for `lqth`/`lqom`/`lqx`/`lqxd`.

**Motion verbs:** `jog <±1|0>` · `step <n>` (relative) · `move <n>` (absolute) · `speed <5-500>` mm/s · `ms <200-51200>` microstep

### 2.3 Free-text diagnostics — ESP32 → laptop

Non-`S` lines. Currently emitted:

```
ABORT: runaway spin detected in balance.
ABORT: runaway spin detected in LQR.
HOMING FAULT: hit right switch while hunting left.
Try 'Flip direction' in the UI, then re-home.
HOMING FAULT: no switch found in max travel. Check wiring.
HOMING FAULT: left switch triggered during right hunt.
HOMING FAULT: no right switch found.
```

Capture all of these into the trial log. They are the only signal for several failure modes.

---

## 3. Firmware gaps that must be closed before autonomy is possible

**This is Phase 1 and it is not optional.** Each item below is a reason the laptop currently cannot run unattended. Work them **one at a time**, verifying each on hardware before starting the next — this is the explicit lesson of §8, and it matters more here, not less, because the finished system runs with nobody watching.

### 3.1 There is no machine-readable reason for why a trial ended ← **highest priority**

Four distinct outcomes are currently indistinguishable from telemetry. All of them present as `mode` transitioning to `"Idle"`:

| Cause | Serial output | Detectable? |
|---|---|---|
| Angle abort (`\|theta\| > 45°`) | **nothing** | ✗ silent |
| Spin abort (`\|omega\| > 900°/s`) | free text | partially |
| Limit switch hit while moving into it | **nothing** | ✗ silent |
| `MOVE_TO` completed normally | **nothing** | ✗ silent |

At 10 Hz telemetry, a balance attempt that fails after 300 ms produces **three data points**. Reconstructing the cause after the fact from that is guesswork, and guessed labels feed the optimizer garbage.

**Required change:** emit a structured event line at every mode exit and on every abort. Suggested format — a distinct prefix so the parser never confuses it with telemetry:

```
E{"ev":"abort","reason":"angle","theta":47.2,"omega":310.5,"cart":1840,"ms":1523}
E{"ev":"abort","reason":"spin","theta":12.1,"omega":934.0,"cart":900,"ms":880}
E{"ev":"abort","reason":"limit","which":"R","cart":4120,"ms":2210}
E{"ev":"abort","reason":"stall","cmdvel":14000,"cart":3300,"ms":640}
E{"ev":"catch","theta":3.1,"omega":88.0,"ms":7420}
E{"ev":"home","result":"ok","cmin":0,"cmax":4800,"cctr":2400}
E{"ev":"home","result":"fault","detail":"wrong switch"}
```

`ms` = `millis()` at the event, for correlating against the telemetry stream.

**Strongly recommended alongside it — firmware-side episode summary.** Rather than have the laptop reconstruct trial quality from a lossy 10 Hz stream, have the firmware accumulate the metrics at the full 200 Hz control rate and report them once when the episode ends:

```
E{"ev":"episode","id":47,"outcome":"abort_angle","upright_ms":3820,
  "peak_theta":47.2,"sum_abs_theta":18422.5,"n":764,
  "peak_cart_dev":1650,"caught":true,"swing_ms":6200}
```

This is far more robust than laptop-side reconstruction and costs almost nothing in firmware — a handful of accumulators updated in the control switch, reset on mode entry, printed on exit. **Design the scoring function (§5) around these fields.**

Add an **episode ID counter** (monotonic, incremented on each mode entry, included in both `S{}` and `E{}` lines) so every telemetry sample can be attributed to the trial it belongs to. Without it, samples that straddle a trial boundary get misattributed.

### 3.2 Soft limits are absent — this is why swing-up hits the hard stops

Restore from `pendulum_working_swing.ino`. Three sites:

**Globals** (~line 86):
```cpp
bool  softLimitsOn = true;
long  softMargin   = 600;    // steps inside each switch
long  softMin      = 0;      // computed at homing
long  softMax      = 0;
```
> The original comment says "~15mm at 40 steps/mm". That is the **stale 40 steps/mm figure §1 warns about.** At the real 20 steps/mm, 600 steps = **30 mm**. Value is probably fine; fix the comment.

**Inside `blockedDir()`** — this is the important one:
```cpp
if (softLimitsOn && homed && softMax > softMin) {
    long p = fasPos();
    if (dir > 0 && p >= softMax) return true;
    if (dir < 0 && p <= softMin) return true;
}
```
Because `blockedDir()` is called from `commandSpeed()`, this **zeroes the commanded velocity without killing the mode** — balance and swing-up keep controlling while pinned at the soft edge, rather than aborting. That behavior is deliberate and is what makes swing-up survivable.

**Inside `serviceHoming()`**, in the `H_GO_RIGHT` success branch:
```cpp
softMin = limLeftPos  + softMargin;
softMax = limRightPos - softMargin;
```

Also restore the `MOVE_TO` soft-limit guard in `checkLimits()` (see the working file), which stops position moves before they reach the switches.

**Expose `softMargin` and `softLimitsOn` over serial** (`set softmargin <n>`, `c softlim` toggle) so the tuner can widen the usable track if needed. Echo both in telemetry.

**Verification before moving on:** home, then jog deliberately toward each end. The cart must stop short of both switches. Then run swing-up and confirm it no longer reaches the hard stops. Only then proceed.

### 3.3 There is no laptop-heartbeat watchdog

If the laptop program crashes, the USB cable is knocked out, or Windows decides to sleep, the rig currently keeps doing whatever it was last told to do — indefinitely, with nobody watching.

**Required for unattended operation.** Add:
- Command `c hb` (or `hb`) — resets a timestamp
- In `loop()`: if `autonomyArmed && millis() - lastHeartbeatMs > HEARTBEAT_TIMEOUT_MS` → `goIdle()` and emit `E{"ev":"watchdog"}`
- `HEARTBEAT_TIMEOUT_MS = 1000` is reasonable against a laptop sending at 5 Hz
- Arm/disarm via `c arm` / `c disarm` so manual UI use is unaffected

The laptop sends a heartbeat on a fixed timer independent of whatever else it is doing. **Do not** piggyback the heartbeat onto the trial logic — the whole point is that it keeps ticking when the trial logic is wedged.

### 3.4 Stall detection does not exist

`stallThreshold` is declared, echoed in telemetry, settable — **and never read by any logic.** It is purely a UI display threshold. There is currently no stall detection of any kind.

StallGuard on the TMC2209 would be the proper answer but requires UART wiring not yet done (§11, medium-term). **Implement behavioural detection instead:**

```
if (|commanded velocity| > STALL_MIN_VEL)
   and (|Δ position| over STALL_WINDOW_MS < STALL_MIN_STEPS)
       → stalled
```

Suggested starting values: `STALL_MIN_VEL = 2000` steps/s, `STALL_WINDOW_MS = 150`, `STALL_MIN_STEPS = 50`. Tune on hardware — deliberately stall the motor by holding the belt and confirm detection fires.

On detection: `hardStopStepper()`, `goIdle()`, emit `E{"ev":"abort","reason":"stall",...}`.

**Note the interaction with soft limits:** when the cart is pinned at a soft limit, `blockedDir()` zeroes the velocity, so commanded velocity is 0 and the stall detector correctly does not fire. Verify this — a stall detector that false-fires at every soft-limit contact will abort every trial.

### 3.5 Do NOT restore the auto supervisor into firmware

`pendulum_working_swing.ino` contains `serviceAuto()` and the `AutoPhase` state machine. **Read it as the reference design — it is well built — but the supervisor now lives on the laptop.** Two supervisors fighting over `mode` is exactly the class of failure §8 is about.

Likewise **do not restore cart-position centering into the balance loop.** LQR already includes cart position by construction (§8). Adding the old bolt-on bias back would reintroduce the positive-feedback path that caused the helicopter incident.

---

## 4. Laptop program architecture

Layered, each independently testable. §14: validate subsystems independently before integrating.

```
┌─ CLI / config ──────────────────────────────────┐
│  start · resume · dry-run · replay · report      │
├─ Optimizer ─────────────────────────────────────┤
│  proposes gain vectors, consumes scores          │
├─ Campaign manager ──────────────────────────────┤
│  budget, scheduling, re-home cadence, cooldown   │
├─ Trial runner (state machine) ──────────────────┤
│  one trial: set gains → verify → swing → catch   │
│  → balance → outcome → recenter → settle         │
├─ Scorer ────────────────────────────────────────┤
│  episode record → scalar score                   │
├─ Safety monitor (independent thread) ───────────┤
│  heartbeat TX · watchdogs · abort conditions     │
├─ Protocol ──────────────────────────────────────┤
│  S{} / E{} parse · command TX · round-trip verify │
├─ Transport ─────────────────────────────────────┤
│  pyserial, reader thread, line framing, reconnect │
└─ Persistence ───────────────────────────────────┘
   append-only JSONL trial log + resumable state
```

**Language:** Python 3. **Dependencies:** `pyserial`, `numpy`, `scikit-optimize` (already have numpy/scipy installed). Keep it to that — this must still run in a year.

### Design requirements

**Transport must survive a USB dropout.** ESP32-S3 USB CDC re-enumerates on reset. Detect disconnect, attempt reconnect on a backoff, and on success **re-verify all gains and re-home** before resuming — never assume state survived.

**Append-only JSONL log, flushed every trial.** One object per trial: gains, outcome, all episode metrics, score, timestamps, firmware event lines, and the raw telemetry frames for that trial. This is the entire scientific record of the run; if the program dies at trial 400, the first 399 must be intact and the campaign resumable.

**Everything configurable in one file** (YAML or a Python dict at the top). Bounds, budgets, timeouts, scoring weights, re-home cadence. Josh will change these; he should not have to read the code to do it.

**The safety monitor runs on its own thread** and is the only thing that must never block. It sends heartbeats and enforces laptop-side watchdogs (§8 below).

---

## 5. Scoring design

**This determines what the optimizer converges to. Get it wrong and it will faithfully optimize the wrong thing.**

Score one trial from the firmware's episode summary (§3.1). A workable starting form:

```python
if not caught:
    score = -1000 + swing_progress_bonus   # never reached upright
else:
    score = (
        + W_TIME    * min(upright_ms, CAP_MS) / CAP_MS
        - W_ANGLE   * (sum_abs_theta / n) / 45.0      # mean |theta|, normalized
        - W_CART    * peak_cart_dev / usable_half_track
        - W_ABORT   * abort_penalty[outcome]
    )
```

**Points that matter:**

- **Cap `upright_ms`.** Without a cap the optimizer only ever cares about survival time, and a trial that balances for 10 minutes blocks the whole campaign. Cap at something like 20–30 s and end the trial there, scored as a success.
- **Separate "did not catch" from "caught then fell."** These are different failures with different causes (swing-up/handoff vs. balance gains). Collapsing them into one number makes the landscape much harder to search.
- **Include cart excursion.** Otherwise the optimizer finds gains that balance beautifully while walking the cart into the soft limit every time.
- **Never-caught trials carry no balance information.** Do not let them dominate the search. A partial-credit term (peak height reached during swing-up) gives the optimizer *some* gradient, but if most trials never catch, the problem is swing-up tuning, not balance gains — fix that first.

### Repeatability must be measured before optimizing — Phase 3, do not skip

Run the **same** gains 15–20 times and compute the score distribution. This tells you the noise floor.

**If the run-to-run standard deviation is comparable to the score differences between gain sets, the optimizer is chasing noise and no amount of trials will help.** Mitigations, in order of preference: average N repeats per gain set (costs wall-clock linearly), tighten the initial conditions (consistent catch state), or reduce the search space.

This measurement also gives you the honest answer to "how many trials do I need," which otherwise is a guess.

---

## 6. Optimizer design

**Use Bayesian optimization** (`skopt.Optimizer` with `gp_minimize`-style ask/tell). Reasons: it handles coupling between gains, tolerates noisy objectives, and converges in tens-to-hundreds of trials rather than thousands. Grid search over four dimensions is hopeless at ~30 s/trial; random search wastes most of the budget.

**Search space** — start with LQR, four dimensions, bounded well inside the firmware clamps and anchored around the known-good values:

| Gain | Baseline | Suggested search range |
|---|---|---|
| `lqth` | 1634.66 | 800 – 3000 |
| `lqom` | 300.31 | 100 – 700 |
| `lqx` | 0.0707 | 0.0 – 1.0 |
| `lqxd` | 2.031 | 0.5 – 6.0 |

Seed the optimizer with the baseline point and its known score so it starts from something that works rather than exploring blind.

**Ordering:** tune swing-up reliability *first* (a separate, cheaper campaign over `supow` and `catch`, scored purely on catch rate) before tuning balance. If swing-up only catches 30% of the time, 70% of every balance trial is wasted wall-clock.

**Hard requirement — always be able to fall back.** Keep the best-known-good gain set in memory and on disk. If N consecutive trials fail catastrophically, restore it, re-home, and re-verify the rig still works before continuing. If it does not, stop the campaign and report. That check distinguishes "the optimizer wandered somewhere bad" from "something broke mechanically," which otherwise look identical.

---

## 7. Phased build plan — with hardware verification gates

Each phase ends at a state that is verified working before the next begins. §14, and the explicit lesson of §8.

| Phase | Deliverable | Gate before proceeding |
|---|---|---|
| **0** | **Read-only telemetry logger.** Connect, parse `S{}`, log to JSONL, print a live summary. **Sends nothing.** | Runs 10 min with no parse errors. Values move sensibly when the pendulum is moved by hand |
| **1a** | Firmware: structured `E{}` events + episode summary + episode ID | Trigger each abort by hand (push past 45°, spin it, drive into a switch). Every one emits a correct, distinct event |
| **1b** | Firmware: soft limits restored | Jog to both ends — cart stops short of both switches. Swing-up no longer reaches hard stops |
| **1c** | Firmware: heartbeat watchdog | Arm, then kill the laptop program mid-motion. Rig goes idle within 1 s |
| **1d** | Firmware: stall detection | Hold the belt to force a stall — detected. Confirm it does **not** false-fire at soft limits |
| **2** | Trial runner, fixed gains, one trial at a time, human watching | 10 consecutive trials, correct outcome classification on every one |
| **3** | **Repeatability characterization** | Same gains ×20. Report the score distribution. Decide repeats-per-point from it |
| **4** | Optimizer, 2 dimensions (`lqth`, `lqom`), supervised, ~30 trials | Score improves over baseline, or is honestly reported as not improving |
| **5** | Full 4-D campaign, unattended, overnight | §8 checklist fully satisfied first |

**Phases 1a–1d each require a flash and a hardware test.** Claude Code cannot perform these — it can write the firmware and tell Josh exactly what to verify, but Josh flashes via Arduino IDE and watches the rig. Structure the work so those handoff points are explicit and the verification steps are written out as a checklist.

---

## 8. Unattended-operation checklist

**Every item must be verified before the first overnight run.** Not asserted — verified, by deliberately causing the condition.

- [ ] Soft limits stop the cart before the switches, from both directions
- [ ] Limit switches still hard-stop if soft limits are somehow passed
- [ ] Angle abort fires at 45° and emits a labelled event
- [ ] Spin abort fires at 900°/s and emits a labelled event
- [ ] Stall detection fires on a forced stall; does not false-fire at soft limits
- [ ] Heartbeat watchdog idles the rig within 1 s of the laptop stopping
- [ ] USB dropout → reconnect → re-home → resume works end to end
- [ ] Every gain write is round-trip verified; a rejected write aborts the trial
- [ ] Trial log is flushed to disk every trial and survives a hard kill
- [ ] Campaign resumes correctly from a partial log
- [ ] Consecutive-failure detector restores baseline gains and re-verifies
- [ ] Motor temperature checked by hand after a 30-min continuous run
- [ ] Windows sleep/hibernate **disabled**; USB selective suspend **disabled**
- [ ] Bench PSU current limit set (~2 A) as a final physical backstop
- [ ] The rig is physically clear — nothing within the cart's full travel

**Windows specifics worth being explicit about:** USB selective suspend will silently kill the serial port mid-run. Disable it in Power Options. Also disable "Allow the computer to turn off this device to save power" on the USB controller in Device Manager.

---

## 9. Failure mode → response table

| Detected by | Condition | Laptop response |
|---|---|---|
| `E{}` event | `reason: angle` | Score trial as failed-balance. Recenter → settle → next |
| `E{}` event | `reason: spin` | Score as runaway (heavier penalty). Recenter → settle → next |
| `E{}` event | `reason: limit` | Score as excursion failure. **Re-home** (position count suspect) → next |
| `E{}` event | `reason: stall` | Score as failed. Re-home. If ≥3 stalls in 10 trials, **stop campaign** — likely mechanical or thermal |
| `E{}` event | `result: fault` on home | **Stop campaign.** Homing faults mean wiring/direction problems a program cannot fix |
| Telemetry | `homed == false` unexpectedly | Re-home before any further trial |
| Telemetry | No frame for > 2 s | Treat as disconnect. Reconnect, re-verify, re-home |
| Round-trip | Gain readback ≠ commanded | Retry once, then abort trial and log. Never run a trial on unverified gains |
| Laptop timer | Trial exceeds `MAX_TRIAL_MS` | `c idle`, score as timeout, recenter, continue |
| Laptop counter | N consecutive total failures | Restore baseline gains, re-home, run a verification trial. Fail → stop campaign |
| Laptop timer | Cumulative runtime > cooldown interval | Pause, `c disable`, wait, `c enable`, resume |

**Periodic re-homing:** do not try to detect belt slip. Re-home unconditionally every N trials (start with N = 20) and after every limit hit or stall. It costs a few seconds and removes an entire class of silent drift.

**Thermal management:** the TMC2209 runs at ~1.2 A RMS and swing-up is close to continuous duty. Hours of unattended operation is a load the rig has never seen. Build in a cooldown — e.g. 5 minutes idle with the driver disabled every 45 minutes of activity — and make it configurable.

---

## 10. Practical budget

Per trial: swing-up 5–15 s + balance 0–30 s (capped) + recenter ~2 s + settle ~1 s ≈ **20–50 s**.
With cooldowns, roughly **80–150 trials/hour**. An 8-hour overnight run is **600–1200 trials** — comfortably enough for 4-D Bayesian optimization, *provided* the noise floor from Phase 3 is acceptable.

---

## 11. What Claude Code must deliver

1. **Working code**, phase by phase, with the gates in §7 respected.
2. **Firmware modifications** as complete file replacements (§14 — Josh prefers full files over diffs), one change at a time, each with a written hardware verification checklist Josh can follow.
3. **A `README.md`** covering install, config, run, resume, and how to read the log — written for someone who is not a Python programmer.
4. **A return handoff document** (see below).

### The return handoff — required

At the end, produce `AUTOTUNER_HANDOFF_RETURN.md` in the same spirit as `pendulum_handoff_full.md`. It must contain:

- **TL;DR** — what works, what is untested, immediate next step
- **Architecture as built**, and **where it diverged from this spec and why** — the divergences are the most valuable part; a spec written without the hardware in front of it will be wrong in places, and knowing *which* places is what a future session needs
- **Every firmware change made**, with the reasoning
- **The final serial protocol**, if it drifted from §2
- **The scoring function as implemented**, with the weights and the reasoning behind each
- **Phase 3 repeatability results** — the actual measured noise floor
- **Every bug encountered and its root cause**, in the style of §7. This is the highest-value section of the existing handoff and the reason the project is resumable at all
- **Anything tried that did not work**, and why. Negative results save the next session hours
- **Open items / next steps**
- **File manifest**

Write it for a reader who has the hardware but no memory of this conversation.

---

## 12. Non-negotiables

1. **The ESP32 keeps final authority.** Every safety abort stays in firmware. The laptop never bypasses, disables, or works around one.
2. **One change at a time, verified on hardware.** This is the §8 lesson and the reason the project survived the helicopter incident. It applies with more force to a system that runs unattended.
3. **Never run a trial on unverified gains.** Round-trip confirm every write.
4. **Never lose the fallback.** Baseline gains stay recoverable at all times, in memory and on disk.
5. **Log everything, append-only, flushed per trial.**
6. **Do not restore cart centering into the balance loop** (§8). LQR handles it by construction.
7. **Do not re-add the firmware auto supervisor** (§3.5). It lives on the laptop now.
8. **Ask before assuming hardware behaviour.** Josh is at the bench and can measure. A guess about the rig that goes unverified is how the helicopter happened.
