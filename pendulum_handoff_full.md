# Inverted Pendulum Robot — Complete Project Handoff

> ⚠️ **CORRECTION (2026-07-26, ruler-verified):** this document's drivetrain
> description is WRONG. The transmission is a **GT2 belt (2 mm pitch) with a
> 40-tooth pulley → 80 mm/rev → 40 steps/mm** — not 32T HTD5 / 160 mm/rev /
> 20 steps/mm as stated throughout below. The §1 warning about "stale
> 40 steps/mm comments" is exactly backwards. All mm figures below are 2×
> overstated; all step-based values are fine. LQR gains were regenerated for
> the true scale. See `AUTOTUNER_HANDOFF_RETURN.md` divergence #0.

**Read this first if you are picking up this project in a new conversation.** It contains everything: hardware, wiring, firmware architecture, every bug encountered and how it was fixed, current tuning state, and next steps.

---

## 0. TL;DR — where things stand right now

A cart-on-track inverted pendulum driven by an ESP32-S3, controlled from a browser over USB serial.

**Working:** encoder + filtering, limit switches, homing, jog/move, **swing-up (tuned and good)**, balance-from-hold (decent, needs tuning), FastAccelStepper motion core at 1/16 microstepping.

**Just added, untested on hardware:** an LQR full-state balance controller alongside the existing PID, with a Python script that computes its gains from the measured physical parameters.

**Immediate next step:** flash the current firmware, re-home, and A/B test LQR against PID using the "LQR from hold" button and the "Swing-up hands off to: PID/LQR" toggle.

**Important context:** a batch of features (cart centering, soft limits, an auto-retry supervisor) was added, caused a dangerous runaway ("helicopter" — the pendulum was driven around continuously), and was **deliberately stripped back out**. Do not re-add them casually. See §8.

---

## 1. Hardware

### Controller
- **ESP32-S3 Dev Module**, two USB-C ports (this matters — see §7 gotchas)
- Arduino IDE. Board package: "esp32 by Espressif Systems" (covers S3; there is no separate S3 package)
- Serial at **115200**. If output is garbled, toggle **Tools → USB CDC On Boot** and/or try the other USB port

### Motor + driver
- **NEMA 17, model 17HS8401** — 1.8°/step (200 steps/rev), **1.7 A/phase rated**, 1.8Ω, 3.2mH, 52 N·cm
- **TMC2209** SilentStepStick (generic/unlabeled clone, standard Watterott/BTT layout)
  - Replaced an original **TB6600** (see §6 for the full migration story)
  - **1/16 microstepping** (MS1 + MS2 both to VIO)
  - Current set via onboard pot to **Vref ≈ 1.7 V** ≈ 1.2 A RMS (~70% of rated — runs cool and quiet)
  - Formula used: `Vref ≈ I_rms × 1.41` (assumes 0.11Ω sense resistors)
  - **100 µF 25V+ electrolytic across VMOT/GND** — required, protects against voltage spikes

### Transmission
- **GT5 / HTD5M belt** (FRC-style — what was on hand)
- 3D-printed **32-tooth** HTD5 pulley → **160 mm/rev**
- At 1/16 microstep: **3200 steps/rev ÷ 160 mm/rev = 20 steps/mm**
  - ⚠️ Some firmware *comments* still say "40 steps/mm" — a leftover from an earlier assumption. The runtime value `stepsPerMm = stepsPerRev / MM_PER_REV` is correct. This stale number did once leak into `lqr_gains.py` and produced 2×-too-large angle gains; it has been fixed, but be wary of the comments.

### Sensors
- **REV Through Bore Encoder**, absolute **PWM** mode
  - ⚠️ Side switch **must be on 'A'** (absolute), not 'S'
  - Uses only the **ABS connector** on the REV breakout cable; other three connectors unused
  - PWM encoding: 1 µs = 0°, 1024 µs = 360°
  - 3.3V logic — connects directly to GPIO, no level shifting
- **2× lever microswitches** as hard limits
  - Wired **COM → GND**, **NO → GPIO**, **NC unused**
  - `INPUT_PULLUP` in firmware: reads HIGH normally, **LOW = pressed**

### Power
- **Bench PSU at 12 V**, ~1.5–2 A, feeds **only** the TMC2209's VMOT
- ESP32 powered separately over **USB**
- The two domains **share ground** (through the driver's logic GND to ESP32 GND) but **never share positive rails**

### Physical parameters (measured — used by the simulator and LQR script)
| Property | Value |
|---|---|
| Cart mass | ~200 g |
| Rod | 44 g × 387 mm (uniform) |
| Tip mass | 22 g at 394 mm |
| Center of mass | ~260 mm from pivot |
| Moment of inertia (pivot) | ~0.00561 kg·m² |
| **Effective pendulum length** | **~327 mm** |
| Fall time constant | ~183 ms |

---

## 2. Pin assignments (unchanged across all versions)

| Signal | GPIO |
|---|---|
| Stepper **STEP** | 17 |
| Stepper **DIR** | 18 |
| Stepper **EN** | 21 |
| Encoder **ABS** (PWM in) | 4 |
| Limit switch **LEFT** | 12 |
| Limit switch **RIGHT** | 13 |
| Encoder VCC / GND | 3V3 / GND |

---

## 3. TMC2209 wiring (current)

The module has **8 pins per side**. Orient with **EN at top-left** and **DIR at bottom-left**.

**Left column (logic), top → bottom:**
| Pin | Connect to |
|---|---|
| ENABLE | GPIO 21 |
| MS1/AD0 | **VIO** (for 1/16) |
| MS2/AD1 | **VIO** (for 1/16) |
| SPREAD | leave open (floating = StealthChop, quiet) |
| RX | leave open |
| TX | leave open |
| STEP | GPIO 17 |
| DIR | GPIO 18 |

**Right column (power + motor), top → bottom:**
| Pin | Connect to |
|---|---|
| +VMOT | 12 V PSU **+** (and capacitor **+** leg) |
| GND | 12 V PSU **−** (and capacitor **−**/striped leg) |
| 2B | motor coil 2 |
| 2A | motor coil 2 |
| 1A | motor coil 1 |
| 1B | motor coil 1 |
| VIO | ESP32 **3V3** |
| GND | ESP32 **GND** |

**MS1/MS2/VIO can all share the same 3V3 rail** — confirmed fine, that is how it is currently wired.

### Coil mapping from the old TB6600
| TB6600 | TMC2209 |
|---|---|
| A+ | 1A |
| A− | 1B |
| B+ | 2A |
| B− | 2B |

### Microstep jumper table
| MS1 | MS2 | Microstep | stepsPerRev |
|---|---|---|---|
| GND | GND | 1/8 | 1600 |
| VIO | GND | 1/2 | 400 |
| GND | VIO | 1/4 | 800 |
| **VIO** | **VIO** | **1/16** | **3200 ← current** |

### TMC2209 safety rules (violating these destroys the chip)
1. **Never** connect/disconnect the motor while VMOT is powered
2. **Never** run with the motor disconnected
3. **Capacitor must be installed** before first power-on

---

## 4. Power-on / power-off order

**On:** USB first → verify serial boot messages, UI connects, encoder reads sane, switches read correctly → **then** 12 V PSU (motor goes stiff)

**Off:** 12 V PSU first → **then** USB

*Why:* bringing logic up alone lets you catch a wiring fault before the motor is live. Powering the motor down first avoids back-EMF through the driver as logic drops.

---

## 5. Firmware architecture

**Current file: `pendulum_v3_serial.ino`** (+ `pendulum_ui_serial.html`)

### Libraries required
- **FastAccelStepper** (Arduino Library Manager) — the motion core
- **ESP32 board package** ("esp32 by Espressif Systems")
- *(AccelStepper only needed if reverting to a pre-migration backup)*

### Control interface
No WiFi. Control is over **USB serial at 115200** using the **Web Serial API** in the browser UI.

- Browser → ESP32: text lines — `c home`, `c lqr`, `set kp 150`, `jog 1`, `step 100`, `move 1500`, `speed 200`, `ms 3200`
- ESP32 → Browser: `S{...json...}` broadcast every 100 ms
- **Chrome/Edge desktop only.** No Firefox, no Safari, no mobile.
- **Close Arduino's Serial Monitor before connecting the browser** — only one program can hold the port

### Main loop structure
```
loop():
  serialReadLoop()      // parse incoming commands
  checkLimits()         // hard limit enforcement, every iteration
  if HOMING: serviceHoming()
  // NO stepper.run() — FastAccelStepper generates steps in hardware
  @200Hz: updateAngle()
  @200Hz: control switch (LQR / BALANCE / SWING_UP / MOVE_TO)
  @10Hz:  broadcastState()
```

### Encoder pipeline (in order)
1. **ISR** captures PWM pulse width on GPIO 4 (rising→falling edge timing)
2. **Spike guard** — reject any reading jumping more than `SPIKE_GUARD` (45°) from the last accepted one; force-accepts after 5 consecutive rejects so it cannot get stuck
3. **Median-of-5** — kills residual spikes
4. **Low-pass filter** `ANGLE_LPF = 0.6` — with 0/360 wrap handling so it does not average 359 and 1 into 180
5. **Continuous theta tracking** — picks whichever ±360 wrap is nearest the previous value, so it never flips at ±180° when hanging
6. **Omega** = derivative of theta, low-passed at `OMEGA_LPF = 0.75`

### Two balance controllers

**PID (`controlPID`)** — angle only:
```
pidOutput = -(Kp*err + Ki*integral - Kd*omega)   // NOTE the negated sign
velSteps  = pidOutput * velScale
```
- Sign is negated — this was a real hardware bug fix (cart moved the wrong way)
- Uses *measured* omega, not derivative-of-error, to avoid derivative kick
- Output clamped ±100, integral clamped ±50 with anti-windup when a limit blocks

**LQR (`controlLQR`)** — full state, newly added:
```
velSteps = -(Ktheta*theta + Komega*omega + Kx*xErr + Kxdot*xdot)
```
- theta in **degrees**, omega in **deg/s**, xErr in **steps from center**, xdot in **steps/s**
- Cart position is *part of* the control law, not bolted on — gains are mutually consistent
- Gains computed by `lqr_gains.py` from measured physical parameters
- Valid near upright only (linearized) — swing-up still handles getting there

### Swing-up (`controlSwingUp`) — **tuned and working, do not change casually**
Energy pumping:
```
dir    = sign(omega * cos(theta)) * swingSign
effort = (1 - cos(theta)) / 2      // 1 when hanging, 0 at top
target = dir * swingUpPower * effort
```
- `swingSign = -1.0` — **determined empirically on hardware.** The default (+1) made the cart fight the swing and remove energy. There is a "Flip swing-up" button if it ever needs reversing again.
- Rate-limited ramp (`SWINGUP_RAMP_STEPS`) so it does not jump to full speed from rest and stall

### Handoff from swing-up to balance
```
if (|theta| < UPRIGHT_WINDOW && |omega| < catchOmega)
    mode = useLQR ? LQR : BALANCE;
```
The **omega gate is essential.** Swing-up crosses vertical moving fast; catching at high omega fails and immediately trips `BALANCE_ABORT`. Waiting for a slower pass makes the catch reliable.

### Velocity slew limiter
`commandSpeed()` rate-limits commanded velocity to `VEL_SLEW` (2000) steps/sec change per control tick. Without this the stepper gets instant velocity jumps it cannot physically follow → stall and jitter. This was a real fix for "balance jitters but jog is smooth."

### Safety aborts
| Condition | Action |
|---|---|
| \|theta\| > `BALANCE_ABORT` (45°) | hard stop, go idle |
| \|omega\| > `SPIN_ABORT_OMEGA` (900 °/s) | hard stop, go idle, print to serial |
| Limit switch pressed while moving into it | hard stop, abort mode |

The spin abort was added after the helicopter incident (§8) and is cheap insurance regardless of cause.

### Homing
1. Drive **left** at 4000 steps/sec until LIMIT_L → zero position
2. Drive **right** at 4000 steps/sec until LIMIT_R → record `limRightPos`
3. Compute `cartCenter`, move there
4. **Always re-homes** on every Home press (belt slip invalidates old calibration). Use **Center** to just return to stored center.

Safety: aborts if the *wrong* switch triggers (indicates flipped direction), or if travel exceeds `MAX_HOMING_STEPS` (50000) without finding a switch. Both print diagnostics to serial.

### Limit switches are the ONLY hard stop
Soft (step-count) limits were **deliberately removed** — belt slip drifts the count so they would stop the cart in the wrong place. `blockedDir()` checks only the physical switches. `limLeftPos` / `limRightPos` / `cartCenter` are recorded at homing but used **only** for the Center button, the LQR position term, and the visualization — never to limit motion.

### Direction
`dirInvert = false` (currently). Toggled by the **Flip cart** button, applied via FastAccelStepper's `setDirectionPin()`. Flipping clears `homed` because the coordinate system changes — **re-home after flipping.**

---

## 6. The driver + motion core saga (the through-line of this project)

### Stage 1 — TB6600
Worked, but loud, coarse, and **stalled above ~4500 steps/sec** (225 mm/s). Speed was capped there.

### Stage 2 — swapped to TMC2209
Quieter, smoother, StallGuard-capable. Signal-compatible (same STEP/DIR/EN pins). Moved to 1/16 microstepping for smoothness.

**This exposed a new problem.** With **AccelStepper**, steps are generated *in software* — one step per `loop()` iteration. At 1/16, the same physical speed needs 2× the step rate. The loop could not keep up, so **doubling microstepping halved top speed.** Jog felt slow despite the better driver.

### Stage 3 — migrated to FastAccelStepper *(the real fix)*
**FastAccelStepper uses the ESP32's hardware step-generation peripherals** (RMT/MCPWM), decoupling step rate from loop rate entirely — up to ~200k steps/sec. Permanently removed the ceiling.

**Migration notes for anyone touching the motion core:**
- A **wrapper layer** was added so control logic did not need rewriting: `fasPos()`, `fasSpeed()`, `fasSetVelocity()`, `fasMoveTo()`, `hardStopStepper()`
- AccelStepper's `runSpeed()` (constant velocity, updated each tick) drove balance. FastAccelStepper is position/ramp based — velocity mode uses `setSpeedInHz()` + `runForward()` / `runBackward()`
- **The loop no longer calls `run()` / `runSpeed()`** — hardware generates steps in background
- Direction inversion moved from `setPinsInverted()` to `setDirectionPin(pin, dirHighCountsUp)`
- **Library gotcha (FastAccelStepper issue #111):** after `forceStopAndNewPosition()`, `isRunning()` can stay stuck true and later `moveTo()` gets ignored. `hardStopStepper()` is written defensively around this.
- `fasSpeed()` returns the **tracked** `fasCmdVel`, which is only set by velocity commands. During *position* moves (jog/moveTo) it reads 0 — this broke limit detection once (§7).

---

## 7. Every bug encountered, and its fix

| Bug | Root cause | Fix |
|---|---|---|
| **Stack canary crash on boot** | Encoder ISR attached *before* WiFi init; ~1 kHz PWM flooded the ISR during WiFi's stack-sensitive startup | Attach encoder interrupt **last** in `setup()`. (WiFi is gone now, but the ordering principle stands) |
| **`pulseIn()` blocked the loop** | Original encoder read halted everything until a pulse completed | Interrupt-driven PWM capture |
| **±180° flip when hanging** | theta bounced between +180/−180; the flip created a huge fake omega spike that wrecked PID | **Continuous theta tracking** — pick nearest ±360 wrap |
| **Encoder noise / jitter** | Raw PWM has spikes and quantization | Three-stage pipeline: spike guard → median-of-5 → low-pass |
| **PID drove the cart the wrong way** | Sign convention mismatch | Negate the overall PID output |
| **"Redefinition" compile errors** | Two `.ino` files in one sketch folder — Arduino compiles them together | Keep exactly one `.ino` in the folder |
| **`homingRefPos` not declared** | Declared inside a later function but used earlier | Move global up with other globals |
| **Home drove into the switch and kept going** | Three compounding bugs: (1) homing check ran only at 200 Hz so it overshot; (2) `checkLimits()` returned early during homing; (3) Stop button only changed mode without stopping the stepper (stale ±1,000,000 target) | Run homing check every loop; add wrong-switch + max-travel aborts; make `goIdle()` / `goEstop()` actually hard-stop |
| **Cart drawn off-center after homing** | `dirInvert` software negation made stepper coords disagree with display math | Move direction inversion to the driver/library level |
| **Swing-up jumped to max speed and stalled** | At exactly 180°, `effort = (1−cos180)/2 = 1.0` → full speed instantly from rest | Rate-limited ramp |
| **Swing-up did not build energy** | Called `moveTo()` (position) while the loop ran `runSpeed()` (velocity) — target silently ignored | Proper energy-pumping velocity law |
| **Swing-up fought the swing** | Energy-pumping sign inverted — it was actively *removing* energy | `swingSign = -1`, plus a UI flip button |
| **Balance aborted right after swing-up** | Handoff checked angle only; pendulum crossed vertical too fast to catch | Added `catchOmega` gate — require slow rotation too |
| **`Serial.setTxTimeoutMs(0)` compile error** | That method only exists on the USB CDC serial class, not `HardwareSerial` | Removed; it was a red herring |
| **Garbled serial** | Wrong baud (typo `1155200`) and/or ESP32-S3's dual-USB-port + "USB CDC On Boot" ambiguity | Exactly `115200`, correct port, toggle USB CDC On Boot |
| **Jog fast but balance weak** | Balance velocity = clamped PID output (±100) × `velScale`. At velScale=30 that capped corrections at 3000 steps/sec = 15% of available speed | Raise `velScale` default to 100, raise `VEL_SLEW` to 2000. **The speed sliders only affect jog/move — balance is a separate velocity path** |
| **Balance jittered / stalled while jog was smooth** | `runSpeed()` has no acceleration; the 200 Hz control loop changed target velocity abruptly | Velocity slew-rate limiter in `commandSpeed()` |
| **Hard limits failed during jog (post-FAS)** | `checkLimits()` read only tracked `fasCmdVel`, which is 0 during *position* moves | Infer direction from FastAccelStepper's target-vs-current position |
| **"Helicopter" runaway** | See §8 — this one is important |

---

## 8. ⚠️ The helicopter incident — read before adding features

**What happened:** three features were added at once — cart-position centering in the balance loop, soft limits, and an auto-retry supervisor. Immediately afterward the pendulum was **driven around continuously like a helicopter** rather than balanced.

**Most likely cause:** the cart-centering bias was **positive feedback**. It biased the balance setpoint based on cart offset. If the sign is wrong: cart drifts right → bias leans the wrong way → cart driven further right → error grows → bias grows. The bias clamp had been raised to ±5°, enough to swamp a real balance correction (a small tilt is only a few degrees of error), so the controller stopped balancing and just drove.

**Why it could not be diagnosed cleanly:** three things changed simultaneously. There was no way to isolate which one caused it.

**Resolution:** all three features were **stripped back out**. The firmware went from 39 KB → 29 KB. Everything confirmed-working was kept.

**The actual lesson:** the individual features may have been fine. The failure was **process** — adding multiple unverified changes at once to a system with real physical consequences. If any of these come back:
1. Add **one** at a time
2. Verify the **sign** at very low gain before raising it
3. Keep a working fallback reachable by one button

**LQR is the principled replacement for cart centering.** It includes cart position in the control law *by construction*, with gains that are mathematically consistent rather than bolted on — so it does not have the positive-feedback failure mode.

---

## 9. Current tuning values

| Parameter | Value | Notes |
|---|---|---|
| Microstepping | 1/16 | MS1+MS2 → VIO |
| `stepsPerRev` | 3200 | |
| `stepsPerMm` | 20 | = 3200 / 160 mm |
| `MAX_SPEED_STEPS` | 20000 | ~1000 mm/s at 20 steps/mm |
| `MAX_ACCEL_STEPS` | 200000 | |
| `VEL_SLEW` | 2000 | steps/sec change per control tick |
| **PID** `Kp` / `Ki` / `Kd` | 100 / 0 / 10 | needs tuning |
| `velScale` | 100 | max correction = 100×100 = 10000 steps/sec |
| **LQR** `Ktheta` | 1634.66 | per degree |
| **LQR** `Komega` | 300.31 | per deg/s |
| **LQR** `Kx` | 0.0707 | per step off center — deliberately weak |
| **LQR** `Kxdot` | 2.031 | per step/s |
| `useLQR` | false | swing-up hands off to PID by default |
| `swingUpPower` | 16000 | |
| `swingSign` | **−1.0** | empirically determined — do not change without testing |
| `SWINGUP_RAMP_STEPS` | 80000 | |
| `UPRIGHT_WINDOW` | 12° | handoff angle gate |
| `catchOmega` | 200 °/s | handoff velocity gate |
| `BALANCE_ABORT` | 45° | |
| `SPIN_ABORT_OMEGA` | 900 °/s | |
| `ANGLE_LPF` / `OMEGA_LPF` | 0.6 / 0.75 | |
| `SPIKE_GUARD` | 45° | |
| Homing speed | 4000 steps/sec | |
| `dirInvert` | false | |
| `manualSpeedMmS` | 150 | jog/move slider default |
| Vref (motor current) | ~1.7 V | ≈1.2 A RMS |
| Control loop | 200 Hz | |

---

## 10. Tuning guides

### PID balance
Watch the angle graph — good = small decaying oscillations around center; bad = growing oscillations.

1. **Setup:** Home → let pendulum hang → **Zero from hanging** → hold upright → **Balance from hold** → release
2. **Kp** — cart barely reacts? raise (150, 200). Slams and overshoots into growing oscillation? lower
3. **Kd** — once Kp is close, raise (15, 20, 30) until oscillation damps. Too much amplifies encoder noise → rapid shaking
4. **velScale** — overall strength. Weak but Kp feels right? raise. Everything violent? lower
5. **Ki** — last, and only if it balances but slowly drifts one way. Small (0.5, 1). Too much → slow wobble

### LQR balance
1. Hold upright → **LQR from hold** → release
2. **K cart pos** is deliberately weak (0.071) — expect good balance but lazy centering (~14 s time constant). Raise this slider for tighter centering; unlike the old bolt-on centering, this cannot run away
3. **K angle / K ω** keep it upright. Raise K angle if sluggish, raise K ω if it oscillates
4. To recompute from scratch: edit `Q` and `R` in `lqr_gains.py` and re-run. Higher `R` = gentler. Higher `Q[0][0]` = cares more about angle. Higher `Q[2][2]` = cares more about centering

### Filters
Twitchy from noise → raise angle/omega low-pass, or lower spike guard. **Trade-off: more smoothing = more lag = harder to balance.** Latency is the enemy of tight gains.

---

## 11. Open items / next steps

### Immediate
1. **Flash and test LQR** — untested on hardware. Re-home first. A/B against PID using the "LQR from hold" button, then flip "Swing-up hands off to: LQR" for the full cycle.
2. **Finish PID tuning** if LQR does not win.
3. **Verify `tau_v` in the LQR model** — the script assumes the cart tracks commanded velocity with a 50 ms time constant (`tau_v = 0.05`). This is the least-verified assumption in the model. If LQR underperforms, measuring the real cart velocity step response and re-deriving is the highest-value fix.

### Medium term
- **TMC2209 UART + StallGuard** — currently standalone (jumpers + pot). Wiring the UART pin + `TMCStepper` library unlocks real stall detection and software current control.
- **Re-introduce cart centering / soft limits / auto mode** — *one at a time*, per §8. LQR may make cart centering unnecessary.

### Longer term / exploratory
- **Reinforcement learning on a Raspberry Pi.** Discussed in detail. Recommended architecture: **ESP32 stays as the real-time layer** (encoder, stepper, limits, safety aborts — it has deterministic timing); **Pi runs the policy** at 50–100 Hz sending velocity commands over serial; ESP32 retains final authority to abort. The hard part is **sim-to-real transfer** — a policy trained in the simulator will likely fail on real hardware without **domain randomization** (randomized friction, latency, noise, mass during training). The existing simulator and full state measurement are two of the three prerequisites already in place.
- **Gyro on the pendulum arm** (not the cart) — would give clean direct omega instead of differentiated encoder. Only worth it if Kd/Kω stays twitchy. **An IMU on the cart would not help** — cart motion is already known.
- **1/32 microstepping** — now feasible since FastAccelStepper removed the loop-rate ceiling. Diminishing returns vs 1/16.

---

## 12. Files

| File | Purpose |
|---|---|
| **`pendulum_v3_serial.ino`** | **Current firmware.** FastAccelStepper, serial control, PID + LQR |
| **`pendulum_ui_serial.html`** | **Current browser UI.** Web Serial, open in Chrome/Edge |
| **`lqr_gains.py`** | Computes LQR gains from physical parameters. Re-run and paste the output if the pendulum changes |
| `pendulum_v3_serial_prestrip.ino` | Backup with cart centering / soft limits / auto mode still in, before the strip-back |
| `pendulum_v3_serial_backup.ino` | Backup from before the FastAccelStepper migration (AccelStepper-based) |
| `limit_switches.ino` | Standalone limit-switch test sketch — validate switches independently |
| `pendulum_simulator.html` | High-fidelity simulator matched to the real physics. Latency/noise/track-length knobs, preset failure modes. Good for tuning intuition |
| `pendulum_wiring.docx` | Full wiring reference (both TB6600 and TMC2209) |
| `pendulum_handoff_old.md` | Earlier, shorter handoff — superseded by this document |

---

## 13. UI reference

**Modes card:** Home · Center · Swing up · Balance from hold · Stop · **LQR from hold** · **Swing-up hands off to: PID/LQR** (toggle)

**Other controls:** Manual jog (hold buttons, or A/D keys) · Move to position · Motion settings (speed, microstep, flip cart, flip swing-up, swing power, catch ω max, max steps/s, stall threshold) · PID gains · **LQR gains** · Filter smoothing · Encoder/driver (enable, disable, **Zero from hanging**, zero from upright, zero cart)

**Keyboard:** `A` / `D` = jog · `Space` = E-STOP

**Live display:** angle, omega, cart mm, mode, cart speed (steps/s and mm/s), stall bar, pendulum + cart visualization with color-coded angle (green <10°, yellow, red >45°), LIM-L / LIM-R indicators, angle history graph

---

## 14. Working style notes (for whoever picks this up)

- Prefers **full file replacements** over partial diffs
- Learning-oriented — wants the "why," not just the fix
- **Build iteratively; test at stable milestones.** The helicopter incident (§8) came from violating this
- Validate subsystems independently before integrating (e.g. `limit_switches.ino`)
- Hardware-software co-design: lock in components and specs, then build firmware around them
- Uses Arduino IDE on Windows; ESP32-S3 on COM3 typically
