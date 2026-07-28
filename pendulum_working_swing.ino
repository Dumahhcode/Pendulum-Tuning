/*
  Inverted Pendulum Controller — ESP32-S3 — v3 (FastAccelStepper)
  -----------------------------------------------------------
  Architecture:
    - FastAccelStepper: HARDWARE step generation (RMT/MCPWM) up to 200k steps/s
      -> step rate NOT limited by loop rate (fixes the 1/16 slow-speed issue)
    - Encoder via GPIO interrupt (no pulseIn blocking)
    - PID at fixed 200Hz with proper dt
    - PID output -> cart VELOCITY (steps/sec) - linear mapping
    - Hard limit switches only (no soft limits; belt slip drifts step counts)

  Pendulum physics (from your specs):
    Rod    44g, 0.387m, uniform   I_rod    = 0.00220 kg.m^2
    Tip    22g, 0.394m, point     I_tip    = 0.00342 kg.m^2
    Total  66g, CoM @ 0.260m      I_total  = 0.00562 kg.m^2

  Mechanical:
    32T HTD5 pulley -> 160mm per rev
    1/16 microstep  -> 3200 steps/rev  -> 40 steps/mm  (TMC2209)

  Install required library:
    Tools -> Manage Libraries -> search "FastAccelStepper" -> Install
    (by Jochen Kiemes / gin66, latest version)

  Driver: TMC2209 in standalone mode, STEP/DIR/EN on GPIO 17/18/21.
  Control: over USB serial at 115200 baud. Use pendulum_ui_serial.html.
  Open the HTML with Chrome/Edge on the same laptop connected to the ESP32.
*/

#include <FastAccelStepper.h>

// ---------- PINS ----------
#define PUL_PIN 17
#define DIR_PIN 18
#define ENA_PIN 21
#define ENC_PIN  4
#define LIMIT_L 12
#define LIMIT_R 13

// ---------- MECHANICAL CONSTANTS ----------
const int   PULLEY_TEETH      = 32;
const float BELT_PITCH_MM     = 5.0;
const float MM_PER_REV        = PULLEY_TEETH * BELT_PITCH_MM;   // 160 mm

// Microstep setting — must match TMC2209 MS1/MS2 jumpers. 1/16 = both to VIO.
int   stepsPerRev             = 3200;                            // 1/16 microstep
float stepsPerMm              = stepsPerRev / MM_PER_REV;        // recomputed on change

// Motor performance envelope
const float MAX_SPEED_STEPS   = 20000.0;  // ~500mm/s at 1/16 — FAS hardware stepping, no loop-rate cap
const float MAX_ACCEL_STEPS   = 200000.0; // steps/sec^2 — aggressive, hardware-timed

// ---------- PID ----------
float Kp = 100.0;
float Ki = 0.0;
float Kd = 10.0;
float setpoint = 0.0;
float velScale = 100.0;    // PID output -> steps/sec  (live tunable). With OUTPUT_LIMIT=100,
                           // max correction velocity = 100*velScale = 10000 steps/sec (~250mm/s)

const float INTEGRAL_LIMIT = 50.0;
const float OUTPUT_LIMIT   = 100.0;

// Swing-up tuning
float swingUpPower         = 16000.0f;     // max cart velocity (steps/sec) during swing-up
float swingUpVel           = 0.0f;         // current commanded swing-up velocity
float swingSign            = -1.0f;        // energy-pumping direction (+1 or -1). -1 corrected
                                           // the observed "cart fights the swing" behavior.
float recenterSpeed        = 16000.0f;     // steps/sec for auto-mode recentering after a limit hit.
                                           // This is dead time in the cycle, so it runs fast.
long  recenterDeadband     = 400;          // steps off-center before auto bothers recentering

// Cart-position feedback for balance. Biases the angle setpoint so the cart
// self-centers instead of drifting into a limit.
//
// WARNING: if the sign is wrong this is POSITIVE feedback — the cart drives
// further off-center, the bias grows, and the pendulum gets whipped around
// (observed as a "helicopter" runaway). Default OFF; enable deliberately and
// verify the sign at low gain. cartSign flips the direction if it's backwards.
float cartKp               = 0.006f;       // deg of lean per mm off center
float cartKd               = 0.004f;       // deg of lean per (mm/s) of cart velocity
float cartSign             = 1.0f;         // flip if centering pushes the wrong way
const float CART_BIAS_LIMIT = 2.0f;        // max degrees of setpoint bias (kept small
                                           // so it can never overpower real balancing)

// Soft limits — re-enabled now that belt slip is under control. These stop the
// cart BEFORE it reaches the physical switches, so normal operation never
// touches them. The switches remain as a hard backstop in case the step count
// drifts anyway. softMargin = steps of buffer inside each switch position.
bool  softLimitsOn = true;
long  softMargin   = 600;                  // steps inside each switch (~15mm at 40 steps/mm)
long  softMin      = 0;                    // computed at homing
long  softMax      = 0;
const float SWINGUP_RAMP_STEPS = 80000.0f; // steps/sec^2 ramp rate for swing-up
float userMaxSpeed         = 20000.0f;     // live-adjustable speed ceiling
float stallThreshold       = 20000.0f;     // UI warns above this (set from testing)
const float UPRIGHT_WINDOW = 12.0;         // deg from upright to consider handing off
float catchOmega           = 200.0;        // deg/s — max |omega| to accept the handoff.
                                           // Swing-up often crosses vertical moving fast; catching
                                           // at high omega fails and trips BALANCE_ABORT. Waiting
                                           // for a slower pass makes the catch reliable. Tunable.
const float BALANCE_ABORT  = 45.0;         // deg from upright -> bail out
const float SPIN_ABORT_OMEGA = 900.0;      // deg/s in BALANCE -> runaway, hard abort

// ---------- STATE ----------
enum Mode { IDLE, JOG, MOVE_TO, HOMING, SWING_UP, BALANCE, ESTOP };
Mode mode = IDLE;

// ---------- AUTO MODE (persistent supervisor) ----------
// When enabled, a supervisor sits above the normal modes and keeps the system
// working continuously: hanging -> swing up, upright -> balance, balance failed
// -> swing up again, hit a limit -> recenter then resume. It never gives up
// until the user presses Stop/E-STOP.
bool autoMode = false;

enum AutoPhase { A_NONE, A_SWINGING, A_BALANCING, A_RECENTER, A_SETTLE };
AutoPhase autoPhase = A_NONE;
unsigned long autoPhaseStartMs = 0;
unsigned long autoSettleUntilMs = 0;
int  autoCatchAttempts = 0;
const int AUTO_MAX_ATTEMPTS = 25;   // give up rather than cycling forever

bool  motorEnabled = true;
bool  dirInvert    = false;   // flipped default (was true)

// Raw limit-switch positions captured during homing. Used ONLY for the
// Center button and the position visualization — never for motion limiting.
// The physical switches are the sole hard stop, so belt-slip drift is fine.
long  limLeftPos  = 0;
long  limRightPos = 0;
long  cartCenter  = 0;
bool  homed       = false;

float manualSpeedMmS = 150.0;   // jog/move speed slider value (mm/sec)

// Encoder shared between ISR and main code
volatile unsigned long encRiseUs  = 0;
volatile unsigned long encPulseUs = 1;       // start non-zero

float angleRaw    = 0;
float angleZero   = 0;
float theta       = 0;
float thetaPrev   = 0;
float omega       = 0;
float pidIntegral = 0;
float pidOutput   = 0;

// Homing sub-state
enum HomingStep { H_NONE, H_GO_LEFT, H_GO_RIGHT, H_TO_CENTER };
HomingStep homingStep = H_NONE;
long homingRefPos = 0;
const long MAX_HOMING_STEPS = 50000;   // ~2.3m of travel; way beyond any real track
const long INITIAL_GRACE    = 300;     // steps before wrong-switch check applies

// Timing
unsigned long lastEncodeUs  = 0;
unsigned long lastControlUs = 0;
const unsigned long ENCODE_PERIOD_US  = 5000;   // 200 Hz angle update
const unsigned long CONTROL_PERIOD_US = 5000;   // 200 Hz control loop

// Hardware — FastAccelStepper uses the ESP32's hardware step generator (RMT/
// MCPWM), so step rate is NOT limited by the main loop rate. This lets us run
// 1/16+ microstepping at full speed while the loop stays free for control.
FastAccelStepperEngine engine = FastAccelStepperEngine();
FastAccelStepper      *stepper = NULL;

// Track commanded velocity ourselves (FastAccelStepper is position/ramp based).
float fasCmdVel = 0;   // signed steps/sec we've most recently commanded

// ---- Compatibility wrappers: map old AccelStepper semantics onto FAS ----

// Current position in steps (signed).
long fasPos() { return stepper ? stepper->getCurrentPosition() : 0; }

// Current commanded speed (signed steps/sec). FAS getCurrentSpeedInMilliHz is
// signed and reflects the ramp; we use our tracked value for control logic.
float fasSpeed() { return fasCmdVel; }

// Command a constant velocity (signed steps/sec) — the balancing idiom.
// Uses runForward/runBackward with a high accel so it tracks quickly.
void fasSetVelocity(float velStepsPerSec) {
  if (!stepper) return;
  fasCmdVel = velStepsPerSec;
  long hz = (long)fabsf(velStepsPerSec);
  if (hz < 1) {
    stepper->stopMove();   // ramp to stop
    return;
  }
  stepper->setSpeedInHz((uint32_t)hz);
  if (velStepsPerSec > 0) stepper->runForward();
  else                    stepper->runBackward();
}

// Command an absolute target position at the given max speed (steps/sec).
void fasMoveTo(long target, float maxSpeedStepsPerSec) {
  if (!stepper) return;
  long hz = (long)fabsf(maxSpeedStepsPerSec);
  if (hz < 1) hz = 1;
  stepper->setSpeedInHz((uint32_t)hz);
  stepper->moveTo(target);
}

// Immediate stop. forceStopAndNewPosition can leave the ramp generator in a
// state where isRunning() stays true and later moveTo() is ignored (lib issue
// #111). To avoid that, we force-stop AND reset the target to current position.
void hardStopStepper() {
  if (!stepper) return;
  int32_t p = stepper->getCurrentPosition();
  stepper->forceStopAndNewPosition(p);
  fasCmdVel = 0;
}

// ---------- HARD LIMIT SWITCH ENFORCEMENT ----------
// Hard limit switches are the ONLY position protection. When a switch is
// pressed, motion INTO that switch is forced to zero. Motion away is allowed
// so the user/PID can escape. Soft limits removed (belt slip drifts them).
bool  leftBlocked  = false;
bool  rightBlocked = false;
float lastMoveSign = 0;   // most recent nonzero sign of commanded speed

// Returns true if motion in the given direction is currently blocked, either
// by a pressed physical limit switch (hard backstop) or by a soft limit
// (step-count based, active once homed and if softLimitsOn).
// dir > 0 = moving right (toward LIMIT_R).
bool blockedDir(float dir) {
  // Hard backstop — physical switches always win.
  if (dir > 0 && digitalRead(LIMIT_R) == LOW) return true;
  if (dir < 0 && digitalRead(LIMIT_L) == LOW) return true;

  // Soft limits — only meaningful after homing, and only if enabled.
  if (softLimitsOn && homed && softMax > softMin) {
    long p = fasPos();
    if (dir > 0 && p >= softMax) return true;
    if (dir < 0 && p <= softMin) return true;
  }
  return false;
}

void checkLimits() {
  if (mode == HOMING) return;  // homing intentionally seeks the switches

  bool L = digitalRead(LIMIT_L) == LOW;
  bool R = digitalRead(LIMIT_R) == LOW;

  // Determine actual motion direction. For velocity moves we have fasCmdVel;
  // for position moves (jog/moveTo) the stepper is running toward a target,
  // so infer direction from FAS's own state.
  float sp = fasSpeed();
  if (stepper && fabsf(sp) < 0.5f && stepper->isRunning()) {
    // Position move in progress — direction is sign of (target - current)
    long remaining = stepper->targetPos() - stepper->getCurrentPosition();
    sp = (remaining > 0) ? 1.0f : (remaining < 0 ? -1.0f : 0.0f);
  }
  if (fabsf(sp) > 0.5f) lastMoveSign = (sp > 0) ? 1.0f : -1.0f;

  // If a switch is pressed and we're moving into it, stop immediately and
  // abort any active mode. This runs every loop for instant response.
  // Exception: during an auto-mode recenter we're deliberately driving AWAY
  // from the pressed switch, so don't abort that move.
  bool escapingInAuto = (autoMode && autoPhase == A_RECENTER);
  if (((R && sp > 0.5f) || (L && sp < -0.5f)) && !escapingInAuto) {
    hardStopStepper();
    goIdle();
  }

  // Soft limit: stop position moves (jog/moveTo) before they reach the
  // switches. Velocity modes are already handled by blockedDir() inside
  // commandSpeed(), which zeroes the velocity without killing the mode —
  // that lets balance keep controlling while pinned at the soft edge.
  if (softLimitsOn && homed && softMax > softMin && !escapingInAuto) {
    if (mode == MOVE_TO && stepper && stepper->isRunning()) {
      long p = fasPos();
      if ((sp > 0.5f && p >= softMax) || (sp < -0.5f && p <= softMin)) {
        hardStopStepper();
        goIdle();
      }
    }
  }

  leftBlocked  = L;
  rightBlocked = R;
}

// ---------- ENCODER ISR ----------
void IRAM_ATTR encISR() {
  unsigned long now = micros();
  if (digitalRead(ENC_PIN) == HIGH) {
    encRiseUs = now;
  } else {
    unsigned long pw = now - encRiseUs;
    if (pw > 0 && pw < 1100) encPulseUs = pw;   // ignore obviously bad values
  }
}

float readEncoderAngle() {
  unsigned long pw;
  noInterrupts(); pw = encPulseUs; interrupts();
  float a = (pw / 1024.0f) * 360.0f;
  if (a > 360.0f) a = 360.0f;
  if (a < 0)      a = 0;
  return a;
}

// Median-of-5 filter to kill up to 2 consecutive sample spikes
float medianRaw[5] = {0, 0, 0, 0, 0};
int   medianIdx = 0;
float medianOf5(float a, float b, float c, float d, float e) {
  float arr[5] = {a, b, c, d, e};
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4 - i; j++) {
      if (arr[j] > arr[j + 1]) {
        float t = arr[j]; arr[j] = arr[j + 1]; arr[j + 1] = t;
      }
    }
  }
  return arr[2];
}

// Low-pass filter coefficient (0 = no smoothing, 1 = frozen)
// 0.6 means each new reading is 40% new + 60% old
float ANGLE_LPF  = 0.6f;
float OMEGA_LPF  = 0.75f;
float SPIKE_GUARD = 45.0f;    // reject raw readings that jump > this many deg
float filteredAngleRaw = 0;
float lastAcceptedRaw = 0;
int   consecutiveRejects = 0;

void updateAngle() {
  unsigned long now = micros();
  float dt = (now - lastEncodeUs) / 1e6f;
  lastEncodeUs = now;

  // 1) Read raw
  float instant = readEncoderAngle();

  // 2) Spike guard — reject readings that jump by more than SPIKE_GUARD
  //    from the last accepted reading. But after too many rejects in a row,
  //    force accept (real fast motion or filter got stuck).
  if (lastAcceptedRaw > 0) {
    float dev = instant - lastAcceptedRaw;
    while (dev > 180.0f)  dev -= 360.0f;
    while (dev < -180.0f) dev += 360.0f;
    if (fabsf(dev) > SPIKE_GUARD && consecutiveRejects < 5) {
      consecutiveRejects++;
      return;  // skip this whole update
    }
  }
  consecutiveRejects = 0;
  lastAcceptedRaw = instant;

  // 3) Median-of-5 to catch anything that slipped through
  medianRaw[medianIdx] = instant;
  medianIdx = (medianIdx + 1) % 5;
  float med = medianOf5(medianRaw[0], medianRaw[1], medianRaw[2], medianRaw[3], medianRaw[4]);

  // 4) Low-pass — but handle 0/360 wrap so the filter doesn't average
  //    359 and 1 into 180.
  if (filteredAngleRaw == 0 && med != 0) filteredAngleRaw = med;  // init
  float diff = med - filteredAngleRaw;
  while (diff >  180.0f) diff -= 360.0f;
  while (diff < -180.0f) diff += 360.0f;
  filteredAngleRaw += (1.0f - ANGLE_LPF) * diff;
  while (filteredAngleRaw >= 360.0f) filteredAngleRaw -= 360.0f;
  while (filteredAngleRaw <  0.0f)   filteredAngleRaw += 360.0f;
  angleRaw = filteredAngleRaw;

  // 5) CONTINUOUS signed theta — no ±180 flip near hanging.
  thetaPrev = theta;
  float rawD = angleRaw - angleZero;
  while (rawD > 180.0f)  rawD -= 360.0f;
  while (rawD < -180.0f) rawD += 360.0f;

  float c1 = rawD, c2 = rawD + 360.0f, c3 = rawD - 360.0f;
  float d1 = fabsf(c1 - thetaPrev);
  float d2 = fabsf(c2 - thetaPrev);
  float d3 = fabsf(c3 - thetaPrev);
  if (d2 < d1 && d2 < d3)      theta = c2;
  else if (d3 < d1 && d3 < d2) theta = c3;
  else                         theta = c1;

  // 6) Keep theta bounded (~ ±270). Snap thetaPrev in lockstep so
  //    omega isn't corrupted by the snap.
  if (theta > 270.0f)  { theta -= 360.0f; thetaPrev -= 360.0f; }
  if (theta < -270.0f) { theta += 360.0f; thetaPrev += 360.0f; }

  // 7) Omega with low-pass — now free of spurious wrap spikes
  if (dt > 0.0f && dt < 0.1f) {
    float omegaNew = (theta - thetaPrev) / dt;
    omega = OMEGA_LPF * omega + (1.0f - OMEGA_LPF) * omegaNew;
  }
}

// ---------- STEPPER HELPERS ----------
void setEnabled(bool on) {
  motorEnabled = on;
  digitalWrite(ENA_PIN, on ? LOW : HIGH);
}

void applyMicrostep(int newStepsPerRev) {
  stepsPerRev = newStepsPerRev;
  stepsPerMm  = stepsPerRev / MM_PER_REV;
}

float mmToSteps(float mm)    { return mm * stepsPerMm; }
float stepsToMm(long steps)  { return steps / stepsPerMm; }

// Direction inversion is now done by AccelStepper.setPinsInverted() in setup()
// and refreshed when the user toggles direction. All coordinates from here on
// are in the stepper's internal frame, which matches the physical direction.

// Commanded velocity is slew-rate limited so runSpeed() never gets an
// instant jump the motor can't physically follow (the cause of stall/jitter
// in velocity modes). VEL_SLEW is the max change in steps/sec per call.
// Called at ~200Hz, so 200 steps/s per call = 40000 steps/s^2 effective.
float currentCmdVel = 0.0f;
const float VEL_SLEW = 2000.0f;  // steps/sec change allowed per control tick.
                                 // At 200Hz that's 400000 steps/s^2 — fast enough for balance
                                 // to build corrective speed quickly. Lower if it gets jittery.

void commandSpeed(float velSteps) {
  if (!motorEnabled) velSteps = 0;
  if (blockedDir(velSteps)) velSteps = 0;

  // Slew-rate limit toward the requested velocity
  float diff = velSteps - currentCmdVel;
  if (diff >  VEL_SLEW) diff =  VEL_SLEW;
  if (diff < -VEL_SLEW) diff = -VEL_SLEW;
  currentCmdVel += diff;

  fasSetVelocity(currentCmdVel);
}

void commandTarget(long targetSteps) {
  fasMoveTo(targetSteps, manualSpeedMmS * stepsPerMm);
}

// ---------- MODE TRANSITIONS ----------
void goIdle() {
  mode = IDLE;
  hardStopStepper();          // actually stop physical motion, not just change mode
  homingStep = H_NONE;
}

void goEstop() {
  setEnabled(false);
  hardStopStepper();          // cancel any pending target so re-enable doesn't restart
  mode = ESTOP;
  homingStep = H_NONE;
}

void startJog(int dir) {
  if (dir == 0) {
    if (stepper) stepper->stopMove();   // graceful decel
    fasCmdVel = 0;
    mode = MOVE_TO;
    return;
  }
  // Drive toward a far target; the limit switch physically stops the cart.
  long edge = (dir > 0) ? 1000000L : -1000000L;
  commandTarget(edge);
  mode = MOVE_TO;
}

void startMoveTo(long target) {
  commandTarget(target);
  mode = MOVE_TO;
}

void startHoming() {
  // Force a fresh homing sequence every time — belt slippage can invalidate
  // the previous calibration. If you just want to go to the stored center,
  // use the Center button instead.
  homed = false;
  homingRefPos = fasPos();
  fasMoveTo(-1000000L, 4000);            // hunt left (2x faster than before)
  homingStep = H_GO_LEFT;
  mode = HOMING;
}

void startBalance(bool resetIntegral) {
  if (resetIntegral) pidIntegral = 0;
  currentCmdVel = 0;                     // slew limiter starts from rest
  fasCmdVel = 0;
  mode = BALANCE;
}

void startSwingUp() {
  pidIntegral = 0;
  swingUpVel = 0;
  currentCmdVel = 0;                     // slew limiter starts from rest
  fasCmdVel = 0;
  mode = SWING_UP;
}

// ---------- CONTROL ----------
void controlPID(float dt) {
  // --- Cart position feedback ---
  // Angle-only balancing has no opinion about WHERE on the track it balances,
  // so the cart drifts until it hits a limit. Fix: bias the angle setpoint
  // based on cart offset from center. Leaning the pendulum slightly toward
  // the far side makes the cart chase it back, so it self-centers.
  //
  //   cart right of center  -> setpoint leans so the cart moves left
  //
  // Kept small and rate-limited: too much and it fights the balance itself.
  float cartErrSteps = (float)(fasPos() - cartCenter);
  float cartErrMm    = cartErrSteps / stepsPerMm;
  float cartVelMm    = fasSpeed() / stepsPerMm;     // mm/s

  float biasDeg = -cartSign * (cartKp * cartErrMm + cartKd * cartVelMm);
  biasDeg = constrain(biasDeg, -CART_BIAS_LIMIT, CART_BIAS_LIMIT);

  // Runaway guard: if the bias is saturated AND the cart is still accelerating
  // away from center, the centering sign is almost certainly wrong and we're in
  // positive feedback. Zero the bias rather than let it whip the pendulum.
  if (fabsf(biasDeg) >= CART_BIAS_LIMIT - 0.01f) {
    bool movingAway = (cartErrMm > 0 && cartVelMm > 0) || (cartErrMm < 0 && cartVelMm < 0);
    if (movingAway && fabsf(cartErrMm) > 30.0f) biasDeg = 0;
  }

  float effectiveSetpoint = setpoint + biasDeg;

  float err = effectiveSetpoint - theta;
  pidIntegral += err * dt;
  pidIntegral = constrain(pidIntegral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

  // Use measured omega (not derivative of error) to avoid derivative kick.
  // Overall sign negated: cart moves toward the direction of pendulum tilt.
  pidOutput = -(Kp * err + Ki * pidIntegral - Kd * omega);
  pidOutput = constrain(pidOutput, -OUTPUT_LIMIT, OUTPUT_LIMIT);

  float velSteps = pidOutput * velScale;
  velSteps = constrain(velSteps, -MAX_SPEED_STEPS, MAX_SPEED_STEPS);

  // Anti-windup: if a limit switch is blocking motion in this direction,
  // freeze the integrator so it doesn't wind up against the switch.
  if (blockedDir(velSteps)) pidIntegral -= err * dt;   // undo this tick's addition

  commandSpeed(velSteps);
}

void controlSwingUp(float dt) {
  // Energy-based swing-up. Computes the target cart velocity at 200Hz;
  // FastAccelStepper generates the actual steps in hardware.
  //
  //   push the cart in the direction of  sign( omega * cos(theta) )
  //   theta = 0 is UPRIGHT, +/-180 is HANGING.

  if (!homed) { swingUpVel = 0; return; }

  float a = theta * (float)PI / 180.0f;
  float omegaRad = omega * (float)PI / 180.0f;

  float dir = (omegaRad * cosf(a) > 0) ? 1.0f : -1.0f;
  dir *= swingSign;                         // runtime-flippable (see 'c flipswing')
  float effort = (1.0f - cosf(a)) * 0.5f;   // 0 at top, 1 at bottom
  float targetVel = dir * swingUpPower * effort;

  // commandSpeed() applies the switch block AND the global slew-rate limit,
  // so the motor gets a smooth velocity ramp it can physically follow.
  commandSpeed(targetVel);
  swingUpVel = currentCmdVel;   // keep for telemetry
}

// ---------- HOMING STATE MACHINE ----------
// Called every main loop iteration during HOMING mode for fastest response.
// Safety features:
//   - Detects "wrong switch" (indicates direction is inverted); aborts.
//   - Aborts if we travel too far without finding the expected switch.
//   - Runs every loop tick, so we stop within ~1 step of the trigger.
void serviceHoming() {
  bool L = digitalRead(LIMIT_L) == LOW;
  bool R = digitalRead(LIMIT_R) == LOW;
  long moved = labs(fasPos() - homingRefPos);

  switch (homingStep) {
    case H_GO_LEFT:
      if (L) {
        // Success — found the left switch. Reset position, hunt right.
        hardStopStepper();
        stepper->setCurrentPosition(0);
        limLeftPos = 0;
        homingStep = H_GO_RIGHT;
        homingRefPos = 0;
        fasMoveTo(1000000L, 4000);              // hunt right (2x faster than before)
      } else if (R && moved > INITIAL_GRACE) {
        // Wrong switch — direction is flipped. Abort so cart doesn't crash.
        Serial.println("HOMING FAULT: hit right switch while hunting left.");
        Serial.println("Try 'Flip direction' in the UI, then re-home.");
        goIdle();
      } else if (moved > MAX_HOMING_STEPS) {
        Serial.println("HOMING FAULT: no switch found in max travel. Check wiring.");
        goIdle();
      }
      break;

    case H_GO_RIGHT:
      if (R) {
        // Success — found the right switch. Record center for the Center
        // button and visualization. No soft limits — switches are the only
        // hard stop, so belt slip drifting the count is harmless.
        long pos = fasPos();
        hardStopStepper();
        limRightPos = pos;
        cartCenter = (limLeftPos + limRightPos) / 2;
        // Soft limits sit inside the physical switches by softMargin.
        softMin = limLeftPos  + softMargin;
        softMax = limRightPos - softMargin;
        homed = true;
        homingStep = H_TO_CENTER;
        commandTarget(cartCenter);
      } else if (L && moved > INITIAL_GRACE) {
        Serial.println("HOMING FAULT: left switch triggered during right hunt.");
        goIdle();
      } else if (moved > MAX_HOMING_STEPS) {
        Serial.println("HOMING FAULT: no right switch found.");
        goIdle();
      }
      break;

    case H_TO_CENTER:
      if (!stepper->isRunning()) goIdle();
      break;

    default:
      break;
  }
}

// ---------- SERIAL COMMAND HANDLING ----------
// Protocol:
//   PC -> ESP32 (each ending in \n):
//     c home              (any single-word command)
//     set kp 150          (parameter name + value)
//     jog 1               (jog direction: -1, 0, +1)
//     step 100            (relative step count)
//     move 1500           (absolute target position)
//     speed 150           (manual speed mm/s)
//     ms 1600             (microstep steps/rev)
//
//   ESP32 -> PC:
//     S{...json...}       broadcast every 100 ms with all state
//     other lines are human-readable status/logs

String serialBuf = "";

void broadcastState() {
  String j = "S{";
  j += "\"theta\":"  + String(theta, 2);
  j += ",\"omega\":" + String(omega, 1);
  j += ",\"cart\":"  + String((long)fasPos());
  j += ",\"cartmm\":"+ String(stepsToMm(fasPos()), 1);
  j += ",\"spd\":"   + String(fabs(fasSpeed()), 0);
  j += ",\"spdmm\":" + String(fabs(stepsToMm((long)fasSpeed())), 0);
  j += ",\"cmin\":"  + String(limLeftPos);
  j += ",\"cmax\":"  + String(limRightPos);
  j += ",\"cctr\":"  + String(cartCenter);
  j += ",\"kp\":"    + String(Kp, 1);
  j += ",\"ki\":"    + String(Ki, 2);
  j += ",\"kd\":"    + String(Kd, 1);
  j += ",\"vs\":"    + String(velScale, 1);
  j += ",\"alpf\":"  + String(ANGLE_LPF, 2);
  j += ",\"olpf\":"  + String(OMEGA_LPF, 2);
  j += ",\"spike\":" + String(SPIKE_GUARD, 0);
  j += ",\"maxspd\":" + String(userMaxSpeed, 0);
  j += ",\"stall\":" + String(stallThreshold, 0);
  j += ",\"soft\":" + String(softLimitsOn ? "true" : "false");
  j += ",\"smargin\":" + String(softMargin);
  j += ",\"smin\":" + String(softMin);
  j += ",\"smax\":" + String(softMax);
  j += ",\"ckp\":" + String(cartKp, 4);
  j += ",\"ckd\":" + String(cartKd, 4);
  j += ",\"recen\":" + String(recenterSpeed, 0);
  j += ",\"catch\":" + String(catchOmega, 0);
  j += ",\"supow\":" + String(swingUpPower, 0);
  j += ",\"swsign\":" + String(swingSign, 0);
  j += ",\"auto\":" + String(autoMode ? "true" : "false");
  j += ",\"autoph\":\"";
  switch (autoPhase) {
    case A_NONE:      j += "-";        break;
    case A_SWINGING:  j += "swinging"; break;
    case A_BALANCING: j += "balancing";break;
    case A_RECENTER:  j += "centering";break;
    case A_SETTLE:    j += "settling"; break;
  }
  j += "\"";
  j += ",\"tries\":" + String(autoCatchAttempts);
  j += ",\"enabled\":" + String(motorEnabled ? "true" : "false");
  j += ",\"homed\":"   + String(homed ? "true" : "false");
  j += ",\"limL\":"    + String(digitalRead(LIMIT_L) == LOW ? "true" : "false");
  j += ",\"limR\":"    + String(digitalRead(LIMIT_R) == LOW ? "true" : "false");
  j += ",\"mode\":\"";
  switch (mode) {
    case IDLE:     j += "Idle"; break;
    case JOG:      j += "Jog"; break;
    case MOVE_TO:  j += "Move"; break;
    case HOMING:   j += "Homing"; break;
    case SWING_UP: j += "Swing-up"; break;
    case BALANCE:  j += "Balance"; break;
    case ESTOP:    j += "E-STOP"; break;
  }
  j += "\"}";
  Serial.println(j);
}

void handleCommandVerb(const String& c) {
  // Manual mode commands cancel auto mode so the supervisor doesn't fight them.
  if      (c == "home")     { stopAuto(); startHoming(); }
  else if (c == "center")   { stopAuto(); if (homed) { commandTarget(cartCenter); mode = MOVE_TO; } }
  else if (c == "swing")    { stopAuto(); startSwingUp(); }
  else if (c == "balance")  { stopAuto(); startBalance(true); }
  else if (c == "idle")     { stopAuto(); goIdle(); }
  else if (c == "auto")     startAuto();
  else if (c == "enable")   { setEnabled(true); if (mode == ESTOP) goIdle(); }
  else if (c == "disable")  { stopAuto(); setEnabled(false); }
  else if (c == "estop")    { stopAuto(); goEstop(); }
  else if (c == "reset")    { delay(100); ESP.restart(); }
  else if (c == "zero") {
    float s = 0;
    for (int i = 0; i < 30; i++) { s += readEncoderAngle(); delay(8); }
    angleZero = s / 30.0f;
  }
  else if (c == "zerohanging") {
    float s = 0;
    for (int i = 0; i < 30; i++) { s += readEncoderAngle(); delay(8); }
    float hanging = s / 30.0f;
    angleZero = hanging + 180.0f;
    if (angleZero >= 360.0f) angleZero -= 360.0f;
  }
  else if (c == "flipcart") cartSign = -cartSign;
  else if (c == "softlim")  softLimitsOn = !softLimitsOn;
  else if (c == "flipswing") swingSign = -swingSign;
  else if (c == "zerocart") { if (stepper) stepper->setCurrentPosition(0); }
  else if (c == "flipdir") {
    dirInvert = !dirInvert;
    // FastAccelStepper sets direction polarity at setup; re-apply it.
    if (stepper) stepper->setDirectionPin(DIR_PIN, !dirInvert);
    homed = false;
  }
}

void handleSetPair(const String& key, float val) {
  if      (key == "kp") Kp = val;
  else if (key == "ki") Ki = val;
  else if (key == "kd") Kd = val;
  else if (key == "vs") velScale = val;
  else if (key == "alpf") ANGLE_LPF = constrain(val, 0.0f, 0.95f);
  else if (key == "olpf") OMEGA_LPF = constrain(val, 0.0f, 0.95f);
  else if (key == "spike") SPIKE_GUARD = constrain(val, 5.0f, 180.0f);
  else if (key == "maxspd") {
    userMaxSpeed = constrain(val, 500.0f, 40000.0f);
  }
  else if (key == "smargin") {
    softMargin = (long)constrain(val, 0.0f, 5000.0f);
    if (homed) { softMin = limLeftPos + softMargin; softMax = limRightPos - softMargin; }
  }
  else if (key == "ckp") cartKp = constrain(val, 0.0f, 0.1f);
  else if (key == "ckd") cartKd = constrain(val, 0.0f, 0.05f);
  else if (key == "recen") recenterSpeed = constrain(val, 1000.0f, 40000.0f);
  else if (key == "catch") catchOmega = constrain(val, 30.0f, 800.0f);
  else if (key == "supow") swingUpPower = constrain(val, 500.0f, 40000.0f);
  else if (key == "stall") stallThreshold = constrain(val, 500.0f, 40000.0f);
}

void processSerialLine(String line) {
  line.trim();
  if (line.length() == 0) return;

  int sp1 = line.indexOf(' ');
  String verb = (sp1 == -1) ? line : line.substring(0, sp1);
  String rest = (sp1 == -1) ? "" : line.substring(sp1 + 1);
  rest.trim();

  if (verb == "c") {
    handleCommandVerb(rest);
  }
  else if (verb == "set") {
    int sp2 = rest.indexOf(' ');
    if (sp2 == -1) return;
    String key = rest.substring(0, sp2);
    String val = rest.substring(sp2 + 1);
    handleSetPair(key, val.toFloat());
  }
  else if (verb == "jog") {
    stopAuto();
    startJog(rest.toInt());
  }
  else if (verb == "step") {
    stopAuto();
    long n = rest.toInt();
    long target = fasPos() + n;
    commandTarget(target);
    mode = MOVE_TO;
  }
  else if (verb == "move") {
    stopAuto();
    startMoveTo(rest.toInt());
  }
  else if (verb == "speed") {
    float v = rest.toFloat();
    if (v >= 5 && v <= 500) manualSpeedMmS = v;
  }
  else if (verb == "ms") {
    int v = rest.toInt();
    if (v >= 200 && v <= 51200) applyMicrostep(v);
  }
}

void serialReadLoop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialBuf.length() > 0) {
        processSerialLine(serialBuf);
        serialBuf = "";
      }
    } else if (serialBuf.length() < 200) {
      serialBuf += c;
    }
  }
}

// ---------- AUTO MODE SUPERVISOR ----------
// Called every loop when autoMode is on. Decides which underlying mode should
// be running and recovers from failures. Deliberately does NOT change any
// swing-up or balance logic — it only starts/stops them.
void serviceAuto() {
  if (!autoMode) return;
  if (mode == ESTOP || mode == HOMING) return;   // don't fight these
  if (!homed) return;                            // need calibration first

  unsigned long nowMs = millis();
  bool nearUpright = fabs(theta) < UPRIGHT_WINDOW;
  bool limitHit = (digitalRead(LIMIT_L) == LOW) || (digitalRead(LIMIT_R) == LOW);

  // --- Any phase: if we're jammed against a limit switch, recenter first ---
  if (limitHit && autoPhase != A_RECENTER) {
    hardStopStepper();
    // Recenter fast — this is dead time in the swing-up cycle, so get it over
    // with. Uses recenterSpeed, not the (slower) manual jog slider speed.
    fasMoveTo(cartCenter, recenterSpeed);
    mode = MOVE_TO;
    autoPhase = A_RECENTER;
    autoPhaseStartMs = nowMs;
    return;
  }

  switch (autoPhase) {

    case A_NONE:
      // Fresh start — decide based on where the pendulum currently is.
      if (nearUpright) { startBalance(true); autoPhase = A_BALANCING; }
      else             { startSwingUp();     autoPhase = A_SWINGING; }
      autoPhaseStartMs = nowMs;
      break;

    case A_SWINGING:
      // The SWING_UP -> BALANCE handoff happens in the control block. If it
      // fired, mode will be BALANCE; follow it.
      if (mode == BALANCE) {
        autoPhase = A_BALANCING;
        autoPhaseStartMs = nowMs;
      }
      // If swing-up somehow got dropped (abort, stop), restart it.
      else if (mode != SWING_UP) {
        startSwingUp();
        mode = SWING_UP;
      }
      break;

    case A_BALANCING:
      // Balance aborts by calling goIdle(), so mode leaving BALANCE means
      // the catch failed. Recenter before trying again — otherwise cart drift
      // accumulates across attempts and walks us into a limit switch.
      if (mode != BALANCE) {
        autoCatchAttempts++;
        // Safety: if we keep failing, something is wrong (bad gains, wrong
        // sign, mechanical issue). Stop rather than cycling indefinitely.
        if (autoCatchAttempts >= AUTO_MAX_ATTEMPTS) {
          Serial.println("AUTO: too many failed catches, stopping. Check gains.");
          stopAuto();
          goIdle();
          break;
        }
        long offCenter = labs(fasPos() - cartCenter);
        if (offCenter > recenterDeadband) {
          fasMoveTo(cartCenter, recenterSpeed);
          mode = MOVE_TO;
          autoPhase = A_RECENTER;
          autoPhaseStartMs = nowMs;
        } else {
          autoPhase = A_SETTLE;
          autoSettleUntilMs = nowMs + 400;   // let the pendulum fall clear
        }
      }
      break;

    case A_SETTLE:
      // Brief pause after a failed catch so we don't immediately re-trigger
      // on the pendulum still being near the top.
      if (nowMs >= autoSettleUntilMs) {
        startSwingUp();
        mode = SWING_UP;
        autoPhase = A_SWINGING;
        autoPhaseStartMs = nowMs;
      }
      break;

    case A_RECENTER:
      // Wait for the recenter move to finish (or time out), then resume.
      if ((stepper && !stepper->isRunning()) || (nowMs - autoPhaseStartMs > 4000)) {
        if (nearUpright) { startBalance(true); autoPhase = A_BALANCING; }
        else             { startSwingUp();     mode = SWING_UP; autoPhase = A_SWINGING; }
        autoPhaseStartMs = nowMs;
      }
      break;
  }
}

void startAuto() {
  autoMode = true;
  autoPhase = A_NONE;
  autoCatchAttempts = 0;
  autoPhaseStartMs = millis();
}

void stopAuto() {
  autoMode = false;
  autoPhase = A_NONE;
}

// ---------- SETUP ----------
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n--- Pendulum v3 boot (serial-only mode) ---");

  pinMode(PUL_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENA_PIN, OUTPUT);
  pinMode(ENC_PIN, INPUT);
  pinMode(LIMIT_L, INPUT_PULLUP);
  pinMode(LIMIT_R, INPUT_PULLUP);
  Serial.println("Pins configured");

  setEnabled(true);

  // Stepper — FastAccelStepper with hardware step generation
  userMaxSpeed = MAX_SPEED_STEPS;
  engine.init();
  stepper = engine.stepperConnectToPin(PUL_PIN);
  if (stepper) {
    stepper->setDirectionPin(DIR_PIN, !dirInvert);
    // Enable pin is controlled manually via setEnabled() (see below), NOT by
    // FastAccelStepper, so E-STOP and enable/disable commands work directly.
    stepper->setAcceleration((uint32_t)MAX_ACCEL_STEPS);
    Serial.println("FastAccelStepper ready (hardware step generation)");
  } else {
    Serial.println("ERROR: FastAccelStepper failed to connect to STEP pin!");
  }

  // Encoder ISR — attach after everything else is initialized
  attachInterrupt(digitalPinToInterrupt(ENC_PIN), encISR, CHANGE);
  Serial.println("Encoder ISR attached. Ready for commands over serial.");

  lastEncodeUs  = micros();
  lastControlUs = micros();
}

// ---------- MAIN LOOP ----------
void loop() {
  // Read any incoming serial commands
  serialReadLoop();

  // Hard limit switch enforcement
  checkLimits();

  // Homing state machine (runs every loop for fast switch response)
  if (mode == HOMING) serviceHoming();

  // Auto-mode supervisor — keeps swing-up/balance cycling and recovers
  // from limit hits. Runs every loop so it reacts immediately.
  serviceAuto();

  // NOTE: no stepper.run() needed — FastAccelStepper generates steps via
  // hardware timers in the background. The loop only sets targets/velocities.

  unsigned long now = micros();

  // Encoder update at 200Hz
  if (now - lastEncodeUs >= ENCODE_PERIOD_US) {
    updateAngle();
  }

  // Control update at 200Hz
  if (now - lastControlUs >= CONTROL_PERIOD_US) {
    float dt = (now - lastControlUs) / 1e6f;
    lastControlUs = now;

    switch (mode) {
      case BALANCE:
        controlPID(dt);
        // Normal abort: pendulum fell past the recoverable window.
        if (fabs(theta) > BALANCE_ABORT) { hardStopStepper(); goIdle(); }
        // Runaway abort: if the pendulum is spinning fast, we're not balancing
        // at all — we're driving it around. Stop immediately regardless of angle.
        else if (fabs(omega) > SPIN_ABORT_OMEGA) {
          Serial.println("ABORT: runaway spin detected in balance.");
          hardStopStepper();
          goIdle();
        }
        break;

      case SWING_UP:
        controlSwingUp(dt);
        // Hand off to balance only when the pendulum is BOTH near upright AND
        // rotating slowly enough to actually catch. Crossing vertical at high
        // omega means it's just passing through — let swing-up keep working and
        // catch it on a slower pass.
        if (fabs(theta) < UPRIGHT_WINDOW && fabs(omega) < catchOmega) {
          pidIntegral = 0;
          currentCmdVel = 0;
          mode = BALANCE;
        }
        break;

      case MOVE_TO:
        if (stepper && !stepper->isRunning()) goIdle();
        break;

      default:
        break;
    }
  }

  // Broadcast state every 100ms
  static unsigned long lastBroadcast = 0;
  if (millis() - lastBroadcast > 100) {
    lastBroadcast = millis();
    broadcastState();
  }
}
