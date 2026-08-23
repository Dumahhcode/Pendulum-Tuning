/*
  Inverted Pendulum Controller — ESP32-S3 — v3 (FastAccelStepper)
  -----------------------------------------------------------
  Architecture:
    - FastAccelStepper: HARDWARE step generation (RMT/MCPWM) up to 200k steps/s
      -> step rate NOT limited by loop rate (fixes the 1/16 slow-speed issue)
    - Encoder via GPIO interrupt (no pulseIn blocking)
    - PID at fixed 200Hz with proper dt
    - PID output -> cart VELOCITY (steps/sec) - linear mapping
    - Soft limits (restored, Phase 1b): stop the cart a configurable margin
      inside the physical switches, recomputed at every homing so belt-slip
      drift is bounded to one homing cycle. Switches remain the hard backstop.

  Pendulum physics (from your specs):
    Rod    44g, 0.387m, uniform   I_rod    = 0.00220 kg.m^2
    Tip    22g, 0.394m, point     I_tip    = 0.00342 kg.m^2
    Total  66g, CoM @ 0.260m      I_total  = 0.00562 kg.m^2

  Mechanical:
    40T GT2 pulley  -> 80mm per rev   (corrected 2026-07-26; was wrongly
    1/16 microstep  -> 3200 steps/rev -> 40 steps/mm    documented as 32T HTD5)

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
// CORRECTED 2026-07-26: the belt is GT2 (2 mm pitch) with a 40-tooth
// pulley — NOT the 32T HTD5 previously assumed. 80 mm/rev, 40 steps/mm.
// Everything tuned in steps was unaffected; mm conversions were 2x off
// before this fix, and the LQR gains were regenerated for the true scale.
const int   PULLEY_TEETH      = 40;
const float BELT_PITCH_MM     = 2.0;
const float MM_PER_REV        = PULLEY_TEETH * BELT_PITCH_MM;   // 80 mm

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

// ---------- LQR BALANCE ----------
// Computed by lqr_gains.py from the measured physical parameters.
// Control law (all four states at once):
//   velSteps = +(Ktheta*theta + Komega*omega + Kx*xErr + Kxdot*xdot)
// theta in deg, omega in deg/s, xErr in steps from center, xdot in steps/s.
// The leading sign is PLUS — see the long note in controlLQR(). It was a
// minus until 2026-08-09 and that was the bug behind the "structural"
// balance wall. Do not "restore" it without reading that note.
//
// Unlike PID, cart position is part of the control law rather than bolted
// on, so the gains are mutually consistent and it self-centers without the
// positive-feedback risk that caused the earlier runaway.
// Regenerated 2026-07-26 for the corrected 40 steps/mm (GT2 40T) scale —
// theta/omega gains are exactly 2x the old (20 steps/mm) values.
// NOTE: these built-in defaults are the SUPERSEDED tau_v=0.05 set; the
// current baseline (tau_v=0.02 measured) is 2861.82 / 526.83 / 0.0707 /
// 2.029 and is written over serial by tuner/config.py at session start.
float lqrKtheta = 3269.3174f;   // per degree of tilt
float lqrKomega =  600.6101f;   // per deg/s of rotation
float lqrKx     =    0.070711f; // per step off center
float lqrKxdot  =    2.030989f; // per step/s of cart velocity

// Which balance controller swing-up hands off to. Toggle from the UI so you
// can A/B PID vs LQR on the same hardware without reflashing.
bool  useLQR = false;

// Swing-up tuning
float swingUpPower         = 16000.0f;     // max cart velocity (steps/sec) during swing-up
float swingUpVel           = 0.0f;         // current commanded swing-up velocity
float swingSign            = -1.0f;        // energy-pumping direction (+1 or -1). -1 corrected
                                           // the observed "cart fights the swing" behavior.

// Over-rotation limiter (2026-07-26). Swing-up used to pump UNCONDITIONALLY,
// so a missed catch went over the top and got re-fed on the way down —
// sustained circulation at 1100–1700 deg/s ("helicopter"), plus the
// back-drive slip that comes with it. Rule: a FAST pass near vertical
// means over-energized -> stop pumping and coast until the excess bleeds
// off and it approaches the top slowly enough to catch. The omega
// condition keeps normal build-up untouched: a legitimate swing reaches
// its highest point at near-zero omega and never trips this.
const float SWING_OVERTOP_THETA = 30.0f;   // deg from vertical: "near the top"
const float SWING_OVERTOP_OMEGA = 350.0f;  // deg/s: "passing fast, not apexing"
const unsigned long SWING_COAST_MS = 1200; // coast window after a fast pass
unsigned long lastOverTopMs = 0;           // 0 = no fast pass seen this swing

// Revolution counter (Josh's design, 2026-07-26) — the DEFINITIONAL
// run-off backstop behind the speed tripwire above: count consecutive
// same-direction passes through vertical; three or more IS a rotation by
// definition, whatever the speed. On detection: emit one E{"ev":"revs"}
// event and force the swing-up/damp coast timers, so even a rotation slow
// enough to duck the 350 deg/s tripwire gets starved instead of fed.
// A direction reversal down in the hanging region (a swing) resets it.
float prevThetaForRev = 0;
int   revDir = 0;
int   revCount = 0;
bool  revLatched = false;

// Active damping (Phase 1e) — the inverse of swing-up: push the cart
// AGAINST the energy-pump direction to brake the pendulum quickly between
// trials, instead of waiting a minute+ for natural decay.
float dampPower            = 12000.0f;     // max cart velocity during damping (set dapow)
const float DAMP_OMEGA_VEL = 50.0f;        // steps/s of cart velocity per deg/s of swing —
                                           // caps the effort near stillness so the cart
                                           // nudges gently instead of lurching at full power
const float DAMP_TOP_HOLD_DEG = 90.0f;     // While the rod is in the TOP half of the circle
                                           // (|theta| < 90), hold the cart still: cos(theta)
                                           // flips sign rapidly there, and with slew + filter
                                           // lag the stale pushes can FEED a rotation
                                           // (helicopter observed during damp, 2026-07-26).
                                           // In the BOTTOM half the pump direction is
                                           // constant per pass — brake at full strength.
                                           // (A first, speed-based fix froze the cart at the
                                           // bottom of big swings — exactly where damping has
                                           // the most leverage — and barely damped at all.)
const float DAMP_DONE_OMEGA  = 6.0f;       // deg/s: calm enough to call it damped
const float DAMP_DONE_THETA  = 120.0f;     // must ALSO be hanging (|theta|>120), else a
                                           // pendulum hovering near its inverted apex
                                           // (omega ~0 for ~50 ms) would false-complete
const unsigned long DAMP_TIMEOUT_MS = 30000;

// Soft limits (Phase 1b, restored from pendulum_working_swing.ino) — stop
// the cart BEFORE it reaches the physical switches, so normal operation
// (especially swing-up) never touches them. The switches remain the hard
// backstop in case the step count drifts anyway. Bounds are recomputed at
// every homing, so belt-slip drift is limited to one homing cycle.
bool  softLimitsOn = true;
long  softMargin   = 1400;                 // steps inside each switch (= 35 mm at 40 steps/mm).
                                           // Bench-measured 2026-07-26: swing-up pinned at the
                                           // fence overshoots up to ~980 steps dynamically
                                           // (600 was NOT enough — switch contact observed).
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
float spinAbortOmega       = 900.0f;       // deg/s in BALANCE/LQR -> runaway, hard abort.
                                           // Runtime-settable (set spinab, 200-2000) so the
                                           // abort path can be TESTED at a low threshold —
                                           // a hand flick can't reach 900 filtered deg/s
                                           // inside the 45-deg window (bench, 2026-07-26).
                                           // Reverts to 900 on reboot.

// ---------- VSTEP TEST HOOK (tau_v measurement, 2026-07-26) ----------
// Campaign B proved balance hits a ~250 ms wall regardless of gains; the
// prime suspect is the never-verified tau_v=50 ms cart-velocity model in
// lqr_gains.py. `vstep <vel> <ms>` measures the real thing: from rest in
// Idle, drive the commandSpeed() path (the exact path balance uses — slew
// limiter + soft limits + FAS ramp) at a constant target velocity,
// recording (micros, position, FAS ramp speed, slewed command) at every
// control tick into RAM; then brake, dump the buffer over serial while
// idle, and emit vstep/vstep_end events around the dump. The tick
// timestamps double as the effective-control-rate measurement (nominal
// 200 Hz, observed ~140-160 — the dt gaps say why). vel=0 is allowed
// un-homed: it commands no motion and measures tick timing only.
// `c vdump` re-prints the last buffer (e.g. after a limit abort).
const int VSTEP_MAX = 700;              // ~4 s of samples at the real tick rate
uint32_t vsUs[VSTEP_MAX];               // micros() at each control tick
int32_t  vsPos[VSTEP_MAX];              // fasPos()
int32_t  vsFasVel[VSTEP_MAX];           // FAS ramp speed, steps/s (signed)
int32_t  vsCmdVel[VSTEP_MAX];           // slew-limited command, steps/s
int      vsN = 0;
float    vsTarget = 0;
unsigned long vsDriveMs = 0;
unsigned long vsStartMs = 0;

// ---------- STATE ----------
enum Mode { IDLE, JOG, MOVE_TO, HOMING, SWING_UP, BALANCE, LQR, DAMP, VSTEP, ESTOP };
Mode mode = IDLE;

bool  motorEnabled = true;
bool  dirInvert    = false;   // flipped default (was true)

// Raw limit-switch positions captured during homing. Used for the Center
// button, the position visualization, and (since Phase 1b) the soft-limit
// window. The physical switches remain the hard backstop.
long  limLeftPos  = 0;
long  limRightPos = 0;
long  cartCenter  = 0;
bool  homed       = false;

float manualSpeedMmS = 150.0;   // jog/move speed slider value (mm/sec)

// ---------- HEARTBEAT WATCHDOG (Phase 1c) ----------
// When armed, the laptop must send 'c hb' more often than the timeout or
// the rig stops itself. This is what makes unattended operation safe: if
// the laptop program crashes, the USB cable drops, or Windows sleeps, the
// rig goes idle within a second instead of continuing its last command
// forever (FastAccelStepper generates steps in hardware — without this, a
// dead laptop means the last commanded velocity runs indefinitely).
// Disarmed by default so manual/browser-UI use is unaffected. Single-shot:
// firing disarms it; the laptop re-arms on reconnect.
bool          autonomyArmed        = false;
unsigned long lastHeartbeatMs      = 0;
const unsigned long HEARTBEAT_TIMEOUT_MS = 1000;

// ---------- EPISODE TRACKING (Phase 1a) ----------
// Every mode entry starts a new "episode" with a monotonically increasing
// id, echoed in telemetry ("ep") and in every E{} event line, so the laptop
// can attribute every sample and event to exactly one episode. Metrics are
// accumulated at the full 200 Hz control rate and reported once in an
// E{"ev":"episode",...} summary when the mode exits — far more robust than
// reconstructing trial quality from the lossy 10 Hz telemetry stream.
long          epId          = 0;
unsigned long epStartMs     = 0;
float         epUprightMs   = 0;   // ms with |theta| < UPRIGHT_WINDOW
float         epPeakTheta   = 0;   // max |theta| seen
float         epPeakOmega   = 0;   // max |omega| seen (spin/helicopter telltale)
double        epSumAbsTheta = 0;   // sum of |theta| per control tick
long          epN           = 0;   // control ticks accumulated
long          epPeakCartDev = 0;   // max |cart - cartCenter| in steps
bool          epCaught      = false; // episode entered via a swing-up catch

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
  // Because this is called from commandSpeed(), hitting a soft limit zeroes
  // the commanded velocity WITHOUT killing the mode: balance and swing-up
  // keep controlling while pinned at the soft edge, and can drive away from
  // it. That behavior is deliberate and is what makes swing-up survivable.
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
  if ((R && sp > 0.5f) || (L && sp < -0.5f)) {
    hardStopStepper();
    bool hitRight = (R && sp > 0.5f);
    // Slip only means something if we have a homing reference to compare to.
    long slip = 0;
    if (homed) {
      slip = fasPos() - (hitRight ? limRightPos : limLeftPos);
      if (!hitRight) slip = -slip;   // normalize: positive = count overran the cart
    }
    emitAbortLimit(hitRight ? "R" : "L", slip);
    goIdle("abort_limit");
  }

  // Soft limit: stop position moves (jog/moveTo) before they reach the
  // switches. Velocity modes are already handled by blockedDir() inside
  // commandSpeed(), which zeroes the velocity without killing the mode —
  // that lets balance keep controlling while pinned at the soft edge.
  if (softLimitsOn && homed && softMax > softMin) {
    if (mode == MOVE_TO && stepper && stepper->isRunning()) {
      long p = fasPos();
      if ((sp > 0.5f && p >= softMax) || (sp < -0.5f && p <= softMin)) {
        hardStopStepper();
        goIdle("soft_stop");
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

// ---------- EVENTS (Phase 1a) ----------
// Structured, machine-readable lines with an "E" prefix, distinct from the
// "S" telemetry prefix. Emitted at every abort, catch, homing result,
// refused command, and mode exit (episode summary). The laptop's parser
// treats any line starting with E{ as an event. Human-readable diagnostics
// (the old free-text ABORT/FAULT prints) are kept alongside.

const char* modeName(Mode m) {
  switch (m) {
    case IDLE:     return "Idle";
    case JOG:      return "Jog";
    case MOVE_TO:  return "Move";
    case HOMING:   return "Homing";
    case SWING_UP: return "Swing-up";
    case BALANCE:  return "Balance";
    case LQR:      return "LQR";
    case DAMP:     return "Damp";
    case VSTEP:    return "Vstep";
    case ESTOP:    return "E-STOP";
  }
  return "?";
}

void emitAbort(const char* reason, const char* which) {
  String e = "E{\"ev\":\"abort\",\"reason\":\"";
  e += reason;
  e += "\"";
  if (which) { e += ",\"which\":\""; e += which; e += "\""; }
  e += ",\"id\":"    + String(epId);
  e += ",\"theta\":" + String(theta, 1);
  e += ",\"omega\":" + String(omega, 1);
  e += ",\"cart\":"  + String((long)fasPos());
  e += ",\"ms\":"    + String(millis());
  e += "}";
  Serial.println(e);
}

// Limit abort with slip accounting (Phase 1d). The switches are the only
// ground-truth position reference: at the moment of contact the cart is
// physically AT limLeftPos/limRightPos. "slip" = step count minus truth =
// steps the motor was commanded but did not physically execute since the
// last homing (positive = count ran ahead of the cart). Near zero (a few
// steps of belt stretch) is healthy; hundreds of steps means a stall or
// jam skipped steps somewhere. True live stall detection is impossible
// without a cart sensor — step counts are commanded, not measured — so
// drift-at-contact plus laptop-side timeouts is the honest substitute
// until TMC2209 StallGuard (UART) is wired.
void emitAbortLimit(const char* which, long slip) {
  String e = "E{\"ev\":\"abort\",\"reason\":\"limit\",\"which\":\"";
  e += which;
  e += "\",\"slip\":" + String(slip);
  e += ",\"id\":"     + String(epId);
  e += ",\"theta\":"  + String(theta, 1);
  e += ",\"omega\":"  + String(omega, 1);
  e += ",\"cart\":"   + String((long)fasPos());
  e += ",\"ms\":"     + String(millis());
  e += "}";
  Serial.println(e);
}

void emitCatch() {
  String e = "E{\"ev\":\"catch\",\"id\":" + String(epId);
  e += ",\"theta\":" + String(theta, 1);
  e += ",\"omega\":" + String(omega, 1);
  e += ",\"cart\":"  + String((long)fasPos());
  e += ",\"ms\":"    + String(millis());
  e += "}";
  Serial.println(e);
}

void emitHomeOk() {
  String e = "E{\"ev\":\"home\",\"result\":\"ok\"";
  e += ",\"id\":"   + String(epId);
  e += ",\"cmin\":" + String(limLeftPos);
  e += ",\"cmax\":" + String(limRightPos);
  e += ",\"cctr\":" + String(cartCenter);
  e += ",\"smin\":" + String(softMin);
  e += ",\"smax\":" + String(softMax);
  e += ",\"ms\":"   + String(millis());
  e += "}";
  Serial.println(e);
}

void emitHomeFault(const char* detail) {
  String e = "E{\"ev\":\"home\",\"result\":\"fault\",\"detail\":\"";
  e += detail;
  e += "\",\"id\":" + String(epId);
  e += ",\"ms\":"   + String(millis());
  e += "}";
  Serial.println(e);
}

void emitRefuse(const char* cmd, const char* why) {
  String e = "E{\"ev\":\"refuse\",\"cmd\":\"";
  e += cmd;
  e += "\",\"why\":\"";
  e += why;
  e += "\",\"ms\":" + String(millis());
  e += "}";
  Serial.println(e);
}

// Summary of the episode that is ENDING (current `mode`); the outcome says
// why it ended. Mean |theta| = sum_abs_theta / n, computed laptop-side.
void emitEpisodeSummary(const char* outcome) {
  String e = "E{\"ev\":\"episode\",\"id\":" + String(epId);
  e += ",\"mode\":\"";
  e += modeName(mode);
  e += "\",\"outcome\":\"";
  e += outcome;
  e += "\",\"dur_ms\":"       + String(millis() - epStartMs);
  e += ",\"upright_ms\":"     + String((long)epUprightMs);
  e += ",\"peak_theta\":"     + String(epPeakTheta, 1);
  e += ",\"peak_omega\":"     + String(epPeakOmega, 1);
  e += ",\"sum_abs_theta\":"  + String((float)epSumAbsTheta, 1);
  e += ",\"n\":"              + String(epN);
  e += ",\"peak_cart_dev\":"  + String(epPeakCartDev);
  e += ",\"caught\":"         + String(epCaught ? "true" : "false");
  e += ",\"ms\":"             + String(millis());
  e += "}";
  Serial.println(e);
}

// Every mode change goes through here: emit the ending episode's summary
// (active modes only — idle/estop dwell time is not an episode), then
// start a fresh episode for the new mode.
void setMode(Mode next, const char* outcomeOfCurrent) {
  if (mode == SWING_UP || mode == BALANCE || mode == LQR ||
      mode == MOVE_TO  || mode == HOMING  || mode == DAMP ||
      mode == VSTEP) {
    emitEpisodeSummary(outcomeOfCurrent);
  }
  mode = next;
  epId++;
  epStartMs = millis();
  epUprightMs = 0;
  epPeakTheta = 0;
  epPeakOmega = 0;
  epSumAbsTheta = 0;
  epN = 0;
  epPeakCartDev = 0;
  epCaught = false;
}

// ---------- MODE TRANSITIONS ----------
void goIdle(const char* outcome) {
  setMode(IDLE, outcome);
  hardStopStepper();          // actually stop physical motion, not just change mode
  homingStep = H_NONE;
}

void goEstop() {
  setEnabled(false);
  hardStopStepper();          // cancel any pending target so re-enable doesn't restart
  setMode(ESTOP, "estop");
  homingStep = H_NONE;
}

void startJog(int dir) {
  if (dir == 0) {
    if (stepper) stepper->stopMove();   // graceful decel
    fasCmdVel = 0;
    setMode(MOVE_TO, "cmd");
    return;
  }
  // Drive toward a far target; the soft/hard limits stop the cart.
  long edge = (dir > 0) ? 1000000L : -1000000L;
  commandTarget(edge);
  setMode(MOVE_TO, "cmd");
}

void startMoveTo(long target) {
  commandTarget(target);
  setMode(MOVE_TO, "cmd");
}

void startHoming() {
  // Force a fresh homing sequence every time — belt slippage can invalidate
  // the previous calibration. If you just want to go to the stored center,
  // use the Center button instead.
  homed = false;
  homingRefPos = fasPos();
  fasMoveTo(-1000000L, 4000);            // hunt left (2x faster than before)
  homingStep = H_GO_LEFT;
  setMode(HOMING, "cmd");
}

void startBalance(bool resetIntegral) {
  if (resetIntegral) pidIntegral = 0;
  currentCmdVel = 0;                     // slew limiter starts from rest
  fasCmdVel = 0;
  setMode(BALANCE, "cmd");
}

void startSwingUp() {
  pidIntegral = 0;
  swingUpVel = 0;
  currentCmdVel = 0;                     // slew limiter starts from rest
  fasCmdVel = 0;
  lastOverTopMs = 0;                     // fresh swing: no fast pass seen yet
  revCount = 0; revLatched = false; revDir = 0;
  setMode(SWING_UP, "cmd");
}

void startLQR() {
  currentCmdVel = 0;
  fasCmdVel = 0;
  setMode(LQR, "cmd");
}

// Dump the vstep buffer. Called from Idle only — the blocking serial
// write (~700 lines, up to ~2 s at 115200) is harmless when nothing is
// being controlled. Queued heartbeats are processed by serialReadLoop()
// before the watchdog check on the next loop() pass, so an armed
// watchdog does not false-fire across the dump.
void dumpVstep() {
  Serial.print("E{\"ev\":\"vstep\",\"n\":");
  Serial.print(vsN);
  Serial.print(",\"target\":");
  Serial.print(vsTarget, 0);
  Serial.print(",\"dur\":");
  Serial.print((long)vsDriveMs);
  Serial.print(",\"ms\":");
  Serial.print(millis());
  Serial.println("}");
  uint32_t t0 = (vsN > 0) ? vsUs[0] : 0;
  for (int i = 0; i < vsN; i++) {
    Serial.print("V,");
    Serial.print(vsUs[i] - t0);
    Serial.print(',');
    Serial.print(vsPos[i]);
    Serial.print(',');
    Serial.print(vsFasVel[i]);
    Serial.print(',');
    Serial.println(vsCmdVel[i]);
  }
  Serial.println("E{\"ev\":\"vstep_end\"}");
}

void startVstep(float vel, long durMs) {
  if (mode != IDLE)  { emitRefuse("vstep", "not_idle");  return; }
  if (!motorEnabled) { emitRefuse("vstep", "disabled");  return; }
  vel = constrain(vel, -userMaxSpeed, userMaxSpeed);
  durMs = constrain(durMs, 100, 1500);
  if (vel != 0) {
    if (!homed) { emitRefuse("vstep", "not_homed"); return; }
    // Travel budget: drive distance + decel + 30% margin must fit inside
    // the soft window in the drive direction, from where the cart is NOW.
    long travel = (long)(fabsf(vel) * (durMs / 1000.0f) * 1.3f) + 600;
    long p = fasPos();
    bool fits = (vel > 0) ? (p + travel <= softMax) : (p - travel >= softMin);
    if (!fits) { emitRefuse("vstep", "travel"); return; }
  }
  vsTarget  = vel;
  vsDriveMs = durMs;
  vsN       = 0;
  currentCmdVel = 0;                     // step response starts from rest
  fasCmdVel     = 0;
  vsStartMs = millis();
  setMode(VSTEP, "cmd");
}

unsigned long lastDampTopCrossMs = 0;    // see controlDamp regime detection

void startDamp() {
  currentCmdVel = 0;                     // slew limiter starts from rest
  fasCmdVel = 0;
  // Assume the pendulum is ROTATING until proven swinging: coast for the
  // first quiet-window rather than braking blind into a possible rotation
  // (braking a rotation at 1000 deg/s tripped the spin guard on the bench).
  lastDampTopCrossMs = millis();
  setMode(DAMP, "cmd");
}

// ---------- CONTROL ----------
// LQR: full-state feedback. Weighs angle, angular velocity, cart position
// and cart velocity together with gains that are optimal for the linearized
// model. Valid near upright only — swing-up still handles getting there.
void controlLQR(float dt) {
  float xErr = (float)(fasPos() - cartCenter);   // steps from center
  float xDot = fasSpeed();                       // steps/sec

  // SIGN FIX (T3, 2026-08-09): this line used to read `velSteps = -( ... )`,
  // which made LQR drive the cart AWAY from the lean — the opposite of PID and
  // of the law lqr_gains.py actually solves for. The old comment justified the
  // minus as "matching the PID's negated-output convention", but PID's minus
  // sits in front of `err = setpoint - theta`, which ALREADY negates theta, so
  // PID's effective theta coefficient is POSITIVE:
  //     PID: velSteps = +velScale*(Kp*theta + Kd*omega)      -> toward the lean
  //     LQR (old): velSteps = -(lqth*theta + ...)            -> away from it
  // The two controllers cannot both be right. Evidence that PID was the correct
  // one: (a) lqr_gains.py's Riccati solution is K = [-4.099, -0.755, -0.0707,
  // -2.029] and the control law is u = -K*x, so the firmware gains (which are
  // |K| with the sign folded in) must be ADDED, not subtracted — feeding the
  // old law back into that same model gives an unstable pole at +17.3 rad/s;
  // (b) PID's sign was fixed on hardware years ago, LQR shipped "untested on
  // hardware"; (c) the swing-up pump direction (swingSign = -1, determined on
  // the rig) independently confirms the model's theta/cart sign convention.
  // Symptom this predicts, and which the logs show: balance survives about one
  // free-fall time constant (tau_fall 182 ms, measured median upright 202 ms)
  // regardless of gains — i.e. the ~200 ms "structural wall" of Campaigns B/C.
  //
  // Gains stay NON-NEGATIVE with this form, so the firmware clamps at
  // handleSetPair(), the Campaign B search space, and lqr_gains.py's SIGN=-1.0
  // magnitude convention all remain valid and unchanged.
  float velSteps = +( lqrKtheta * theta
                    + lqrKomega * omega
                    + lqrKx     * xErr
                    + lqrKxdot  * xDot );

  velSteps = constrain(velSteps, -MAX_SPEED_STEPS, MAX_SPEED_STEPS);
  commandSpeed(velSteps);
}

void controlPID(float dt) {
  float err = setpoint - theta;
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

  // Over-rotation limiter: register fast passes near vertical, and coast
  // (no pumping) while one happened recently — see SWING_OVERTOP_* notes.
  if (fabsf(theta) < SWING_OVERTOP_THETA
      && fabsf(omega) > SWING_OVERTOP_OMEGA) {
    lastOverTopMs = millis();
  }
  if (lastOverTopMs != 0 && millis() - lastOverTopMs < SWING_COAST_MS) {
    commandSpeed(0);
    swingUpVel = 0;
    return;
  }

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

void controlDamp(float dt) {
  // Inverse energy pump: swing-up pushes the cart WITH sign(omega*cos)
  // to add energy; damping pushes AGAINST it to remove energy. Same
  // hardware sign convention (swingSign) as swing-up, negated.
  if (!homed) { commandSpeed(0); return; }

  // Regime detection (2026-07-26, after two failed attempts — see the
  // return handoff): velocity-style damping only removes energy from
  // SWINGS. On a full ROTATION the accelerate/stop pulse per bottom pass
  // nets roughly zero or even feeds it (bench: -733 deg/s became +954 in
  // 0.7 s and tripped the spin abort). A rotation is "the rod crosses the
  // top"; while that's been seen recently, coast and let friction bleed
  // the energy below critical. Once crossings stop, it's a swing — brake
  // at full strength everywhere in the bottom half.
  if (fabsf(theta) < DAMP_TOP_HOLD_DEG) {
    lastDampTopCrossMs = millis();
    commandSpeed(0);
    return;
  }
  if (millis() - lastDampTopCrossMs < 1200) {   // ~one swing period of quiet
    commandSpeed(0);
    return;
  }

  float a = theta * (float)PI / 180.0f;
  float omegaRad = omega * (float)PI / 180.0f;

  float dir = (omegaRad * cosf(a) > 0) ? -1.0f : 1.0f;   // OPPOSITE of pump
  dir *= swingSign;
  float effort = (1.0f - cosf(a)) * 0.5f;   // 0 at top, 1 at bottom
  float mag = dampPower * effort;

  // Near stillness, full power would lurch the cart harder than the swing
  // deserves and re-inject energy — cap effort proportionally to omega.
  float cap = DAMP_OMEGA_VEL * fabsf(omega);
  if (mag > cap) mag = cap;

  commandSpeed(dir * mag);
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
        emitHomeFault("wrong_switch_right");
        goIdle("home_fault");
      } else if (moved > MAX_HOMING_STEPS) {
        Serial.println("HOMING FAULT: no switch found in max travel. Check wiring.");
        emitHomeFault("no_left_switch");
        goIdle("home_fault");
      }
      break;

    case H_GO_RIGHT:
      if (R) {
        // Success — found the right switch. Record center, and compute the
        // soft-limit window just inside the switches. Recomputed here every
        // homing, so belt-slip drift is bounded to one homing cycle.
        long pos = fasPos();
        hardStopStepper();
        limRightPos = pos;
        cartCenter = (limLeftPos + limRightPos) / 2;
        // Soft limits sit inside the physical switches by softMargin.
        softMin = limLeftPos  + softMargin;
        softMax = limRightPos - softMargin;
        homed = true;
        emitHomeOk();
        homingStep = H_TO_CENTER;
        commandTarget(cartCenter);
      } else if (L && moved > INITIAL_GRACE) {
        Serial.println("HOMING FAULT: left switch triggered during right hunt.");
        emitHomeFault("wrong_switch_left");
        goIdle("home_fault");
      } else if (moved > MAX_HOMING_STEPS) {
        Serial.println("HOMING FAULT: no right switch found.");
        emitHomeFault("no_right_switch");
        goIdle("home_fault");
      }
      break;

    case H_TO_CENTER:
      if (!stepper->isRunning()) goIdle("ok");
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
  j += ",\"catch\":" + String(catchOmega, 0);
  j += ",\"spinab\":" + String(spinAbortOmega, 0);
  j += ",\"dapow\":" + String(dampPower, 0);
  j += ",\"uselqr\":" + String(useLQR ? "true" : "false");
  j += ",\"lqth\":" + String(lqrKtheta, 1);
  j += ",\"lqom\":" + String(lqrKomega, 1);
  j += ",\"lqx\":"  + String(lqrKx, 4);
  j += ",\"lqxd\":" + String(lqrKxdot, 4);
  j += ",\"supow\":" + String(swingUpPower, 0);
  j += ",\"swsign\":" + String(swingSign, 0);
  j += ",\"enabled\":" + String(motorEnabled ? "true" : "false");
  j += ",\"homed\":"   + String(homed ? "true" : "false");
  j += ",\"limL\":"    + String(digitalRead(LIMIT_L) == LOW ? "true" : "false");
  j += ",\"limR\":"    + String(digitalRead(LIMIT_R) == LOW ? "true" : "false");
  j += ",\"armed\":" + String(autonomyArmed ? "true" : "false");
  j += ",\"ep\":" + String(epId);
  j += ",\"ms\":" + String(millis());
  j += ",\"mode\":\"";
  j += modeName(mode);
  j += "\"}";
  Serial.println(j);
}

void handleCommandVerb(const String& c) {
  // Manual mode commands cancel auto mode so the supervisor doesn't fight them.
  // Heartbeat first — it arrives at 5 Hz, everything else is occasional.
  if      (c == "hb")       lastHeartbeatMs = millis();
  else if (c == "arm")      {
    autonomyArmed = true;
    lastHeartbeatMs = millis();          // don't fire instantly on arming
    Serial.println("E{\"ev\":\"armed\"}");
  }
  else if (c == "disarm")   {
    autonomyArmed = false;
    Serial.println("E{\"ev\":\"disarmed\"}");
  }
  else if (c == "home")     startHoming();
  else if (c == "center")   {
    if (homed) { commandTarget(cartCenter); setMode(MOVE_TO, "cmd"); }
    else       emitRefuse("center", "not_homed");
  }
  else if (c == "swing")    {
    // Refuse loudly instead of entering a Swing-up mode that silently does
    // nothing forever (controlSwingUp bails when !homed — bench-proven trap).
    if (homed) startSwingUp();
    else       emitRefuse("swing", "not_homed");
  }
  else if (c == "balance")  startBalance(true);
  else if (c == "lqr")      startLQR();
  else if (c == "damp")     {
    if (homed) startDamp();
    else       emitRefuse("damp", "not_homed");
  }
  else if (c == "uselqr")   useLQR = !useLQR;
  else if (c == "idle")     goIdle("cmd_idle");
  else if (c == "enable")   { setEnabled(true); if (mode == ESTOP) goIdle("enabled"); }
  else if (c == "disable")  setEnabled(false);
  else if (c == "estop")    goEstop();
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
  else if (c == "vdump")    {
    if (mode == IDLE) dumpVstep();
    else              emitRefuse("vdump", "not_idle");
  }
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
  else if (key == "lqth") lqrKtheta = constrain(val, 0.0f, 20000.0f);
  else if (key == "lqom") lqrKomega = constrain(val, 0.0f, 5000.0f);
  else if (key == "lqx")  lqrKx     = constrain(val, 0.0f, 5.0f);
  else if (key == "lqxd") lqrKxdot  = constrain(val, 0.0f, 20.0f);
  else if (key == "smargin") {
    softMargin = (long)constrain(val, 0.0f, 5000.0f);
    // Re-derive the window immediately if we're homed, so a margin change
    // takes effect without waiting for the next homing.
    if (homed) { softMin = limLeftPos + softMargin; softMax = limRightPos - softMargin; }
  }
  else if (key == "spinab") spinAbortOmega = constrain(val, 200.0f, 2000.0f);
  else if (key == "dapow") dampPower = constrain(val, 500.0f, 40000.0f);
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
    startJog(rest.toInt());
  }
  else if (verb == "step") {
    long n = rest.toInt();
    long target = fasPos() + n;
    commandTarget(target);
    setMode(MOVE_TO, "cmd");
  }
  else if (verb == "move") {
    startMoveTo(rest.toInt());
  }
  else if (verb == "vstep") {
    int sp2 = rest.indexOf(' ');
    float vel = ((sp2 == -1) ? rest : rest.substring(0, sp2)).toFloat();
    long dur = (sp2 == -1) ? 400 : rest.substring(sp2 + 1).toInt();
    startVstep(vel, dur);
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

// ---------- SETUP ----------
void setup() {
  // T2 (2026-07-26): software TX buffer. Without it, HardwareSerial
  // writes block once the 128-byte hardware FIFO fills — and the
  // ~550-byte telemetry line at 115200 baud stalled loop() ~36 ms per
  // 10 Hz frame (measured with vstep 0: 138 Hz effective control, gaps
  // on a 101 ms grid). 2048 bytes holds several telemetry lines +
  // events; println() now returns immediately and the UART drains in
  // the background. Must be called BEFORE Serial.begin().
  Serial.setTxBufferSize(2048);
  Serial.begin(115200);
  delay(200);
  Serial.println("\n--- Pendulum v3 boot (serial-only mode, T3: LQR sign fix) ---");
  Serial.println("E{\"ev\":\"boot\",\"fw\":\"1a\"}");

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

  // Heartbeat watchdog (Phase 1c) — checked every loop, before anything
  // else, so a silent laptop stops the rig within HEARTBEAT_TIMEOUT_MS.
  if (autonomyArmed && millis() - lastHeartbeatMs > HEARTBEAT_TIMEOUT_MS) {
    autonomyArmed = false;   // single-shot: no event spam, laptop re-arms
    String e = "E{\"ev\":\"watchdog\",\"ms\":" + String(millis()) + "}";
    Serial.println(e);
    goIdle("watchdog");
  }

  // Hard limit switch enforcement
  checkLimits();

  // Homing state machine (runs every loop for fast switch response)
  if (mode == HOMING) serviceHoming();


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

    // Revolution counter — see its globals for the design. Runs every
    // control tick regardless of mode.
    {
      bool crossedTop = (theta * prevThetaForRev < 0.0f)
                        && fabsf(theta) < 90.0f;
      if (crossedTop) {
        int d = (omega > 0) ? 1 : -1;
        if (d == revDir) revCount++;
        else { revDir = d; revCount = 1; }
        if (revCount >= 3) {
          if (!revLatched) {
            revLatched = true;
            String e = "E{\"ev\":\"revs\",\"n\":" + String(revCount);
            e += ",\"omega\":" + String(omega, 1);
            e += ",\"id\":" + String(epId);
            e += ",\"ms\":" + String(millis());
            e += "}";
            Serial.println(e);
          }
          // Starve the rotation: force both coast timers, whatever mode.
          lastOverTopMs = millis();
          lastDampTopCrossMs = millis();
        }
      }
      // A genuine swing reverses direction down in the hanging region —
      // that resets the lap count.
      if (fabsf(theta) > 120.0f && revDir != 0
          && omega * (float)revDir < -50.0f) {
        revCount = 0;
        revLatched = false;
        revDir = 0;
      }
      prevThetaForRev = theta;
    }

    // Episode accumulators (Phase 1a) — updated at the full 200 Hz control
    // rate so the episode summary reflects everything, not a 10 Hz sample.
    // DAMP included (added 2026-07-26): its episodes previously carried no
    // metrics, which is how a damp-mode misbehavior went unseen in the logs.
    if (mode == BALANCE || mode == LQR || mode == SWING_UP || mode == DAMP) {
      float at = fabsf(theta);
      if (at > epPeakTheta) epPeakTheta = at;
      float ao = fabsf(omega);
      if (ao > epPeakOmega) epPeakOmega = ao;
      epSumAbsTheta += at;
      epN++;
      if (at < UPRIGHT_WINDOW) epUprightMs += dt * 1000.0f;
      long dev = labs(fasPos() - cartCenter);
      if (dev > epPeakCartDev) epPeakCartDev = dev;
    }

    switch (mode) {
      case LQR:
        controlLQR(dt);
        if (fabs(theta) > BALANCE_ABORT) {
          hardStopStepper();
          emitAbort("angle", NULL);
          goIdle("abort_angle");
        }
        else if (fabs(omega) > spinAbortOmega) {
          Serial.println("ABORT: runaway spin detected in LQR.");
          hardStopStepper();
          emitAbort("spin", NULL);
          goIdle("abort_spin");
        }
        break;

      case BALANCE:
        controlPID(dt);
        // Normal abort: pendulum fell past the recoverable window.
        if (fabs(theta) > BALANCE_ABORT) {
          hardStopStepper();
          emitAbort("angle", NULL);
          goIdle("abort_angle");
        }
        // Runaway abort: if the pendulum is spinning fast, we're not balancing
        // at all — we're driving it around. Stop immediately regardless of angle.
        else if (fabs(omega) > spinAbortOmega) {
          Serial.println("ABORT: runaway spin detected in balance.");
          hardStopStepper();
          emitAbort("spin", NULL);
          goIdle("abort_spin");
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
          emitCatch();
          setMode(useLQR ? LQR : BALANCE, "catch");
          epCaught = true;   // the new balance episode began with a catch
        }
        break;

      case DAMP: {
        controlDamp(dt);
        // Runaway guard — but ONLY while actively braking. During the
        // coast phase the cart is parked and cannot drive anything; a
        // post-fall pendulum naturally exceeds 900 deg/s under gravity
        // (bench: spin aborts fired with peak_cart_dev=0). Helicopter
        // requires drive, so the guard requires commanded motion.
        if (fabs(omega) > spinAbortOmega && fabsf(currentCmdVel) > 500.0f) {
          Serial.println("ABORT: runaway spin detected in damp.");
          hardStopStepper();
          emitAbort("spin", NULL);
          goIdle("abort_spin");
          break;
        }
        static int dampCalm = 0;
        // Done = calm AND hanging. Both matter: omega alone is ~0 at the
        // apex of a near-inverted swing too (see DAMP_DONE_THETA note).
        if (fabs(omega) < DAMP_DONE_OMEGA && fabs(theta) > DAMP_DONE_THETA) {
          dampCalm++;
        } else {
          dampCalm = 0;
        }
        // 40 ticks (~200 ms) of sustained calm: longer than the ~50 ms
        // near-zero-omega window at the turning points of a small residual
        // swing, so damping keeps working down to genuine near-stillness
        // instead of quitting at ~10 degrees of sway.
        if (dampCalm >= 40) {
          dampCalm = 0;
          goIdle("damped");
        } else if (millis() - epStartMs > DAMP_TIMEOUT_MS) {
          dampCalm = 0;
          goIdle("damp_timeout");
        }
        break;
      }

      case VSTEP: {
        // Record BEFORE acting, so sample[0] is the pre-step baseline.
        if (vsN < VSTEP_MAX) {
          vsUs[vsN]     = now;
          vsPos[vsN]    = (int32_t)fasPos();
          vsFasVel[vsN] = stepper
              ? (int32_t)(stepper->getCurrentSpeedInMilliHz() / 1000) : 0;
          vsCmdVel[vsN] = (int32_t)currentCmdVel;
          vsN++;
        }
        unsigned long el = millis() - vsStartMs;
        if (el < vsDriveMs) {
          commandSpeed(vsTarget);        // the exact path balance drives
        } else {
          commandSpeed(0);
          bool stopped = fabsf(currentCmdVel) < 1.0f
                         && (!stepper || !stepper->isRunning());
          if (stopped || el > vsDriveMs + 2000 || vsN >= VSTEP_MAX) {
            goIdle("done");
            dumpVstep();
          }
        }
        break;
      }

      case MOVE_TO:
        if (stepper && !stepper->isRunning()) goIdle("done");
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
