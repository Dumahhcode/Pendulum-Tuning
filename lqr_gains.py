#!/usr/bin/env python3
"""
LQR gain calculator for the inverted pendulum cart.

Computes the four balance gains from the physical parameters of the build.
Run this again if you change the pendulum (different rod, added tip mass,
different pulley) and paste the new gains into the firmware.

Requires:  pip install numpy scipy control
Run:       python3 lqr_gains.py
"""

import numpy as np
from scipy.linalg import solve_continuous_are

# ============================================================
# PHYSICAL PARAMETERS — measured from the actual build.
# Change these if the hardware changes.
# ============================================================

m_rod = 0.044      # rod mass, kg
L_rod = 0.387      # rod length, m
m_tip = 0.022      # tip mass, kg
r_tip = 0.394      # tip mass distance from pivot, m

g = 9.81           # gravity, m/s^2

# Actuator limits (from firmware)
STEPS_PER_MM = 40.0            # 3200 steps/rev / 80 mm/rev (1/16 microstep, 40T GT2)
                               # CORRECTED 2026-07-26: hardware is GT2 2mm pitch x 40T,
                               # not the 32T HTD5 previously documented.
MAX_STEPS_PER_SEC = 20000.0    # firmware speed ceiling
V_MAX = MAX_STEPS_PER_SEC / STEPS_PER_MM / 1000.0   # m/s

# ============================================================
# DERIVED PENDULUM PROPERTIES
# ============================================================

m_total = m_rod + m_tip

# Center of mass distance from pivot
r_com = (m_rod * (L_rod / 2) + m_tip * r_tip) / m_total

# Moment of inertia about the pivot
#   uniform rod about end: (1/3) m L^2
#   point mass:            m r^2
I_pivot = (m_rod * L_rod**2) / 3.0 + m_tip * r_tip**2

# Effective pendulum length — the length of a simple pendulum with the
# same dynamics. This is what actually sets how fast it falls.
L_eff = I_pivot / (m_total * r_com)

# Natural fall time constant — how long you have to react.
tau_fall = np.sqrt(L_eff / g)

print("=" * 60)
print("PENDULUM PROPERTIES")
print("=" * 60)
print(f"  total mass          {m_total*1000:8.1f} g")
print(f"  center of mass      {r_com*1000:8.1f} mm from pivot")
print(f"  moment of inertia   {I_pivot:8.6f} kg*m^2")
print(f"  effective length    {L_eff*1000:8.1f} mm")
print(f"  fall time constant  {tau_fall*1000:8.1f} ms")
print(f"  max cart speed      {V_MAX*1000:8.1f} mm/s")
print()

# ============================================================
# STATE-SPACE MODEL
#
# We control CART VELOCITY directly (that's what a stepper does),
# so the input u is commanded cart velocity in m/s.
#
# State vector:  [theta, omega, x, xdot]
#   theta = angle from upright (rad), positive = leaning one way
#   omega = angular velocity (rad/s)
#   x     = cart position from center (m)
#   xdot  = cart velocity (m/s)
#
# Linearized about upright (small angle: sin(th)~th, cos(th)~1):
#
#   theta_dot = omega
#   omega_dot = (g/L_eff)*theta - (1/L_eff)*a_cart
#   x_dot     = xdot
#   xdot_dot  = a_cart
#
# Since we command velocity, not acceleration, we model the cart as
# tracking commanded velocity quickly: a_cart ~ (u - xdot)/tau_v
# ============================================================

tau_v = 0.02   # cart velocity tracking time constant (s).
               # MEASURED 2026-07-26 (tau_v.py / firmware vstep hook, after
               # the T2 TX-buffer fix): the plant is an accel-limited RAMP
               # (~150-180k steps/s^2 ~= 4 m/s^2), not a true first-order
               # lag — t63 scales with amplitude: 5 ms @2000 steps/s,
               # 27 ms @5000, 41 ms @10000, 60 ms @16000. For the linear
               # surrogate LQR needs, tau ~= V_typical/a_max: balance
               # corrections live at ~2000-5000 steps/s -> ~15-25 ms.
               # 0.02 replaces the old unverified 0.05 guess (2.5x too
               # pessimistic in the regime balance operates in).

A = np.array([
    [0.0,          1.0,  0.0,  0.0            ],
    [g / L_eff,    0.0,  0.0,  1.0/(L_eff*tau_v)],
    [0.0,          0.0,  0.0,  1.0            ],
    [0.0,          0.0,  0.0, -1.0/tau_v      ],
])

B = np.array([
    [0.0            ],
    [-1.0/(L_eff*tau_v)],
    [0.0            ],
    [1.0/tau_v      ],
])

# ============================================================
# COST WEIGHTS — this is the part you actually tune.
#
# Q penalizes state error. Higher = "care more about this".
# R penalizes control effort. Higher = "use gentler cart motion".
#
# The ratio between them is what matters, not absolute size.
# ============================================================

Q = np.diag([
    60.0,     # theta  — angle error. Highest priority: don't fall.
    6.0,      # omega  — angular velocity. Damps oscillation.
    2.0,      # x      — cart position. Raise to keep cart centered harder.
    1.0,      # xdot   — cart velocity. Damps cart sloshing.
])

# Control effort penalty. This is the main knob for "how aggressive".
# Raised until a few degrees of tilt no longer saturates the cart —
# a controller that is always at full speed has no authority left to
# correct with, and behaves badly on real hardware.
R = np.array([[400.0]])

# ============================================================
# SOLVE
# ============================================================

P = solve_continuous_are(A, B, Q, R)
K = np.linalg.inv(R) @ B.T @ P
K = K.flatten()

k_theta, k_omega, k_x, k_xdot = K

print("=" * 60)
print("LQR GAINS  (SI units: rad, rad/s, m, m/s  ->  m/s)")
print("=" * 60)
print(f"  k_theta  {k_theta:10.4f}")
print(f"  k_omega  {k_omega:10.4f}")
print(f"  k_x      {k_x:10.4f}")
print(f"  k_xdot   {k_xdot:10.4f}")
print()

# ============================================================
# CONVERT TO FIRMWARE UNITS
#
# Firmware works in degrees, deg/s, steps, steps/s and outputs steps/s.
# Fold the unit conversions into the gains so the firmware stays simple.
# ============================================================

DEG2RAD = np.pi / 180.0
STEPS_PER_M = STEPS_PER_MM * 1000.0

# u[m/s] = -(k_theta*th[rad] + k_omega*om[rad/s] + k_x*x[m] + k_xdot*xd[m/s])
# want:  u[steps/s] from th[deg], om[deg/s], x[steps], xd[steps/s]

# Sign convention. READ THIS BEFORE CHANGING IT — an earlier version of this
# comment is what put a sign error into the deployed controller.
#
# solve_continuous_are + K = R^-1 B^T P gives the gains for  u = -K*x , and for
# this plant every component of K comes out NEGATIVE (k_theta ~ -4.10 etc.).
# So the stabilizing law is
#     u = -K*x = +|k_theta|*theta + |k_omega|*omega + ...
# i.e. the cart moves TOWARD the lean. SIGN = -1.0 below turns the negative K
# into positive printed gains, and the firmware then ADDS them:
#     velSteps = +(Ktheta*theta + Komega*omega + Kx*x + Kxdot*xdot)
# Those two minus signs are the pair that must agree. Positive gains keep the
# firmware's constrain(val, 0, ...) clamps and the optimizer search space valid.
#
# The mistake this replaces: the old comment said the minus in the firmware's
# `velSteps = -( ... )` "matched the PID's negated-output convention". It does
# not. PID's minus sits in front of `err = setpoint - theta`, which already
# negates theta, so PID's effective theta coefficient is POSITIVE. Comparing
# the two controllers on the SHAPE of the expression instead of on the
# effective coefficient is what inverted LQR. Firmware fixed 2026-08-09.
SIGN = -1.0

g_theta = SIGN * k_theta * DEG2RAD * STEPS_PER_M   # per degree -> steps/s
g_omega = SIGN * k_omega * DEG2RAD * STEPS_PER_M   # per deg/s  -> steps/s
g_x     = SIGN * k_x                               # per step   -> steps/s
g_xdot  = SIGN * k_xdot                            # per step/s -> steps/s

print("=" * 60)
print("FIRMWARE GAINS  — paste these into pendulum_v3_serial.ino")
print("=" * 60)
print(f"float lqrKtheta = {g_theta:12.4f}f;   // per degree of tilt")
print(f"float lqrKomega = {g_omega:12.4f}f;   // per deg/s of rotation")
print(f"float lqrKx     = {g_x:12.6f}f;   // per step off center")
print(f"float lqrKxdot  = {g_xdot:12.6f}f;   // per step/s of cart velocity")
print()

# ============================================================
# SANITY CHECKS
# ============================================================

print("=" * 60)
print("SANITY CHECK")
print("=" * 60)

# Closed-loop stability
eig = np.linalg.eigvals(A - B @ K.reshape(1, -1))
stable = np.all(eig.real < 0)
print(f"  closed-loop poles:")
for e in eig:
    print(f"     {e.real:8.3f} {e.imag:+8.3f}j")
print(f"  stable: {'YES' if stable else 'NO — something is wrong'}")
print()

# What cart speed does a small tilt demand?
for tilt_deg in (1.0, 3.0, 5.0):
    v = g_theta * tilt_deg
    pct = 100.0 * v / MAX_STEPS_PER_SEC
    flag = "  <-- SATURATES" if pct > 100 else ""
    print(f"  {tilt_deg:.0f} deg tilt  ->  {v:8.0f} steps/s  ({pct:5.1f}% of max){flag}")
print()

print("  If small tilts already saturate, raise R (gentler control).")
print("  If the cart feels sluggish, lower R or raise Q[0][0].")
print("  If the cart drifts off center, raise Q[2][2].")
print("=" * 60)
