# tuner — laptop-side supervisory software for the inverted pendulum autotuner.
#
# Layers (see AUTOTUNER_HANDOFF.md section 4):
#   transport.py  — serial port handling: reader thread, line framing, reconnect
#   protocol.py   — parsing S{} telemetry / E{} events / free-text diagnostics
#   config.py     — every user-adjustable setting in one place
#
# Phase 0 entry point: phase0.py in the project root (read-only logger).
