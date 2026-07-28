# Pendulum carrier board — fab package

A carrier PCB that replaces the breadboard/flying-lead wiring: it sockets
the ESP32-S3 DevKitC and the TMC2209, and brings every rig connection out
to a keyed JST-XH connector.

Exported from Fusion (hub `Raid Zero`, project `Shared CAMS`) on
2026-07-28.

## The two archives

| File | What it is | Use it for |
|---|---|---|
| `JLCPCB_pendulum_carrier_FINAL.zip` | Flat gerber + drill set (11 files, no folders) | **Upload this one to JLCPCB.** Fab houses want a flat archive |
| `PCB v3_2026-07-28 checked.zip` | Full CAM export: the same gerbers plus ODB++ (`CAMOutputs/ODBFiles/`) and assembly outputs (BOM + pick-and-place) | Assembly service, BOM reference, archival |

The gerber and drill files are **byte-identical between the two archives**
(verified by hash, 2026-07-28) — the JLCPCB zip is the fab subset of the
same export, not a different revision of the board.

> **Version naming is inconsistent — check before ordering.** The archive
> is named `PCB v3`, but the Fusion export inside identifies the board as
> **`PCB v4`** (`Assembly/PCB v4.txt`, `PnP_PCB v4_front.txt`, exported
> 2026-07-28 12:28). Confirm which revision this actually is before
> spending money on a fab run.

## What's on the board

Sockets for the two modules — `ESP32S3_DEVKITC` (U1) and a `TMC2209`
socket (U2) — plus:

- **Rig I/O on keyed JST-XH connectors:** `MOTOR` 4-pin (J2), `ENCODER`
  3-pin (J3), **`LIM L` 2-pin (J4)** and **`LIM R` 2-pin (J5)**
- **Power:** 12 V screw terminal (J1), 2 A PTC resettable fuse (F1),
  220 µF bulk cap (C1), P-MOS reverse-polarity protection (Q1,
  DMP4015SPS), 10 V zener (D1), ESD diode on the encoder line (D4),
  PWR + EN indicator LEDs (D2, D3)
- **Configuration jumpers:** `MS1`/`MS2` microstep select (JP2, JP3),
  `5V SEL` (JP1), buck-converter header (J9)
- **Expansion:** `I2C` (J7), `PI UART` (J6), `DIAG/IDX` (J8) — the last
  one exposes the TMC2209 diagnostic pin, which is what StallGuard
  (true stall detection) would need; see divergence #4 in
  `AUTOTUNER_HANDOFF_RETURN.md`

### Why this board matters for the current bug

As of 2026-07-27 both limit switches read dead simultaneously through
firm hand-presses while telemetry was provably live — the signature of a
shared ground or a connector backing out of a flying-lead harness. The
switches are the rig's only ground-truth position reference, and a
wandering/failing one silently corrupts homing, soft-limit placement and
every slip measurement (it cost a full day of chasing the wrong cause —
see the slip-chase row in the bug table). Moving `LIM L`/`LIM R` onto
keyed, latching JST-XH connectors removes that entire failure class.
