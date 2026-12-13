# Mazda safety: what we changed, and what to look at

For a panda safety reviewer who has not seen this fork. It covers the Mazda safety mode in opendbc
and the panda firmware it needs, measured against sunnypilot's upstream (opendbc `0d7c75aa18`,
panda `bb6cef0d`).

Upstream's Mazda mode is about 100 lines: torque steering on the LKAS message, and cruise buttons.
Ours adds two ways of doing longitudinal control, an angle-steering EPS, and some stock-mode
changes. Each addition sits behind its own safety param bit and lives in its own file, so you can
review one at a time.

| Bit | File | What it adds | On cars? |
|---|---|---|---|
| none | `modes/mazda.h` | the stock mode, with the changes listed below | yes |
| `EPS_HW` (2) | `modes/mazda.h` | a larger torque envelope, measured on the 2022 EPS | yes, every Mazda |
| `RADAR_RACE` (8) | `modes/mazda_race.h` + panda `race*.h` | longitudinal with the stock radar left on | yes, alpha |
| `PCM_HOLD` (16) | panda `race_bus_hold.h` | a bus hold the Mitsubishi PCM needs | yes, with the race |
| `LONG` (1) | `modes/mazda_teardown.h` | longitudinal with the radar switched off over UDS | yes, alpha |
| `ANGLE` (64) | `modes/mazda_angle.h` | angle steering on a modified EPS firmware | yes, opt-in |
| `RACE_PROBE` (32) | panda `race_probe.h` | race timing calibration on the bench | no car code sets it |

`LONG` and `RADAR_RACE` exclude each other: with both bits set, neither runs. `mazda_common.h` holds
what the files share.

## Core changes (every brand)

- `safety.h`: an rx check not seen yet is reported invalid only once the 1 s mode transition is
  over, the same allowance the relay check gets. Controls stay blocked either way.
- MADS button state starts as `MADS_BUTTON_UNAVAILABLE` in both copies.
- New hooks, NULL in every other mode:
  - `race_slot` / `race_build`: the panda replaces one stock frame by sending the next counter value
    ahead of the stock sender (details below).
  - `shadow_slot` / `shadow_build`: the panda sends a modified copy right after each frame of a stock
    sender whose frame has no counter.
  - `rx_unchecked`: the mode sees messages that are not rx checks.

  Both safety copies evaluate the slot and build hooks, and a frame goes out only when they agree.

## Stock-mode changes (no bits)

- The camera's LKAS frames (0x243, 0x440) are forwarded whenever openpilot is not steering, so stock
  lane keeping keeps working. Upstream blocks them statically.
- Gas counts as pressed above 32 (of 4095) and stays pressed down to 16. Upstream counts any nonzero
  value. A foot resting on the pedal reads 4 to 20.
- The MADS button is MRCC ON, or with the sunnypilot param set, the physical TJA button.
  openpilot can never press TJA itself. With the TJA param it may send one exact MRCC-off press.
- `EPS_HW`: max torque 1320 instead of 800, driver multiplier 15 instead of 1. Rates are weighted
  where the EPS's torque map flattens out (`mazda_flat_span`).

## Radar race (`RADAR_RACE`)

The radar sends CRZ_INFO (0x21B) every 20 ms. The PCM (engine computer) and the brake ECU both
drop any frame whose counter repeats the last one. Right after each radar frame, the panda sends
the same frame with the next counter and openpilot's accel spliced in. Both ECUs take ours and drop
the radar's next frame as a repeat. The radar stays on and keeps its own AEB.

openpilot's CRZ_INFO is never sent as it is. The panda keeps it, and `mazda_race_build` makes each
race frame from it and the radar's latest frame:

- Everything except the accel and openpilot's standstill bits is the radar's: ACC_ACTIVE, status,
  and its own hold.
- The panda races only while controls are allowed, the radar reports ACC active, and openpilot's
  request is in range.
- A request older than 60 ms (openpilot has gone quiet while controls are still allowed) keeps the
  race going for up to 1 s while moving, with min(openpilot, radar). At a standstill it keeps going
  until controls drop, with min(openpilot, radar, -0.6) and the hold bits set.
- Under the driver's gas, braking is capped at the radar's own braking, which is none if the radar isn't braking.
- **Emergency:** the radar's AEB rides in this same frame, and the brake ECU reads it. Any radar
  frame that is not the known ACC-only pattern (`mazda_radar_frame_acc_only`) counts as an
  emergency. The race frame then keeps every byte of the radar's frame, with the harder of the two
  accels.
- The checksum is the radar's own, moved by the bytes that changed.

The panda side (`race.h`, `race_timing.h`, `race_hw.h`) sends the race frame from a dedicated FDCAN
TX buffer as soon as the radar's frame is received. On the car, ours ends about 0.43 ms after the radar's. With `PCM_HOLD`, the Mitsubishi PCM, which reads
its buffer on its own 20 ms clock, needs one more thing: when a read could land between the radar's
frame and ours, the panda holds the bus with extended-ID frames until the PCM's own burst starts
(`race_bus_hold.h`).

The dash lead (`shadow_build`, 0x21C) copies the radar's CRZ_CTRL with openpilot's lead put in. It
does this only while controls are allowed and the radar shows cruise active. Every other bit,
including the radar's warnings, is the radar's.

Frames that go out without passing `safety_tx_hook`:

| Frame | Built by | Checked by |
|---|---|---|
| race frame (0x21B) | `mazda_race_build` | both safety copies |
| dash lead copy (0x21C) | `mazda_shadow_build` | both safety copies |
| hold frames (`0x21A << 18`, extended) | panda `race_hold_frame` | **nothing** (see 1) |

## Radar teardown (`LONG`)

openpilot sends UDS DiagnosticSessionControl to the radar (0x764). The programming session silences
it, and openpilot then sends the radar's frames itself, on both sides of the harness. The panda pins
every replaced radar frame to a captured pattern, checks the accel like any longitudinal port, and
takes cruise state from PEDALS because CRZ_CTRL is gone. **The radar's AEB is off while it is
silenced.** The camera's AEB (0x25D) is never touched in any mode.

## Angle EPS (`ANGLE`)

The EPS runs our own firmware and takes angle frames on 0x243. The panda allows:

- only well-formed frames, within upstream's vehicle-model angle limits, a 250 deg/s rate cap and the
  EPS's absolute cap;
- DRIVE only on fresh EPS feedback (0x6B2), from a firmware build and calibration it knows (0x6B3),
  with a fresh wheel angle and speed;
- never a repeated counter;
- after openpilot stops, a STANDBY frame only, for at most 100 ms or until the camera's next frame.

The EPS's telemetry is read through `rx_unchecked`: when it is missing, DRIVE stays out, but the mode
stays valid. The protocol is in `mazda-eps-angle-m1.md`.

## What looks off

Found while writing this up. Nothing is fixed yet except two comments.

1. **Hold frames bypass safety.** The panda driver builds them from the slot's `hold_addr`, and nothing
   in safety approves, counts or limits them: up to 24 frames, holding the bus for up to 4 ms, each
   time a hold runs. The safety mode should build or approve them (as with the shadow copy), or at
   least check at init that the ID is extended and appears in no rx check or tx list.
2. **The hold delays every frame above 0x21A** on the powertrain bus while it runs, and transmit pause
   is off on that bus. We count hold hits and misses, but we have not listed which ECUs' frames wait,
   or how much delay their receivers tolerate.
3. **The race keeps openpilot's accel during a gas press.** Upstream allows only the inactive value
   while gas is pressed (`get_longitudinal_allowed`). We cap braking at the radar's own request and
   let positive accel through, relying on the PCM's own pedal arbitration (taken from its firmware).
   This departs from the common rule on purpose, and needs saying out loud.
4. **AEB under the race depends on the panda.**
   - The ACC-only pattern comes from the Mazda 6 radar's firmware and 81 h of logs; the CX-5 radar's
     firmware was not available.
   - A missed race frame costs the brake ECU one radar frame (20 ms).
   - The CRZ_INFO rx check uses a checksum verified only on ACC frames. If emergency frames sum
     differently, the check fails and controls drop, and the radar's frames then go through untouched.
     That is safe, but openpilot would disengage during AEB. An emergency capture would settle it.
5. **There is no timeout at a standstill.** With openpilot quiet, the race holds the car stopped for as
   long as controls stay allowed. That is intended, but the exits (brake, cancel, controls lost, mode
   change) should be listed and tested together.
6. **Teardown sends UDS from the car's safety mode at any time.** That includes the programming session,
   which turns the radar's AEB off, while driving. Upstream's radar disables (`disable_ecu`)
   run before the car's mode is set, in ELM327 mode. The relay check is also off for every replaced
   radar address, so the panda would not notice the radar coming back while openpilot sends its frames ("carstate enforces single
   ownership").
7. **`EPS_HW` is on for every Mazda**, with 1.65x upstream's max torque. The EPS measurements behind it
   belong next to the code.
8. **The bench probe ships in the car firmware.** It changes only timing, and only when the slot allows
   probing, but it has no business in a car build.
9. Out of scope here, but in the same opendbc branch: Volkswagen MEB changes. They should be split out
   before any review.
10. Fixed: the race frame comment said "4 ms after the radar's frame"; the slot's delay is 0.

## How it is checked

- `opendbc/safety/tests/test_mazda.py` and `test_mazda_angle.py`; panda `tests/test_race.py`.
- 100% line and branch coverage on every Mazda file; MISRA clean (`tests/misra/test_misra.sh`).
- The file split was checked as a pure move:
  - opendbc: every libsafety call made by the Mazda and default safety tests, plus a seeded fuzz over
    all 64 param values, each with and without the TJA param (3.49 M calls), returns the same value and leaves the same
    state as before.
  - panda: the preprocessed firmware has the same top-level definitions, token for token.
