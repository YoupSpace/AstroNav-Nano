# Design: gyro attitude (200 Hz) and staging mode

Status: draft for discussion. No firmware changes yet.

## Goals

1. Track the board's orientation from the gyro during flight, on all three axes, and log it.
2. Add a second pyro mode, `STAGING`, that ignites an upper-stage motor shortly after burnout,
   only when the rocket is still climbing and close to vertical.
3. Change nothing in how the board behaves in the existing `APOGEE` mode, and prove it with
   measurements.

Non-goals: thrust vector control, a second pyro channel, changing the 20 Hz flight logic or
the 20 Hz log rate.

## Why the current roll and pitch are not enough

The log already holds the raw gyro rates on all three axes (`gx`, `gy`, `gz`, in deg/s). The
angle columns are different:

| Column | Source today | Valid in flight? |
| --- | --- | --- |
| `roll`, `pitch` | Accelerometer: the direction of gravity (`main.cpp`, `atan2` on ax/ay/az) | No. Only at rest, when gravity is the only force |
| `yaw` | Gyro Z, added up at 20 Hz since launch (`updateYaw`) | Yes, one axis only |

Under thrust or in free fall the accelerometer does not see gravity, so `roll` and `pitch`
are meaningless after launch. Tilt from vertical depends on two axes at once, and turns do
not add up per axis independently (the order matters, more so on a spinning rocket). So the
three axes go into one quaternion.

## Part 1: attitude estimator

### Start value (on the pad)

- In `Idle`, while the board is at rest (accel magnitude within 1 ± 0.05 g and gyro calm),
  the attitude is re-set from the accelerometer every fast tick (low-pass filtered). This
  gives the start tilt relative to gravity. Yaw starts at 0.
- The gyro bias comes from the existing pad calibration (`gyroBiasX/Y/Z`).
- As soon as the board is not at rest, re-levelling stops and the gyro integration takes
  over. Re-levelling therefore never sees launch acceleration, even before launch detection
  (which needs 3 samples, 150 ms) confirms the launch.

### Integration

- Fast tick every **5 ms (200 Hz)**, with the real elapsed time measured in microseconds.
- Each tick: read one IMU frame, subtract the bias, rotate the quaternion by the exact
  rotation for that step (axis-angle increment, exact for a constant rate within the step),
  normalise.
- Outputs: tilt of the rocket's long axis (board X) from vertical, and roll, pitch and yaw
  for the log.

### When the attitude is not trusted

The attitude is marked invalid for the rest of the flight (and staging is then blocked) if:

- a gyro axis reaches its limit (above 3900 deg/s of the ±4000 deg/s range);
- a fast tick is late by more than 20 ms (a gap the integration cannot bridge);
- the IMU read fails, or the IMU is not reliable by the existing health checks;
- no at-rest start value was set before launch.

### IMU read rate

`ACCEL_CONFIG0 = 0x06` and `GYRO_CONFIG0 = 0x06` also set the IMU's internal output data rate.
Code 6 is 800 Hz on the ICM-45686 (low-noise mode only; `PWR_MGMT0 = 0x0F` puts both sensors in
low-noise mode). Reading at 200 Hz from an 800 Hz stream is fine.

## Part 2: keeping everything else undisturbed

This is the main constraint. The rules:

1. **One core, one loop.** The fast tick runs in the existing `loop()` on core 0. No second
   core: the IMU and the BMP581 share the SPI bus, and two cores using it at once is a rare,
   hard-to-reproduce failure.
2. **The 20 Hz path stays as it is.** The 50 ms sample tick keeps its own IMU read, barometer
   read, flight logic, logging and timing, line for line. The fast tick only feeds the
   attitude. (A later step may let the 20 Hz tick reuse the latest fast read; not in the first
   version.)
3. **Budget.** One IMU frame at 500 kHz SPI takes about 0.2 ms, so 200 reads per second is
   about 4% of the time. `loop()` ends with `delay(1)`, so it runs at up to ~1 kHz and has room
   for a 5 ms tick.
4. **Only where needed.** The fast tick runs in `Idle`, `Boost`, `Coast` and `Descent`. Not in
   `UsbMode`, `Calibrating`, `Landed` or `Fault`.
5. **Measured, not assumed.** New counters, printed in `[RUNTIME]` and in the flight summary:
   - `attGaps`: fast ticks more than 10 ms late;
   - `attMaxUs`: longest fast tick;
   - `loopMaxUs`: longest pass through `loop()`.
   The existing `sampleGaps` must stay 0.

### Sample counts and timing

The flight logic counts samples of the 20 Hz tick, so every count is a time. The fast tick does
not change any of them, because the flight logic stays at 20 Hz:

| Constant | Count | Time at 20 Hz |
| --- | --- | --- |
| `LAUNCH_CONFIRM_SAMPLES` | 3 | 150 ms |
| `BOOST_DECAY_CONFIRM_SAMPLES` | 3 | 150 ms |
| `APOGEE_CONFIRM_SAMPLES` (near expected) | 3 (2) | 150 ms (100 ms) |
| `APOGEE_FALLBACK_CONFIRM_SAMPLES` | 3 | 150 ms |
| `APOGEE_HOLD_SAMPLES` | 8 | 400 ms |
| `VELOCITY_WINDOW_SAMPLES` | 8 | 400 ms slope |
| `SENSOR_HISTORY_SAMPLES` | 20 | 1 s |
| `BARO_MAX_EXTRAPOLATION_SAMPLES` | 10 | 500 ms |
| `LANDING_CONFIRM_SAMPLES` (no apogee, IMU only) | 20 (60, 100) | 1 s (3 s, 5 s) |
| `SENSOR_FAILURE_LIMIT` | 5 failures per 1 s window | 5 of 20 reads |

Rules that follow from this:

- The fast tick **does not feed the sensor health counters** (`recordSensorResult`). At 200 Hz,
  5 failures in 1 s would be 5 of 200 reads instead of 5 of 20: a different, looser meaning.
  Fast-read failures get their own counter.
- The fast tick uses a **single-attempt** IMU read. The existing `readImuFrame` retries up to 4
  times with `delay(2)`, which could stall the loop for 6 ms.
- If event detection ever moves to the fast tick, every count above must be scaled (x10) or,
  better, rewritten in milliseconds. Not part of this work.

Known risk: on very long flights the log starts streaming to flash in flight (at 75% of the
RAM log, about 230 s). Flash writes stall the loop. That only matters long after any staging
event; the gap rule above marks the attitude invalid if it happens, and the log shows it.

## Part 3: staging mode

### Settings (Settings.ini and Mission Control)

| Setting | Values | Default |
| --- | --- | --- |
| `FIRE_PYRO_APOGEE` | `TRUE`, `FALSE` | `TRUE` (unchanged) |
| `FIRE_PYRO_STAGING` | `TRUE`, `FALSE` | `FALSE` |
| `STAGING_DELAY_MS` | 0 to 2000 | 0 |
| `STAGING_MAX_TILT_DEG` | 5 to 30 (hard cap 30) | 20 |

The two modes are separate and **never active together**:

- Only `FIRE_PYRO_APOGEE=TRUE`: parachute mode, exactly as today.
- Only `FIRE_PYRO_STAGING=TRUE`: staging mode. Nothing fires at apogee.
- Both `FALSE`: the pyro never fires (logging only).
- **Both `TRUE`: configuration error.** The board does not arm: it goes to `Fault` (red, fast
  blinking) and the log and serial output say `pyro_mode_conflict`. Mission Control does not let
  you select both.

Existing Settings.ini files have no `FIRE_PYRO_STAGING` line, so they keep working as today.

### LED in Idle shows the mode

You must be able to see on the pad which mode is armed:

| Mode | Idle LED |
| --- | --- |
| Parachute (`FIRE_PYRO_APOGEE`) | green breathing (as today) |
| Staging (`FIRE_PYRO_STAGING`) | green double pulse: two short pulses, then a pause |

Pyro off keeps today's Idle LED.

### Flight state Boost 2

When the upper motor lights, the board goes from `Coast` to a new state, **`Boost2`**, and back
to `Coast` at the second burnout, using the same rules as the first burn (above the launch
threshold for 3 samples; below 1.15 g for 3 samples). Only in staging mode, and only after the
staging pyro has fired. No apogee is declared while in `Boost2`.

- `Boost2` is added at the end of the state list, so the numbers of the existing states in the
  log do not change.
- LED: orange, blinking (`Boost` stays orange, solid).
- Mission Control and Mission Replay need to know the new state.

### When it fires

After burnout (the existing `Boost` to `Coast` change), the board waits `STAGING_DELAY_MS`,
then fires once if **all** of these hold at that moment:

- `PYRO_MODE=STAGING` and the pyro is enabled;
- the attitude is valid (see Part 1) and the tilt is at most `STAGING_MAX_TILT_DEG`;
- the barometer is reliable and the rocket is still climbing at least 10 m/s;
- the climb since launch is at least the minimum fire height (5 m hard floor);
- it is no later than 500 ms after the planned moment.

If any check fails, staging is **aborted for the rest of the flight** and the log says why
(`tilt`, `attitude_invalid`, `baro_unreliable`, `too_slow`, `below_min_height`, `too_late`).
It never fires late and never retries after the window.

### What stays the same

- In `STAGING` mode the pyro is used for the upper stage, so the board does not fire anything
  at apogee. The upper stage needs its own recovery (motor ejection charge).
- Apogee and landing detection keep running, so the log, the flight states and Mission Replay
  still work.
- The second burn is logged as `Boost2` (see above).

### Placement

The Nano rides in the upper stage, with the igniter wire to the upper motor. Check the club's
rules for electronic staging before any two-stage flight.

## Part 4: logging and Mission Control

- `roll`, `pitch` and `yaw` become gyro-based angles from the quaternion, relative to vertical.
  Before launch they match the current accelerometer values (same source on the pad).
- New: tilt from vertical, and a staging event (fired or aborted, with the reason).
- Open question: keep the sample at 44 bytes by storing tilt in place of an existing field and
  computing the rest when the CSV is written, or grow it (the RAM log then holds fewer
  seconds; see "Flight Log Storage" in `SOFTWARE_DESIGN.md`).
- Mission Control: the new settings, a staging marker in Mission Replay, and handling old logs
  (accelerometer roll/pitch) next to new ones.

## Test plan

1. **Measurement build first.** Only the new timing counters and the fast IMU read, attitude
   computed but not used for anything. Serial prints a `[TIMING]` line every second
   (`imu_hz`, `gaps`, `read_fails`, `tick_max_us`, `loop_max_us`, `sample_gaps`, `attitude`,
   `tilt_deg`); the flight log footer gets `FAST_IMU_*`, `LOOP_MAX_US` and `ATTITUDE`. Run 30
   minutes in `Idle` on a battery, plus a normal flight: `imu_hz` about 200, `gaps`,
   `read_fails` and `sample_gaps` 0.
2. **Unit tests** for the quaternion maths: 90 deg about each axis, tilt then spin and spin then
   tilt, normalisation, the saturation flag.
3. **Bench**: a serial command that prints the tilt, like `GYROTEST`. Tilt the board against a
   square edge to 90 deg and back; spin it in the hand and check the tilt does not drift.
4. **Old flight logs**: run the logged gyro data through the same maths on the PC and compare
   with the videos (20 Hz only, so a rough check).
5. **Single-stage flight in `STAGING` mode** with an LED on the pyro output instead of an
   igniter: the log shows when it would have fired and the tilt at that moment.
6. **Two-stage flight**, after the club approves.

## Order of work

1. Measurement build (Part 2 counters + fast read). You upload and run it.
2. Attitude estimator and logging (Part 1 and 4), still no staging.
3. Staging mode (Part 3), test 5.
4. Mission Control changes.
5. Documentation: README, user manual, wiki.
