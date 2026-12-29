# AstroNav Nano Firmware v1.3.2

Closing the rocket can no longer make the board miss the real launch. Update before your next flight. Updating does not erase your logs or settings.

## Flight safety

- **A pressure pop is not a flight.** Sliding the rocket together pushes air past the barometer, which can read as a climb of 6 m or more. Together with a bump this looked like a launch, and because the barometer saw more than 3 m the board ended in `Landed`. There it ignores the real launch: no pyro and no log. This happened on a real Nano. A "climb" that lasts at most 0.5 s, or that never came with more than 3 g, now counts as handling when the accelerometer saw no real climb either (under 8 m/s), and the board returns to `Idle`.
- **`Landed` is still final.** After a real flight the board stays in `Landed` until you power-cycle it.
- **Only launch on green.** While the LED is orange, purple or cyan after a bump, the board still misses a launch. Keep the rocket still until it breathes green. On magenta, disconnect the igniter, power-cycle the board and let it calibrate again.

## Hardware

- **New boards report as Nano v1.3.** Boards with the W25Q32RV flash chip now show `hardware=1.3` and store 1.3 when they are set up for the first time. v1.3 works the same as v1.2 and only adds hardware protection. A v1.2 prototype that was already set up keeps reporting 1.2.

## Testing

- **The real log is now a safety test.** The simulator replays it on its own, with a hard set-down, and followed by a launch. v1.3.1 fails all three; v1.3.2 returns to `Idle` and deploys 0.43 s after apogee in the simulated launch. Another new test checks that the board never leaves `Landed` after a flight. All other simulated flights and the four replayed flight logs still pass.

# AstroNav Nano Firmware v1.3.1

Handling the rocket can no longer leave the board in `Landed`, and the status LED shows white from the moment you power on. Updating does not erase your logs or settings. Real flights, apogee and the pyro work exactly as in v1.3.0.

## Flight safety

- **Handling never ends in `Landed`.** Throwing the board onto a bed, or carrying the rocket around and setting it down, could look like launch and apogee; the board then stayed in `Landed` (ignoring the real launch) and saved a junk log. Now any "flight" that comes to rest with less than 3 m on the barometer and less than 8 m/s on the accelerometer returns to `Idle`, with or without an apogee on the way, and nothing is saved. The accelerometer check also means a real flight with a blocked barometer vent keeps its log. Wait until the LED breathes green before you launch: a false launch is undone 1 to 3 s after the board comes to rest. In a simulation of the full firmware, a throw onto a bed and three ways of carrying the rocket (upright, under the arm, tilted, with stairs) all went back to `Idle` (before this change: `Landed` with a log); the four replayed flights behaved exactly as before.

## Status LED

- **White right from power-on.** The LED used to stay dark while the board started up and then showed white only briefly, partly over the calibration (which then looked white instead of yellow). It now turns white at once and stays white until the board calibrates (yellow) or enters USB mode (blue). It starts at your `LED_BRIGHTNESS_PCT` and `LED_MODE` right away: the board reads those two settings before the LED first turns on, so there is no step in brightness during start-up. Later brightness changes, for example after editing the settings in Mission Control, fade in 0.5 s instead of jumping.

## Upload

- **Hardware version in the upload result.** `DUMP_HEALTH` ends its first line with `hardware=1.2` (or `unknown`), and the upload script prints it: `FINAL DEVICE HEALTH: hardware=v1.2 healthy=YES ...`. Older firmware simply leaves it out.

## Testing

- **Safety tests without a board.** `test/host_sim/run.sh` runs the real firmware on a computer against simulated handling and flights and fails if the pyro fires before apogee, a flight loses its log, or handling ends anywhere but `Idle`. It runs on every push. On firmware v1.2.9 it reproduces the early deployments of the external review (5.4, 3.4 and 3.8 s before apogee).
- **Deployment timing on the review's flight logs.** In this full-firmware simulator v1.3.0 and v1.3.1 deploy 0.30, 0.84, 1.71 and 1.87 s after apogee on the four third-party logs, never before. The v1.3.0 notes gave 0.3 to 0.75 s from a different replay. The two late ones wait on the accelerometer check, which drifts on that altimeter's data; a late parachute is the safe side, but this is worth checking on Nano flights.

# AstroNav Nano Firmware v1.3.0

A safety update for the apogee pyro. An external review with replayed flight logs showed that a pressure event inside the rocket could make the barometer look like apogee seconds too early, and that handling an armed board on the pad could fire the pyro. The accelerometer now double-checks the barometer. Normal flights deploy at the same moment as before. Updating does not erase your logs or settings.

## Flight safety

- **No early apogee from pressure events.** The board integrates the accelerometer into a vertical speed at 200 Hz, twice: once with the gyro attitude and once along the axis the rocket stood on (no gyro needed). Apogee is only accepted once both agree the climb is nearly over (the gyro one at most 5 m/s upward). On four third-party flight logs the old firmware fired 4.3 and 5.4 s before apogee on two of them; this version fires 0.3 to 0.75 s after apogee on all four. With 3000 random pressure events added to those logs, the old firmware fired early in about 2 of 3 cases, with the rocket still climbing at up to 66 m/s; this version at most 0.85 s early, at no more than 6.5 m/s, and never more than 0.8 s late. It also held with the gyro data disabled or scaled wrong, or with the IMU shifted ±0.6 s against the barometer.
- **Barometer still decides in the end.** If the accelerometer keeps disagreeing while the barometer clearly shows a descent for 2 s, apogee is declared anyway (`APOGEE_TRIGGER=baro_override`): a late parachute is better than none.
- **No pyro without a real climb.** The pyro needs the accelerometer to have seen at least 8 m/s upward (`PYRO_BLOCKED_REASON=no_inertial_climb`). A bump on the pad followed by pulling the nose cone off fired the pyro in a replay with the old firmware; it no longer does. In 3000 random handling scenarios on the pad (bumps plus pressure events), the old firmware fired 748 times, this version 0 times.
- **Stable launch altitude.** The launch point is now a slowly following pad altitude instead of the reading at the moment of launch, so a pressure spike from motor ignition no longer shifts every height in the flight.
- **No more sawtooth in the barometer filter.** After a long pressure disturbance the filter could lock into a sawtooth that swung the altitude by up to 200 m for seconds and delayed apogee by up to 6 s. It now restarts from the measured readings and their real slope.
- **If the accelerometer cannot be trusted** (an axis at 31 g or more, or a gap in the 200 Hz readings) the board falls back to the barometer rules of v1.2.9 for the rest of that flight.
- **Shorter pyro pulse.** The pyro output (and `PYROTEST`) now stays on for 0.5 s instead of 1 s. An e-match fires within a few milliseconds, so this changes nothing for a normal igniter, but a shorted igniter now stresses the MOSFET, the battery and the reverse-polarity diode of the v1.3 board half as long.

## Barometer

- **Configured for low noise.** The BMP581 used to run at its reset defaults (1x oversampling, 240 Hz, no filter). It now runs at 8x pressure oversampling, 50 Hz, with the lightest IIR filter. If the chip refuses the settings it keeps running at the defaults and the board shows a warning.

## Flight logs

- **New header fields:** `INERTIAL_PEAK_CLIMB_MPS`, `INERTIAL_PEAK_CLIMB_PAD_AXIS_MPS` and `INERTIAL` (`trusted`, `gap` or `accel_clipped`). New values: `APOGEE_TRIGGER=baro_override`, `PYRO_BLOCKED_REASON=no_inertial_climb`.

# AstroNav Nano Firmware v1.2.9

Nano v1.2 support, new settings for the pyro, the status LEDs and a rocket name, a 3D attitude in every flight log, and a check for a blocked barometer vent. Updating does not erase your logs or settings. With the new settings left at their defaults, flight decisions and the pyro work exactly as before.

## Boards

- **Nano v1.1 and v1.2 are recognised automatically.** The firmware reads the flash chip at startup (v1.1: W25Q32JV, v1.2: W25Q32RV) and adapts itself: one status LED on a v1.1, two on a v1.2, and the same brightness on both. `Settings.ini` shows the result under `[otp]`: `BOARD_HARDWARE`, `BOARD_FLASH_CHIP` and `BOARD_STATUS_LEDS`. The serial command `DUMP_FLASH_ID` prints the chip details.
- **The correct hardware version is written to a new board.** A v1.2 used to be provisioned as 1.1. New boards now get the version that was detected, and a board the firmware does not recognise is not provisioned at all. Boards provisioned as 1.1 before keep working: features use the detected revision, not the stored one.

## Settings

- **`APOGEE_PYRO_DELAY_S`** (0 to 10 s, default 0): fire the pyro a few seconds after apogee, so a fast rocket can slow down before the parachute opens. When the delay ends the rocket must still be at least `MIN_PYRO_FIRE_HEIGHT_M` above the launch point, otherwise the pyro does not fire. New `PYRO_BLOCKED_REASON` values: `below_min_height_after_delay`, and `delay_pending` when the flight ends before the delay is over. A delay of 0 behaves exactly as before.
- **`LED_BRIGHTNESS_PCT`** (1 to 100, default 16) and **`LED_MODE`** (`BOTH`, `LED1`, `LED2` or `OFF`): dim the status LEDs or switch one or both off to save a little power. With `OFF` there is no status light at all, also not for a fault.
- **`ROCKET_NAME`**: up to 24 characters, written at the top of every flight log, so flights of different rockets are easy to tell apart.

## Flight logs

- **3D attitude in every row.** The 200 Hz gyro attitude is logged with every sample: `att_valid`, `tilt_deg`, `tilt_dir_deg`, `spin_deg` and the quaternion `q_w`..`q_z`. AstroNav Mission Control shows it as a 3D rocket in the replay. The log memory still holds the same number of samples.
- **New header fields:** `ROCKET_NAME`, `APOGEE_PYRO_DELAY_S` and `BARO_SEALED`.

## Barometer

- **Warning for a blocked vent on the pad.** In Idle the board checks whether the pressure follows the temperature as it warms up, which means the barometer sees a sealed volume and cannot measure the flight. It then breathes green and yellow, prints a `[BARO] WARNING` and writes `BARO_SEALED=YES` in the next log. It changes no flight decision. Moving the board restarts the comparison, so carrying the rocket to the pad does not trigger it.
- **More reliable barometer start.** The barometer is started up to three times before it counts as failed, so a single glitch right after power-on no longer stops the board.

## Building it yourself

- **Uploading to a brand-new board works.** A board that was never flashed is recognised in BOOTSEL mode instead of failing with "Unable to read device OTP".
- **No factory key? You are asked first.** Without the YoupSpace factory key, the build asks whether to continue as a self-built board, because the identity written to a new board is permanent.

# AstroNav Nano Firmware v1.2.8

Cleaner flight logs and a new barometer test. Updating does not erase your logs or settings. Flight decisions and the pyro work exactly as before.

## Flight logs

- **One row per sample, no more double rows.** Every state change (launch, burnout, apogee, landing) was written to the log twice, with the same time. Each 50 ms sample is now one row, and the `Samples` count in the summary matches the real number of samples.
- **No more log flooding during a fault.** If a fault happened during a flight, the board added a row on every pass of its main loop, hundreds per second, until the log memory was full. It now logs the fault in the next 50 ms sample, just like any other state.
- **Gyro columns cover the full sensor range.** The gyro measures up to ±4000 °/s, but the log cut values off at ±3276.7 °/s, so hard shocks such as the ejection were clipped. The log now stores the gyro in 0.2 °/s steps instead of 0.1, which covers the whole range. That step is about the sensor's own resolution, so no real detail is lost. The CSV columns and units are unchanged, so Mission Control reads the logs as before.

## Serial

- **New `BAROTEST` command** to check that the barometer sees the outside air. Send it in flight mode while the board is idle. For 60 seconds it prints the pressure, the temperature and the height change 5 times per second, then a summary with a verdict:
  - `the sensor sees outside air`: good.
  - `the pressure only followed the temperature: the sensor sees a SEALED volume`: the barometer cannot measure the flight. Check the vent hole on the sensor and the vent holes in your rocket.
  - `no pressure change seen`: fine if the board lay still. Squeeze a bag around it or walk up a flight of stairs (about 0.35 hPa for 3 m) to see it respond.

  It only reads: it never touches the pyro, the flight logic or the log, and it stops as soon as the board leaves idle.

  Why: in a real flight the vent hole of the barometer was clogged. The board saw no climb, so it correctly blocked the pyro (`PYRO_BLOCKED_REASON=baro_no_climb`). This command is how the cause was found. Run it before a flight if your board flew through an ejection charge, because residue can clog the vent.

# AstroNav Nano Firmware v1.2.7

The board now tracks its full orientation in flight, and the gyro is filtered against vibration. Updating does not erase your logs or settings. Flight decisions and the pyro work exactly as before.

## Orientation

- **3D orientation from the gyro, 200 times per second.** Until now the board only knew roll and pitch from the accelerometer, which is only right while the rocket stands still, and yaw from the gyro at 20 Hz. It now reads the gyro at 200 Hz and keeps track of its complete orientation, including the tilt from vertical. On the pad it keeps lining itself up with gravity, so it does not drift while you wait for launch; in flight it uses the gyro only. This is the groundwork for logging orientation and for a staging mode later on. In this version it does not change any flight decision.
- **It never delays the 20 Hz flight logic.** The orientation runs in the gaps between the 20 Hz samples, reads the IMU once without retrying and never waits. Measured on a board for 30 minutes: 200 readings per second, no missed readings, and the 20 Hz samples at most 1 ms late.

## Sensors

- **Gyro low-pass filter switched on.** The IMU samples at 800 Hz, but its built-in gyro filter was off, so motor vibration could show up as slow, false rotation. The filter is now set to about 50 Hz. Logged gyro values and `yaw_deg` are smoother and more trustworthy under thrust. The board checks the setting at every startup and reports it on the serial line `[BOOT] gyro_ui_lpf ... ok=YES`.

## Flight logs

- **New summary lines** next to `SAMPLE_GAPS`, to check how the orientation tracking did in that flight:
  - `FAST_IMU_TICKS`: number of 200 Hz readings during the flight.
  - `FAST_IMU_GAPS`: times two readings were more than 10 ms apart instead of 5 ms. Should be 0.
  - `FAST_IMU_READ_FAILS`: failed IMU reads. Should be 0.
  - `FAST_IMU_TICK_MAX_US` and `LOOP_MAX_US`: the longest reading and the longest pass of the main loop, in microseconds.
  - `ATTITUDE`: `valid`, or why the orientation could not be trusted (for example `not_levelled`, `bias_unverified`, `gap` or `gyro_limit`).
- The CSV columns are unchanged, so Mission Control reads the logs as before.

## Serial

- **New `[TIMING]` line** once per second in flight mode, for testing: readings per second, gaps, read failures, timing maxima, the orientation status, the tilt in degrees and how long the board has been lying still.

# AstroNav Nano Firmware v1.2.6

Safety change. Updating does not erase your logs or settings.

## Safety

- **The minimum pyro height can no longer go below 5 m.** `MIN_PYRO_FIRE_HEIGHT_M` used to accept anything from 0 m, so the protection for people handling an armed rocket could be switched off. The firmware now enforces 5 m as a hard minimum. You can still raise it. A value below 5 in `Settings.ini` is rejected, the default of 5 m is kept and the file is rewritten, just like any other out-of-range setting.

## Licensing

- **The firmware is now open source under [GPL-3.0](LICENSE).** Before, everything was under CC BY-NC 4.0. You can now modify and share the firmware, including commercially, as long as changes stay under GPL-3.0.
- **Hardware design files and 3D printable files** (schematic, PCB, BOM, holder, case and STEP model) are under [CERN-OHL-S-2.0](https://ohwr.org/cern_ohl_s_v2.txt).
- **User documentation** stays under CC BY-NC 4.0.
- The names "YoupSpace" and "AstroNav" and their logos are not covered by these licenses. Earlier firmware versions stay under the license they were released with. See [LICENSING.md](LICENSING.md) for details.

# AstroNav Nano Firmware v1.2.5

Flight logs now record yaw. Updating does not erase your logs or settings. AstroNav MC 0.4.3 shows it as the Yaw rocket in Overlay studio.

## Flight logs

- **New column `yaw_deg`** at the end of every log row: the turn about the board Z axis since launch, added up from the gyro at each 50 ms sample. It is 0 at launch and before it. Roll and pitch come from the accelerometer, which cannot see yaw, so this is the first yaw in the log. It is relative and drifts a few degrees over a flight. Sampling, flight decisions and the pyro are unchanged, and the log does not use more memory.

# AstroNav Nano Firmware v1.2.4

Safety fix found in a real flight log. Updating does not erase your logs or settings. Do a ground test and a toss test before flying.

## Safety

- **Pyro fired right after burnout when the pad read below 0 m.** At launch the peak altitude was set to the launch altitude and then reset to 0 by the start of the flight log. When the barometer read below its power-on zero on the pad (weather drift, or a sealed bay pushed shut after power-on), the board saw a large "drop from the peak" as soon as it read free fall, declared apogee and fired. The same 0 also passed the minimum-height check. In the flight that showed this, the pad read -88 m and the pyro fired 0.1 s after burnout while the barometer had not moved. The peak now starts at the launch altitude.
- **No pyro when the barometer does not see the climb.** Whatever `MIN_PYRO_FIRE_HEIGHT_M` is set to, the pyro never fires when the barometer climbed less than 1 m above the launch point. The log shows `PYRO_BLOCKED_REASON=baro_no_climb`. This usually means blocked vent holes or a sealed electronics bay.

## Flight logs

- **New header fields:** `BARO_CLIMB_M`, how far the barometer climbed above the launch point, and `APOGEE_DROP_FROM_PEAK_M`, the drop from the peak at which apogee was declared. Together they show why the board decided apogee and the pyro.
- **`MAX_ALTITUDE_M` and the `actual_apogee_drop_m` column** were measured from 0 instead of from the real readings, so they were wrong when the altitude was negative.
- **Max and last flight altitude records** (shown in Mission Control) are now the height above the launch point, not the altitude relative to the power-on zero.

# AstroNav Nano Firmware v1.2.3

Flight logs now save the flight estimates they flew with. Updating does not erase your logs or settings.

## Flight logs

- **Flight-estimate settings in the log header:** `ESTIMATED_HEIGHT_M`, `HEIGHT_MARGIN_M`, `ESTIMATED_SPEED_MPS` and `SPEED_MARGIN_MPS`, the values this flight used. Mission Control shows them with the flight and compares them with how it really flew.

# AstroNav Nano Firmware v1.2.2

Safety release from a full review of v1.2.1. Updating does not erase your logs or settings. Do a ground test and a toss test before flying.

## Safety

- **A bump on the pad no longer disarms the parachute.** Previously a knock while handling the rocket (sliding it onto the rail, setting it down hard) could be taken as a launch. The board then declared `Landed` a few seconds later, ignored the real launch and never fired the pyro. Now a "launch" that comes to rest without climbing 3 m returns to `Idle`, and the board stays ready for the real flight. The LED goes orange → purple → green, and the serial log shows `[FLIGHT] False launch`.
- **Backup apogee for tumbling or spinning rockets.** Apogee required the IMU to read free fall. A rocket whose IMU never reads free fall (tumbling, fast spin, board far from the centre of gravity) never deployed. A new fallback declares apogee on a clear barometer descent (≥ 3 m/s, ≥ 2 m below the peak), only after a real powered climb (≥ 10 m/s) and not under thrust. The log shows `APOGEE_TRIGGER=baro_descent`.
- **No early apogee after a barometer dropout.** The peak altitude was also taken from the estimate while barometer readings were missing. That estimate overshoots while the rocket slows down, which could trigger apogee while still climbing. The peak now only uses real barometer readings.
- **Pyro output driven low first thing at boot**, before the serial wait and OTP access (up to 1.5 s earlier than before).
- **USB exit commands only in USB mode.** `FLIGHT`, `EXITUSB` and `ARM` were accepted whenever the battery voltage happened to read in the USB range (a sagging 2S, or a 1S LiPo with a USB cable). That re-ran the remount and calibration, and could stall the loop or end in `Fault` on the pad or in flight. They now only work in USB storage mode.

## Fixes

- **`Settings.ini` was still written while the USB drive was attached.** At the end of startup, the board rewrote `Settings.ini` after the drive had already been shown to the computer. This is the simultaneous-access problem v1.2.1 set out to fix. Writes are now blocked while the drive is attached, and `Settings.ini` is written once per boot instead of up to three times.
- **Gyro values were half the real rotation rate.** The IMU is set to ±4000 °/s, but the firmware converted the values as if it were ±2000 °/s. Landing and calibration stillness checks are now as strict as intended, and logged gyro values are correct; they saturate at ±3276.7 °/s in the log.
- **SPI order.** The IMU is selected only after the SPI bus is switched to its mode. Before, it could see a stray clock edge after a barometer transfer.
- **Landing timeout with failed sensors.** If both sensors failed during a flight, the landing timeout never ran and the log was never saved. It now runs regardless.
- **TestTools** uses the corrected gyro scale too.
- **No more false low-battery alarms.** One low reading was enough to latch the red LED, so the current spike of the pyro firing (or `PYROTEST`) could leave the board red after landing. The battery now has to stay below the limit (1S ≤ 3.5 V, 2S ≤ 7.0 V) for 3 seconds, and readings during and just after a pyro pulse are ignored. The warning stays a warning: launch, apogee and pyro keep working whatever the battery does.

## Changes

- **New status LED colours.** Each state has its own colour, and `Idle` and `Landed` no longer look alike. Breathing means waiting on the ground, solid means in flight, blinking means it needs attention:
  - **Idle:** green, breathing (was green-teal)
  - **Boost:** orange, solid
  - **Coast:** purple, solid
  - **Descent:** cyan, solid (was pink)
  - **Landed:** magenta, blinking (was teal)

  Boot (white), USB (blue), calibrating (yellow, blinking) and fault (red) are unchanged.
- **Lowest battery voltage is recorded.** New log header lines `MIN_BATTERY_V` (lowest since power-on, without the pyro dip), `PYRO_MIN_BATTERY_V` (lowest during a pyro pulse, `PYROTEST` included: shows whether the battery could deliver the firing current) and `LOW_BATTERY` (`YES`/`NO`). The same values appear in `Settings.ini` and on a new `[HEALTH] low_battery=... min_battery_mv=... pyro_min_battery_mv=...` line in `DUMP_HEALTH`. The pyro dip is recorded but never raises an alarm, and a low battery never stops the pyro from firing.
- **New `GYROTEST` serial command** (`Idle` in flight mode only, read-only). Turn the board 90° flat on the table within 10 s; the board prints the total angle per axis, which should be about ±90.

## Before you fly

- Run `GYROTEST` once: a 90° turn should read about ±90 (not 45 or 180).
- Check that the pyro MOSFET gate has an external pull-down resistor.

---

# AstroNav Nano Firmware v1.2.1

Bug-fix release for leaving USB mode. Updating from v1.2.0 does not erase your logs or settings.

## Fixes

- **Ejecting the USB drive could leave the board stuck in USB mode.** After an eject, the firmware read and wrote `Settings.ini` while the drive was still attached to the computer. The computer and the board could then use the flash at the same time, and the board could crash and reboot back into USB mode. The board now detaches the drive first, tells the computer the drive is gone, remounts the filesystem, and only then reads your settings. The same applies to the `EXITUSB` and `FLIGHT` serial commands.
- **Edits made over USB are reliably picked up.** The filesystem is remounted after the USB session, so changes to `Settings.ini` are read fresh instead of from data cached before the session.
- **No file writes while the drive is attached.** At boot, `Howto.txt`, `Website.url` and `Settings.ini` are now written before the drive is shown to the computer.
- **Health readback after upload.** The upload script asked the board for its health only once, while the board was still booting and re-connecting USB, so it often reported `readback unavailable`. It now retries for up to 20 seconds.

## Changes

- **USB serial stays available after leaving USB mode.** Previously the whole USB connection was dropped. Now only the drive is removed, so `DUMP_HEALTH`, `DUMP_OTP` and the ground `PYROTEST` keep working on USB power.
- **Reset reason at boot:** the serial log now starts with `[BOOT] firmware=... reset_reason=...`, so an unexpected reboot (crash, watchdog, brownout) is visible right away.

---

# AstroNav Nano Firmware v1.2.0

A safety and reliability release. Apogee, pyro and landing decisions have been reworked, flight logs are more complete and more robust, and several bugs that could lose data or settings are fixed.

> [!WARNING]
> **Copy your flight logs off the board before updating.** The flash filesystem grows from 1 MB to 2 MB, and the first boot after the update reformats it. All logs and `Settings.ini` are erased. Re-check your settings afterwards.

## Safety

- **New setting `MIN_PYRO_FIRE_HEIGHT_M` (default 5 m).** The pyro never fires unless the rocket climbed at least this high above the launch point. If a bump while carrying an armed rocket is mistaken for a launch, the charge still cannot fire near people. Setting `0` disables this protection; treat it as a dangerous setting.
- **The pyro never fires on an unreliable barometer.** Parachute timing depends on the barometer, so a missing, stale or rejected reading blocks deployment.
- **`FIRE_PYRO_APOGEE=FALSE` is now respected.** Previously the pyro still fired at apogee with this setting.
- **No deployment on the ground or in a tree.** Apogee now requires free fall on the IMU (≤ 0.5 g). A rocket resting, carried or swinging reads about 1 g, so it can't trigger.
- **`PYROTEST` is ground-only.** It works only in `Idle` before launch, with double confirmation, and can no longer fire during a flight. A test no longer uses up the flight pyro.
- **Invalid settings are rejected.** Non-numeric, out-of-range, `nan` or `inf` values fall back to the safe default and the file is rewritten. Previously a typo could silently disable launch detection. An unrecognized `FIRE_PYRO_APOGEE` value is treated as `FALSE`.

## Flight logic

- **New `Descent` state** (replaces `PyroFired`): Idle → Boost → Coast → **Descent** → Landed. Apogee is always recorded, also when the pyro is disabled or blocked.
- **Apogee detection rebuilt.** The primary trigger is the end of the climb, with a drop-from-peak backup and a peak-hold backup. The `ESTIMATED_*` settings are now a real baseline: near the expected apogee, confirmation is faster. They never block apogee on flights far below or far above the estimate.
- **Altitude estimate with less lag.** Single light filter (about 50 ms behind instead of about 0.4 s) and a velocity slope over 0.4 s.
- **Barometer spike filter.** Physically impossible jumps, such as the ejection-charge pressure spike, are rejected before they reach the altitude estimate. The limit scales with your speed settings. Also fixes the estimate running away during a barometer dropout.
- **Landing detection uses both sensors.** Landing is declared when one sensor is fully calm and the other moves at most slightly, so wind rocking still lands. A rocket still swinging, for example in a tree, waits until it settles. Free fall is no longer mistaken for "lying still".
- **Landing timeout** that scales with the real peak height and keeps waiting while the barometer still shows a descent, so the log is always saved.
- **No flash writes during a normal flight.** The flight number is prepared on the ground. Launch no longer rewrites `Settings.ini` during boost, and the sample loop no longer bursts after a stall.

## Flight logs

- **New header fields:** `DETECTED_APOGEE_M`, `DETECTED_APOGEE_MS`, `APOGEE_TRIGGER`, `LAUNCH_ALTITUDE_M`, `MIN_PYRO_FIRE_HEIGHT_M`, `PYRO_BLOCKED_REASON`, `LANDING_TRIGGER`, `BARO_REJECTED_SAMPLES`, `SAMPLE_GAPS`, `PYRO_AT_APOGEE_ENABLED` and `RAM_DROPPED_SAMPLES`.
- **New CSV column `baro_rejected`**, added at the end. It marks samples where the spike filter intervened.
- **No more saturation:** altitude and vertical speed are stored as 32-bit values. Previously they capped at 327 m and 327 m/s.
- **Longer recording:** the RAM buffer grows from 2048 to 6144 samples (about 102 s to about 307 s at 20 Hz). Longer flights continue streaming to flash during the descent; those logs end with `FINAL_` summary lines.
- **Storage-full handling.** Free space is checked before writing. Samples that don't fit are counted in the log and in `Settings.ini` and never cut off silently. The firmware never deletes your files.
- **Summary numbers fixed.** Float values in log headers, `Settings.ini` and serial output were printed empty; `printf` float support is now linked in.

## Settings.ini and device profile

- **Flight records now persist.** `MAX_FLIGHT_ALTITUDE_M`, `MAX_FLIGHT_SPEED_MPS`, `LAST_FLIGHT_ALTITUDE_M` and `LAST_FLIGHT_SPEED_MPS` previously failed their checksum and were reset on every boot.
- **New `[storage]` section:** `STORAGE_TOTAL_KB`, `STORAGE_FREE_KB`, `ESTIMATED_LOG_SECONDS_FREE` and `LAST_LOG_STATUS`.
- **New `OTP_HARDWARE_MATCHES_BUILD` field.** A board's OTP identity stays valid when firmware is built for a newer hardware revision.
- **`LOG_COUNT`** now reflects the number of flight logs on the board.

## Fixes

- Log cleanup could delete the wrong file, for example the real `/Settings.ini`. The firmware no longer deletes files in `/logs`.
- The upload script only probes the upload port and Raspberry Pi USB devices. It no longer sends `DUMP_OTP` to unrelated serial devices.

## Build and repository

- Platform, Arduino core and libraries are pinned to exact versions for reproducible builds. The unused ICM-42688 library dependency is removed.
- `include/build_info.h` and `.pio/` are no longer tracked in git. The header is generated on every build.
- New documentation: [Flight Log Storage](https://github.com/YoupSpace/AstroNav-Nano/blob/main/SOFTWARE_DESIGN.md#flight-log-storage) (how to adjust RAM and flash sizes, and the reboot symptoms if they are too large), an updated [user manual](https://github.com/YoupSpace/AstroNav-Nano/blob/main/ASTRONAV_NANO_USER_MANUAL.md) and a new [README](https://github.com/YoupSpace/AstroNav-Nano/blob/main/README.md).

## Upgrade notes

1. **Back up `/logs` first.** The filesystem is reformatted on the first boot.
2. After the first boot, set your values in `[settings]` again and review `MIN_PYRO_FIRE_HEIGHT_M`.
3. Flight records start at `0.0`; the stored profile resets once because of the new checksum format.
4. **Tools that read the CSV:** the `state` column now shows `descent` instead of `pyro`. A `baro_rejected` column is appended at the end. Existing columns are unchanged.
5. Do a ground test (`PYROTEST` with an LED or meter, no charge) and a toss test before flying. Check `APOGEE_TRIGGER`, `PYRO_BLOCKED_REASON` and `LANDING_TRIGGER` in the log.

Documentation: [wiki.youpspace.com](https://wiki.youpspace.com/) · [Safety](https://wiki.youpspace.com/safety/) · [Firmware update](https://wiki.youpspace.com/firmware-update/) · [youpspace.com](https://youpspace.com/)
