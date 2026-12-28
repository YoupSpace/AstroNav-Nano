# AstroNav Nano User Manual

This manual describes the complete user workflow for the AstroNav Nano: first setup, USB configuration, pre-flight checks, flight operation, recovery, and post-flight review.

The firmware and hardware are safety-critical. Read the safety section before connecting a battery, payload, pyro circuit, servo, or launch hardware. This manual explains how the device works; it does not replace your launch provider's procedures, applicable law, an electrical inspection, or a flight-readiness review.

## 1. What the device does

AstroNav Nano is a flight controller and flight-data logger. At startup it:

1. Initializes the processor, status LED, storage, IMU, barometer, and voltage sensing.
2. Holds the pyro and servo outputs low so they do not float during startup.
3. Runs health checks and measures its input voltage.
4. Selects USB configuration mode when USB power is detected, or flight mode when a supported battery source is detected.
5. Samples acceleration, rotation, temperature, pressure, altitude, and vertical velocity during operation.
6. Detects launch, boost, coast, apogee, and landing using the available sensor data.
7. Fires the pyro output at apogee only when the relevant setting and safety logic allow it.
8. Saves a CSV mission log and updates the device profile after landing.

AstroNav Nano works with the separate AstroNav MC companion software, but the board can also be configured by editing the files exposed over USB.

## 2. Safety before anything else

Follow these rules every time:

- Treat the pyro output as capable of ignition whenever the board is powered.
- Never connect an igniter, deployment charge, motor initiator, or other hazardous load while configuring or testing the board.
- Do not use `PYROTEST` with a live pyro circuit. It can energize the output.
- Keep the device physically safe and disconnected from launch hardware while building, flashing, calibrating, and troubleshooting.
- Do not change a flight setting unless you understand its effect and have reviewed it in a controlled test plan.
- Inspect wiring, polarity, battery condition, connectors, mounting, and the output inhibit strategy before flight.
- A green-looking or non-fault state is not permission to launch. The operator remains responsible for the complete flight-readiness decision.

If anything is unexpected, disconnect hazardous hardware, remove power when safe, and investigate before continuing.

## 3. Skill levels and feature labels

This manual uses these labels:

- **Basic:** required for normal setup and ordinary use. A first-time user should stay here.
- **Advanced:** useful for experienced users, configuration tuning, and data review. Use it only after the basic workflow is understood.
- **Pro (optional):** useful but not required for normal operation. Pro features add control, diagnostics, manufacturing metadata, or test capability. They should be enabled only when the operator has a specific reason and a suitable test procedure.
- **Dangerous test:** not a normal user feature. It may energize hardware and requires a controlled bench procedure with all hazardous loads disconnected.

The core device remains useful without the pro features. Optional does not mean risk-free.

## 4. First setup

### Basic: install the development tools

For firmware builds or uploads, install:

1. VS Code.
2. The PlatformIO IDE extension.
3. Git, with `C:\Program Files\Git\cmd` available on `PATH` on Windows.

Open the project folder in VS Code. Build it with the PlatformIO Build action or:

```powershell
pio run
```

Upload only to the intended board and port:

```powershell
pio run --target upload --upload-port COM3
```

Replace `COM3` with the port shown for your board. Firmware development and upload are technical tasks; a successful build does not prove that the assembled hardware is safe to fly.

### Basic: connect the board over USB

1. Keep pyro, servo, and other hazardous outputs disconnected.
2. Connect the board to the computer with USB.
3. Allow startup health checks to finish.
4. Open the newly exposed `AstroNav Nano` drive.
5. Read `Howto.txt` and inspect `Settings.ini` before changing anything.

The board enters USB mass-storage mode only when it classifies its input as USB power, approximately 4.5 V to 5.5 V. A battery voltage outside the supported ranges is reported as `Unknown` and may create a warning or fault.

## 5. Configure the board

### Basic: edit `Settings.ini`

`Settings.ini` is an INI-style text file. Edit only the values in its `[settings]` section and preserve the key names. The available settings are:

| Setting | Meaning | Default |
| --- | --- | ---: |
| `ESTIMATED_HEIGHT_M` | Expected apogee height in metres. Near this height apogee is confirmed faster. | `120.0` |
| `HEIGHT_MARGIN_M` | Height tolerance around the estimate. | `20.0` |
| `ESTIMATED_SPEED_MPS` | Expected top speed in metres per second; used to reject impossible barometer jumps. | `35.0` |
| `SPEED_MARGIN_MPS` | Speed tolerance around the estimate. | `8.0` |
| `LAUNCH_THRESHOLD_G` | Acceleration threshold used to confirm launch. | `1.35` |
| `FIRE_PYRO_APOGEE` | Allows (`TRUE`) or blocks (`FALSE`) the automatic apogee pyro pulse. | `TRUE` |
| `MIN_PYRO_FIRE_HEIGHT_M` | The pyro never fires unless the rocket climbed at least this many metres above the launch point. You can raise it, but not below `5.0`: a lower value is rejected and the default is kept. | `5.0` (minimum) |
| `LED_BRIGHTNESS_PCT` | Brightness of the status LEDs, `1` to `100` percent. | `16` |
| `LED_MODE` | Which status LEDs are used: `BOTH`, `LED1` (first LED in the chain), `LED2` or `OFF`. | `BOTH` |
| `APOGEE_PYRO_DELAY_S` | Seconds from detected apogee to the pyro pulse, `0` to `10`. `0` fires at apogee. | `0` |
| `ROCKET_NAME` | A name for the rocket, written in every flight log. Up to 24 characters: letters, digits, spaces and punctuation except `; # = [ ] "` and `\`. Leave empty for none. | empty |

The estimate and margin settings are a **baseline**, not a limit: accurate values let the flight controller react faster and more precisely, but apogee and landing are still detected when the real flight is much lower or much higher than estimated.

`MIN_PYRO_FIRE_HEIGHT_M` protects people handling an armed board: if a bump while carrying the rocket is mistaken for a launch, the pyro still cannot fire close to the ground. Since firmware v1.2.6 the firmware enforces 5 m as a hard minimum, so no settings file, app or serial command can switch this protection off. Independently of this setting, the pyro never fires when the barometer is unreliable, because parachute timing depends on it, or when the barometer climbed less than 1 m above the launch point (`PYRO_BLOCKED_REASON=baro_no_climb`). The second case means the barometer did not see the flight, usually because the vent holes are blocked or the electronics bay is sealed.

Recommended beginner procedure:

1. Start with the generated defaults.
2. Change only values supported by your test plan.
3. Save the file.
4. Safely eject the drive in Windows.
5. Reconnect over USB and confirm that the values are still present.

`LED_BRIGHTNESS_PCT` and `LED_MODE` save a little power: each lit LED draws a few milliamps at the default brightness. With `LED_MODE=OFF` the board shows no status at all, also not that it is armed or that something is wrong, so check its state over USB or serial before you fly. An unrecognized `LED_MODE` value is treated as `BOTH`.

`APOGEE_PYRO_DELAY_S` lets a fast rocket slow down before the parachute opens, so it is less likely to tear. During the delay the rocket falls: when the delay ends, it must still be at least `MIN_PYRO_FIRE_HEIGHT_M` above the launch point, otherwise the pyro does not fire (`PYRO_BLOCKED_REASON=below_min_height_after_delay`). On a low flight a long delay therefore means no deployment at all; keep it short. If the flight ends before the delay is over, the log shows `PYRO_BLOCKED_REASON=delay_pending`. The log header records the delay used as `APOGEE_PYRO_DELAY_S`.

`ROCKET_NAME` is written at the top of every flight log (`# ROCKET_NAME=...`), so flights of different rockets are easy to tell apart. Characters that are not allowed are removed and a longer name is cut to 24 characters; the file is then rewritten with the cleaned name.

`FIRE_PYRO_APOGEE=FALSE` is useful for sensor and detection tests: apogee can still be detected and logged, but the automatic pyro pulse is blocked. It is not a substitute for physically safe wiring.

The `[debug]` and `[checks]` sections are diagnostic snapshots. Do not edit them as a normal configuration step. The `[profile]` section contains device identity and stored flight history.

### Advanced: use AstroNav MC

AstroNav MC can provide a friendlier interface for editing settings, reading logs, inspecting flight summaries, and simulating or validating mission behavior. It complements the onboard firmware; it does not replace the onboard safety logic or the operator's checks.

### Pro (optional): production identity and build metadata

Production workflows may use `generate_version.py`, `include/build_info.h`, a warranty key, a serial registry, and the board's OTP identity data. These features can provide traceability, a serial number, firmware metadata, and an official warranty signature.

They are not needed for ordinary local builds or normal configuration. Keep production secrets outside the repository, and use this workflow only for authorized manufacturing or service work.

## 6. Understand the status and state flow

The firmware moves through controlled states rather than jumping directly to output activity:

1. **Booting:** hardware and storage initialization.
2. **USB mode:** the drive is available for configuration and log access.
3. **Calibrating:** the board must remain still while it establishes gravity, gyro bias, and baseline pressure.
4. **Idle:** the board is ready and waiting for launch conditions.
5. **Boost:** sustained acceleration indicates launch and powered ascent. If this was only handling (the board comes to rest without a real climb: under 8 m/s on the accelerometer, and under 3 m or only a pressure pop on the barometer), it returns to **Idle** and stays ready for the real launch.
6. **Coast:** boost has ended and the vehicle is still in flight.
7. **Descent:** apogee was detected. This state is always entered at apogee, also when the pyro is disabled or blocked; whether the pyro fired is shown in the log's `pyro` column and `PYRO_BLOCKED_REASON`.
8. **Landed:** the vehicle has remained settled long enough to confirm landing.
9. **Fault:** a critical issue has latched the system safe and disables the pyro output.

The status LED shows one colour per state. Breathing means waiting on the ground, solid means in flight, and blinking means it needs your attention:

| State | LED |
| --- | --- |
| Booting | white, breathing, from power-on until it calibrates or enters USB mode |
| USB mode | blue, breathing |
| Calibrating | yellow, blinking: keep the board still |
| Idle (ready for launch) | green, breathing |
| Idle, barometer vent suspect | breathing, alternately green and yellow: see "Barometer check on the pad" below |
| Boost | orange, solid |
| Coast | purple, solid |
| Descent (after apogee) | cyan, solid |
| Landed | magenta, blinking |
| Fault (pyro off), or low battery / sensor warning (still armed) | red, fast blinking |

Typical sequences:

- **Power-up on battery:** white → yellow → green.
- **Power-up on USB:** white → blue. After ejecting the drive: yellow → green.
- **Flight:** green → orange → purple → cyan → magenta.
- **Bump on the pad (false launch):** green → orange → purple (→ cyan) → green. The bump was taken as a launch (orange), the board saw the "motor" stop (purple), sometimes an "apogee" (cyan, for example after a throw or setting the rocket down), then returned to `Idle` because it never climbed. Nothing is written to `/logs`.
- **Not green on the pad: do not launch.** On orange, purple or cyan, keep the rocket still until it is green. On magenta (landed), disconnect the igniter, power-cycle the board and let it calibrate again. In these states the board misses the launch: the pyro does not fire and the flight is not logged.

Always use the USB debug snapshot and serial output to investigate a warning; do not infer detailed health from the LED alone.

## 7. Pre-flight procedure

### Basic: safe readiness check

1. Disconnect all hazardous output loads.
2. Confirm the current settings and intended `FIRE_PYRO_APOGEE` value.
3. Confirm the battery type and voltage are within a supported range: 1S LiPo, 2S LiPo, or the intended USB configuration source.
4. Mount the board firmly in the intended orientation.
5. Confirm that the sensor area is not obstructed and that the board can remain still during calibration.
6. Power the board and watch startup health behavior.
7. Leave it still while calibration runs.
8. Confirm that it reaches `Idle` without a critical fault.
9. Review the wiring and launch authorization separately from the board status.

If calibration times out, the board was moved, the sensors are not healthy, or the power source is unknown, stop and correct the cause. Do not treat a forced or improvised workaround as readiness.

### Advanced: review health data

Over USB, inspect the `[debug]` and `[checks]` sections. Useful fields include `FAULT_REASON`, `POWER_MODE`, `STATE`, `VIN_VOLTAGE`, `HEALTHY`, `IMU_STREAM_OK`, `BARO_OK`, `FLASH_FS_OK`, and `CRITICAL`. Serial monitoring uses 115200 baud:

```powershell
pio device monitor
```

Resolve critical conditions before connecting any hazardous load.

## 8. What happens during flight

During flight the board samples sensors on a regular schedule and estimates altitude and vertical velocity from pressure, while using the IMU for acceleration, rotation, launch confirmation, and orientation-related checks.

Launch requires sustained acceleration above the configured threshold. Between launch and landing the board does not write to flash, so nothing can stall the sensor loop during the flight.

A knock while handling the rocket (sliding it onto the rail, setting it down hard) can look like a launch. If the board then comes to rest and neither the barometer (under 3 m) nor the accelerometer (under 8 m/s upward) saw a real climb, it treats this as a false launch. A pressure pop from closing the rocket, which can read as 6 m or more, counts as handling too. The same goes when the handling looked like an apogee on the way (throwing the board onto a bed, carrying the rocket around and setting it down). It discards that recording, returns to `Idle` and keeps the flight number, so the real launch is detected and the pyro is still available. The serial log shows `[FLIGHT] False launch`. **Always check for green right before you launch.** Until the LED is green again, the board misses a launch: the pyro does not fire. This needs a working barometer and accelerometer. If the LED blinks magenta (landed) on the pad, disconnect the igniter, power-cycle the board and let it calibrate again.

During boost and coast, apogee requires a trustworthy barometer, free fall on the IMU (or a real barometric descent when the IMU is unavailable), and a minimum flight time. It triggers when the climb has stopped (velocity) or, as a backup, when the drop from the peak is clearly larger than noise. Confirmation samples are required rather than acting on one noisy reading. Physically impossible barometer jumps (for example a pressure spike from the ejection charge) are rejected before they reach the altitude estimate. The peak altitude is only taken from accepted barometer readings, never from the estimate during a barometer dropout.

If the IMU never reads free fall (a tumbling or fast-spinning rocket, or a board mounted far from the centre of gravity), a fallback still declares apogee: the rocket first climbed at more than 10 m/s, it is no longer under thrust, and the barometer shows a steady descent of at least 3 m/s and at least 2 m below the peak. This deploys a little later than a normal apogee (`APOGEE_TRIGGER=baro_descent` in the log), which is safer than no deployment at all.

Since firmware v1.3.0 the accelerometer double-checks the barometer. The board integrates its acceleration into a vertical speed, and apogee is only accepted once that speed also says the climb is nearly over. A pressure change inside the rocket during the climb (from the motor, the nose cone, or wind at the vent holes) can make the barometer briefly look like it is falling; that no longer deploys the parachute early. If the two keep disagreeing while the barometer clearly shows a descent for 2 seconds, the barometer wins (`APOGEE_TRIGGER=baro_override`), so a parachute is never lost because of the accelerometer. The pyro also needs the accelerometer to have seen a real climb of at least 8 m/s (`PYRO_BLOCKED_REASON=no_inertial_climb` otherwise), so handling the rocket on the pad cannot fire it, even if the nose cone is pulled off after a bump. The log header shows `INERTIAL_PEAK_CLIMB_MPS`, `INERTIAL_PEAK_CLIMB_PAD_AXIS_MPS` and `INERTIAL` (`trusted`, or why it was not trusted).

When apogee is confirmed the board enters `Descent`, and:

- with `FIRE_PYRO_APOGEE=TRUE`, the pyro output receives a 0.5-second pulse if the barometer is reliable, climbed at least 1 m above the launch point, and the peak is at least `MIN_PYRO_FIRE_HEIGHT_M` above the launch point. With `APOGEE_PYRO_DELAY_S` above 0 the pulse comes that many seconds later, and only if the rocket is then still at least `MIN_PYRO_FIRE_HEIGHT_M` above the launch point;
- with `FIRE_PYRO_APOGEE=FALSE`, the event is logged but the output is not fired.

`Landed` is declared when one sensor is completely calm and the other shows at most minimal movement (for example wind rocking). A rocket still swinging, for example in a tree, keeps waiting until it settles. A timeout that scales with the real peak height guarantees the log is always saved, also when both sensors have failed. The flight log header records what the board decided: `DETECTED_APOGEE_M`, `APOGEE_TRIGGER`, `APOGEE_DROP_FROM_PEAK_M` (how far below the peak the barometer was when apogee was declared), `BARO_CLIMB_M` (how far the barometer climbed above the launch point), `INERTIAL_PEAK_CLIMB_MPS`, `INERTIAL_PEAK_CLIMB_PAD_AXIS_MPS` and `INERTIAL` (the accelerometer cross-check), `PYRO_BLOCKED_REASON`, `LANDING_TRIGGER`, `BARO_REJECTED_SAMPLES`, `BARO_SEALED` and `SAMPLE_GAPS`. A `BARO_CLIMB_M` close to 0 after a real flight means the barometer did not see the flight: check the vent holes.

Sensor fallback can allow healthy sensor paths to continue supporting state logic when another reading is invalid, but fallback behavior is not a reason to ignore warnings or continue an unsafe operation.

## 9. Finish the session and retrieve data

### Basic: leave USB mode correctly

When the board is powered by USB:

1. Finish editing and close files using the drive.
2. Use Windows **Safely Remove Hardware / Eject**.
3. Wait for the board to leave storage mode before changing power or wiring.

The alternative `EXITUSB` serial command can request the same transition. It is only accepted while the board is in USB storage mode; in `Idle` or during a flight it is ignored. Never unplug during an active write when a safe eject is available.

After the eject the drive disappears, the board reloads `Settings.ini` (including any edits you made) and calibrates; keep it still. The USB serial port stays available in flight mode, so `DUMP_HEALTH` and the ground `PYROTEST` keep working while USB-powered.

### Basic: retrieve a flight log

After the flight has landed and the board has finished saving:

1. Remove power only according to your local recovery procedure.
2. Reconnect the board over USB with hazardous loads disconnected.
3. Open the `logs` folder.
4. Copy the relevant `Flight_XXXXXXXX.csv` file to your mission records.
5. Review state changes, health bits, altitude, velocity, acceleration, pressure, temperature, roll, pitch, and pyro status.

Do not modify the original log. Work on a copy for analysis.

### Advanced: interpret a CSV log

The log includes a sample counter and time in milliseconds, power mode, flight state, pyro flag, sensor values, derived altitude and velocity, orientation, and health bits. Orientation comes in three columns. `roll_deg` and `pitch_deg` come from the accelerometer: `pitch_deg` is the angle of the rocket body above the horizon (90 is straight up), and both are only reliable while the rocket is still, on the pad or after landing. `yaw_deg` (the last column) is the turn about the board Z axis since launch, added up from the gyro at each sample. The accelerometer cannot measure yaw, so it starts at 0 at launch, stays 0 in the samples before launch, and drifts a few degrees over a flight. Logs from firmware v1.2.4 and older have no `yaw_deg` column.

From firmware v1.2.9 the log also has the 3D orientation from the gyro, tracked 200 times per second. Unlike `roll_deg` and `pitch_deg` it stays right during the whole flight. Eight columns follow `yaw_deg`:

| Column | Meaning |
| --- | --- |
| `att_valid` | 1 when the orientation can be trusted. 0 before the board has levelled itself on the pad, and for the rest of a flight once the gyro went past its range (for example in the ejection shock). |
| `tilt_deg` | Angle of the rocket from vertical: 0 is straight up, 90 is horizontal, 180 is straight down. |
| `tilt_dir_deg` | Which way the rocket leans, 0 to 360°, relative to how it stood on the pad. It is not a compass direction. |
| `spin_deg` | Turn about the rocket's long axis since launch, -180 to 180° (it wraps around every full turn). |
| `q_w`, `q_x`, `q_y`, `q_z` | The complete orientation as a quaternion (board to world, world Z up). AstroNav Mission Control uses it for the 3D replay. |

Before the board has levelled itself after startup, the columns after `att_valid` are empty.

Compare the recorded state transitions with independent mission data and note any warning or fault condition before drawing conclusions.

## 10. Optional pro features and test controls

| Feature | Label | Why use it | Required caution |
| --- | --- | --- | --- |
| AstroNav MC log review and simulation | Pro (optional) | Easier configuration, summaries, and repeatable behavior checks. | It does not replace physical inspection or onboard safety logic. |
| Production serial, OTP identity, and warranty signature | Pro (optional) | Traceability and authorized manufacturing/service validation. | Requires controlled production assets and should not expose secrets. |
| Serial health monitoring | Advanced / Pro (optional) | Helps diagnose power, sensor, storage, and state behavior. | Use 115200 baud and keep hazardous outputs disconnected. |
| `FIRE_PYRO_APOGEE=FALSE` detection-only tests | Pro (optional) | Tests detection and logging without automatic apogee output. | Still treat the board as energized and verify the physical circuit. |
| `PYROTEST` | Dangerous test | Bench verification of the pyro output path. | Never connect live hardware. Send `PYROTEST` twice within five seconds; the output pulse is limited to 0.5 seconds. |
| `GYROTEST` | Advanced | Checks that the gyro reports the right rotation. | Read-only: does not touch the pyro or the flight logic. |
| `BAROTEST` | Advanced | Checks that the barometer sees the outside air. | Read-only: does not touch the pyro or the flight logic. |
| `TEMPTEST` | Advanced | Shows how warm the board gets. | Read-only: does not touch the pyro or the flight logic. |
| `BUZZERTEST` | Advanced | Tests an optional piezo buzzer on the GPIO 19 pad (Nano v1.2/v1.3 only). | Does not touch the pyro or the flight logic. Use a passive piezo, not a magnetic buzzer. |

`PYROTEST` is a ground-only test: it is accepted only in `Idle` (flight mode, calibrated, before any launch), never in USB storage mode and never during or after a flight. It does not use up the flight pyro, so after replacing the igniter the board can still deploy on the next flight without a reboot. It is deliberately not part of the normal beginner workflow.

`GYROTEST` checks the gyro scale. It works only in `Idle` in flight mode (on battery, or on USB power after `FLIGHT`/`EXITUSB` or ejecting the drive), because it uses the gyro bias from the pad calibration.

1. Lay the board flat on the table against a straight edge, such as a ruler or the table edge, and let it reach `Idle`.
2. Send `GYROTEST` over serial (115200 baud).
3. Within 10 seconds, slowly turn the board flat on the table by exactly 90° (to the next edge or a square corner), then hold it still.
4. After 10 seconds the board prints `[GYROTEST] Result: x=... y=... z=... deg`. The axis you turned around (normally `z` for a flat turn) should read about ±90; the other two stay near 0.

The total angle does not depend on how fast you turn. A reading of about 45 or about 180 means the gyro scale is wrong; do not fly and report it. The test stops early, with a `Cancelled` message, if the board leaves `Idle`, for example when a rough movement is taken as a launch.

`BAROTEST` checks that the barometer can measure the flight. If its vent hole is clogged (for example by residue from an ejection charge, or flux after soldering), the board sees no climb and will not fire the pyro. It works only in `Idle` in flight mode, like `GYROTEST`.

1. Let the board reach `Idle` and keep it still.
2. Send `BAROTEST` over serial (115200 baud).
3. For 60 seconds the board prints 5 lines per second: `p_hpa` (pressure), `t_c` (temperature), `alt_m` (height change since the first line) and `p_over_t`. During that time, change the air pressure without moving the board hard: walk up a flight of stairs (about 3 m should give about -0.35 hPa), or squeeze a closed bag around the board.
4. At the end it prints `[BAROTEST] Result: ...` and a verdict:
   - `the sensor sees outside air`: the barometer works.
   - `the pressure only followed the temperature: the sensor sees a SEALED volume`: do not fly. Check the small vent hole on the barometer chip; a little isopropyl alcohol around it can clear residue. Also check the vent holes in your rocket.
   - `no pressure change seen`: fine if you did not change the pressure. Repeat the stairs or bag step; if the pressure still does not move, treat it as sealed.

A hard movement can be taken as a launch, which cancels the test. Lift the board gently.

`TEMPTEST` (firmware newer than v1.2.9) shows how warm the board gets. It works only in `Idle` in flight mode. For 35 minutes it prints one line every 5 seconds with `mcu_c` (processor temperature), `board_c` (temperature at the barometer) and `vin_v` (input voltage). Send `TEMPTEST` again to stop it. The processor sensor can be off by several degrees, so look at the rise from a cold start rather than the exact value.

The GPIO 19 solder pad of a Nano v1.2/v1.3 is a free GPIO pin. A buzzer on it is optional: you can also use the pin for something else in your own firmware. `BUZZERTEST` (firmware newer than v1.2.9) tests a buzzer on that pad; do not send it when something else is connected. It works only in `Idle` in flight mode and plays three beeps and a rising tone (about 3 seconds). Connect a passive piezo between the pad and ground, preferably with a resistor of 100 to 1000 Ω in series. A magnetic buzzer draws too much current for the pin. The firmware keeps the pad low at all other times and does not use it on a v1.1.

### Barometer check on the pad

From firmware v1.2.9 the board also checks the barometer by itself while it waits in `Idle`. After power-on the board warms up by a few degrees. An open barometer hardly changes its pressure reading when that happens; a clogged one follows the temperature, by about 3.5 hPa per °C or more. Once the temperature has changed by at least 1 °C and the pressure has followed it by more than 2.5 hPa per °C for 3 seconds, the board:

- prints `[BARO] WARNING: pressure follows temperature ...` over serial,
- breathes alternately green and yellow instead of only green,
- writes `BARO_SEALED=YES` in the next flight log (otherwise `BARO_SEALED=NO`).

It does not block the launch or change any flight decision: if the barometer really misses the flight, the pyro is already blocked by the climb check (`PYRO_BLOCKED_REASON=baro_no_climb`). Treat the warning as "do not fly yet": run `BAROTEST` and clean the vent hole. The warning stays until the board is powered off. If the board did not warm up by 1 °C (for example because it was already warm), the check stays silent, so it does not replace `BAROTEST`. Moving the board (carrying the rocket to the pad, putting it on the rod) starts the comparison again from where it comes to rest, because a change in height also changes the pressure; the check then needs another 1 °C of warming.

## 11. Troubleshooting

### The USB drive does not appear

- Confirm the board is actually powered by USB.
- Check that the measured input is in the USB range.
- Reconnect with hazardous outputs disconnected.
- Check serial output and the USB/storage health fields.
- Try a different cable or port if the computer does not detect the board.

### The board reports an unknown power source

Check battery voltage, polarity, wiring, and the voltage-sense path. Supported classifications are USB 4.4-5.5 V, 1S LiPo 3.0-4.35 V, and 2S LiPo 6.0-8.4 V. Do not continue with an unknown source until it is understood.

### Calibration fails

Place the board on a stable surface, stop vibration, check IMU and barometer connections, and retry. If it still fails, inspect `IMU_STREAM_OK`, `BARO_OK`, and the serial fault output.

### The board is red and blinking

Red blinking has two possible causes. Send `DUMP_HEALTH` or read `Settings.ini` to tell them apart:

- **Fault** (`critical=YES`, state `fault`): a latched fault. The pyro output is disabled. Keep hazardous hardware disconnected, read `FAULT_REASON` and the health checks, and correct the underlying problem before rebooting or retesting.
- **Low battery or sensor warning** (`low_battery=YES`, or a sensor failing repeatedly): the board **keeps running its flight logic and the pyro stays active**. Low battery means the LiPo stayed at or below 3.5 V (1S) or 7.0 V (2S) for 3 seconds. Do not launch: charge or replace the battery and power-cycle the board. The warning stays on until the next power-up. A low battery never stops the pyro: if apogee is reached it still tries to fire.

The flight log, `Settings.ini` and `DUMP_HEALTH` record `MIN_BATTERY_V` (lowest voltage outside pyro pulses) and `PYRO_MIN_BATTERY_V` (lowest voltage while the pyro fires, `PYROTEST` included). The pyro dip is expected and never raises the alarm, but a very low `PYRO_MIN_BATTERY_V` during a `PYROTEST` tells you the battery may not deliver enough current to fire the igniter or may reset the board.

### The board reboots or freezes after a firmware update

If this started after the flight-log storage was changed (RAM log buffer or flash filesystem size), the board may be running out of memory. See "Flight Log Storage" in [SOFTWARE_DESIGN.md](SOFTWARE_DESIGN.md) and reduce the RAM log buffer. Note that changing the filesystem size erases all logs and `Settings.ini` on the first boot, so copy your logs off the board before such an update.

### Settings do not seem to change

Confirm the key spelling and value format, save the file, safely eject the drive, and reconnect or reboot. Change only the `[settings]` values; diagnostic sections are generated by the firmware.

### A log is missing

Wait for the landing/save process to complete, then reconnect over USB and inspect `/logs`. Check flash filesystem health and serial output. Do not remove power during a write.

Check the `[storage]` section of `Settings.ini`: `LAST_LOG_STATUS=truncated_storage_full` means the flash was full and the end of the flight could not be saved (the log header then says how many samples were dropped). `STORAGE_FREE_KB` and `ESTIMATED_LOG_SECONDS_FREE` show how much room is left; copy old logs off the board and delete them to make room. The firmware never deletes your files itself.

### Settings were reset to a default value

If a value in `[settings]` is not a valid number, is out of range, or is `nan`/`inf`, the board ignores it, uses the safe default and rewrites the file so you can see what is active. An unrecognized `FIRE_PYRO_APOGEE` value is treated as `FALSE`. The serial output names the rejected key.

## 12. One-page operating checklist

### Before configuration

- [ ] Hazardous outputs disconnected
- [ ] Correct board and firmware identified
- [ ] USB power connected
- [ ] `Howto.txt` and `Settings.ini` reviewed

### Before flight

- [ ] Settings reviewed and tested
- [ ] Battery and wiring inspected
- [ ] Board mounted securely
- [ ] Calibration completed while stationary
- [ ] No critical fault
- [ ] Independent flight-readiness review completed

### After flight

- [ ] Landing confirmed
- [ ] Mission log saved
- [ ] Power removed safely
- [ ] CSV log copied and preserved
- [ ] Device warnings, faults, and pyro status reviewed

## 13. Source of truth

This guide describes the current intended user workflow. For exact implementation behavior, the firmware source in `src/`, the generated USB `Howto.txt`, and the project `README.md` remain the source of truth. Update this manual whenever user-visible settings, state transitions, output behavior, or file names change.