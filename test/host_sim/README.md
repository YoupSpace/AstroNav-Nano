# Host simulator

Runs the real flight firmware from `src/` (its own `setup()` and `loop()`) on a computer,
with simulated sensors and a virtual clock, and checks the safety rules. Only g++ (C++17) is
needed, no board and no PlatformIO.

```bash
test/host_sim/run.sh
```

One scenario, with the firmware's serial output:

```bash
test/host_sim/run.sh throw -v
```

## What it checks

| Scenario | What happens | Must end with |
|---|---|---|
| `throw` | board thrown sideways onto a bed | `Idle`, no pyro, no log |
| `carry` | rocket carried upright, stairs, set down | `Idle`, no pyro, no log |
| `carry_flat` | carried horizontally under the arm | `Idle`, no pyro, no log |
| `carry_tilt` | carried tilted 45°, stairs | `Idle`, no pyro, no log |
| `hop` | tiny real hop, about 2 m | `Idle`, no pyro, no log |
| `flight` | simulated flight to about 177 m | pyro 0 to 1 s after apogee, `Landed`, log |
| `vent` | the same flight with a blocked barometer vent | no pyro, `Landed`, log kept |
| `relaunch` | a flight, then a second launch without a power cycle | stays in `Landed`, one log |
| `pop` | real Nano log of closing the rocket: a 6 m pressure pop | `Idle`, no pyro, no log |
| `pop_thump` | the same, set down with a 4 g kick | `Idle`, no pyro, no log |
| `pop_flight` | the same, then a real launch | pyro 0 to 1 s after apogee, `Landed`, log |
| `log:<file>` | every `logs/*.csv` replayed | pyro 0 to 2.5 s after apogee, `Landed`, log |

"Never before apogee" is a hard rule for every flight. Each line also shows the state path,
the apogee trigger and the pyro timing, so a change that makes deployment later or earlier is
visible even while it still passes.

## Flight logs

Put AltimeterCloud-style CSV files (`time(ms),altitude(m),velocity,acceleration_x(mG),...,gyro_x,gyro_y,gyro_z,...`)
in `test/host_sim/logs/`. They are not committed (see `.gitignore`): only add a log to the repository
with the permission of whoever flew it.

## How it works

- `fake/` holds minimal stand-ins for the Arduino core, SPI, NeoPixel, BMP581, FatFS and FatFSUSB.
  The filesystem lives in memory; `millis()`, `micros()` and `delay()` use a virtual clock.
- `run.sh` copies `src/` into `build/`, replaces only the hardware-specific parts (OTP, flash ID,
  the IMU register access and setup) and compiles everything with `sim.cpp`.
- `sim.cpp` feeds the IMU (accelerometer and gyro, 200 Hz reads) and the barometer from a scenario
  and records when the pyro pin goes high.

Limits: the sensors are idealised (small noise, no vibration, no clipping) and the motor is a
constant thrust. It proves the state logic, not the sensor tuning; flights on a real board are still
the final test.
