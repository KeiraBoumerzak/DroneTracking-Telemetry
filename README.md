# Drone Tracker

EPC4IoT final project, Group M (Kheira Boumerzak, Adrian Martinez).

Telemetry node for a drone, built on a NUCLEO-WL55JC with Zephyr. The board does not
control the drone, it only monitors it: it reads the sensors, decides whether the tracker
is IDLE, FLYING or in PROBLEM, and sends the data to the PC over the ST-LINK USB port.

## Hardware

| Device | Interface | Pins |
|---|---|---|
| MPU6050 (accelerometer + gyroscope) | I2C, address 0x68, 400 kHz | SDA D14, SCL D15 |
| Si7021 (temperature + humidity) | I2C, address 0x40, same bus | SDA D14, SCL D15 |
| LDR (light) | ADC1 channel 5, 12 bit | A0 |
| GPS | USART1, 9600 8N1, NMEA | GPS TX -> D0 |
| RGB LED, common anode | GPIO, active low | R D6, G D5, B D3 (470 ohm) |
| Mode button | GPIO interrupt | B1 (on board) |
| PC / simulator | ST-LINK virtual COM, 115200 8N1 | USB |

## Modes

The board starts in TEST. Each press on B1 goes TEST -> NORMAL -> SIMU -> TEST.

- **TEST** (blue): all values every 2 s, plus warnings if a sensor is missing.
- **NORMAL** (green = IDLE, yellow = FLYING, red = PROBLEM): full report every 5 s and
  min / max / mean statistics every 30 s.
- **SIMU** (magenta): only the `$SIMU1` frame for the Python simulator, every 100 ms.
  28 fixed-width fields, 221 characters, XOR checksum. Nothing else is printed in this mode.

## Threads

| Thread | Priority | Period | Work |
|---|---|---|---|
| IMU | 2 | 20 ms (2 s in TEST) | MPU6050, calibration, angles, position, tracker state |
| Env | 4 | 2 s | Si7021 and LDR |
| GPS | 5 | 1 s timer (2 s in TEST) | parse GGA lines from the ring buffer |
| FSM | 7 | button | change mode, LED |
| data_tx | 8 | 2 s / 5 s / 100 ms | TEST, NORMAL and SIMU output |
| Stats | 9 | 30 s | statistics |

The GPS UART interrupt only copies the bytes into a 2 KB ring buffer, the GPS thread does
the parsing. All threads share one telemetry struct protected by a mutex; data_tx copies it
before printing. The periodic threads use absolute sleep so the timing does not drift.

## Sensors

- **MPU6050**: ±4 g and ±500 °/s, 50 Hz, low-pass filter ~21 Hz. One 14-byte read from
  register 0x3B (temperature bytes skipped). At start-up the board must be flat and still:
  100 samples over 2 s give the gyro offsets and the accelerometer offsets
  (X and Y should read 0, Z should read 9.81).
- **Si7021**: command 0xF5 (humidity, no hold), 25 ms wait, then 0xE0 for the temperature of
  the same measurement. Datasheet formulas for °C and %RH.
- **LDR**: average of 4 ADC readings, two-point calibration measured on our board:
  raw 3900 (covered) = 0 %, raw 120 (torch) = 100 %.
- **GPS**: GGA sentence only (UTC time, position, fix, satellites, altitude).
  No fix keeps the last position. No data for 5 s = GPS lost.

## Tracker state

PROBLEM is checked first: impact above 3 g, free fall (below 0.3 g for 200 ms), tilt above
70° for 1 s, or a sensor failing for 3 s. PROBLEM is held for 10 s. Otherwise FLYING if the
board is moving, and IDLE after 2 s without movement. A missing GPS fix alone is not a PROBLEM.

## Flags

| Bit | Meaning |
|---|---|
| 0x0001 | MPU6050 error |
| 0x0002 | no GPS fix |
| 0x0004 | LDR invalid |
| 0x0008 | Si7021 error |
| 0x0010 | impact / fall detected |
| 0x0020 | calibration pending |
| 0x0040 | position from inertial integration only (always set) |
| 0x0080 | yaw not reliable (always set) |

## Known limitations

- Roll, pitch and yaw come from integrating the gyroscope, so they drift over time.
  Yaw cannot be corrected without a magnetometer.
- X, Y, Z and the velocities come from integrating the acceleration twice, so they drift quickly.
  They are not corrected with GPS.
- Indoors the GPS has no fix, so latitude, longitude and altitude stay at the last value (0 at start).

## Files

| Path | Content |
|---|---|
| `src/main.c` | start-up |
| `src/sensor/sensors.c`, `include/sensors.h` | MPU6050, Si7021, LDR, IMU and Env threads |
| `src/sensor/gps.c` | UART interrupt, ring buffer, GGA parser |
| `src/control/motion.c` | angles, velocity, position, tracker state |
| `src/control/app.c` | modes, shared data, flags, LED |
| `src/control/data_tx.c` | TEST / NORMAL / SIMU output |
| `src/control/stats.c` | 30 s statistics |
| `src/control/button_handler.c`, `src/actuator/rgb.c` | button and RGB LED |
| `boards/nucleo_wl55jc.overlay`, `prj.conf` | pins and Zephyr configuration |

Open a serial terminal at 115200 baud, or the Python simulator in SIMU mode
(close the terminal first, only one program can use the port).
