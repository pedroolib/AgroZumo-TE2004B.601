# AgroZumo-TE2004B.601

Monorepo for the TE2004B.601 AgroZumo project. Each folder is a Raspberry Pi Pico SDK project with its own `CMakeLists.txt`.

| Folder | Firmware |
|--------|----------|
| `LocalPositioning/` | Shield node on the Pico 2 W: camera pose and clicked waypoint over Wi-Fi, tone commands from the microphone, CAN through MCP2515. FreeRTOS on both cores. |
| `LocalPositioning_Zumo/` | Zumo robot node (CAN through MCP2515, motors). Drives 50 cm in y. |
| `WaypointLap_Zumo/` | Zumo robot node. Button A: one lap of the 14 track waypoints (second delivery). Clicked waypoint: drives to it on the gradient board with the line sensors. |
| `FreeRTOS-Kernel/` | FreeRTOS SMP kernel V11.1, copied from the rp2040-freertos-smp-labs template. `WaypointLap_Zumo/` builds with it. The RP2350 port for `LocalPositioning/` comes from FreeRTOS-Kernel-Community-Supported-Ports, at the commit that this kernel pins. |
| `AlphaAngle_Zumo/` | Zumo program that measures the alpha angle with the five line sensors. |
| `ZumoReflectanceStage1/` | Stage 1 reflectance experiment. Prints the five discharge times. `zumo_tools.py` captures rows and estimates the radius. |
| `tools/` | PC tools: record waypoints, log runs and plot the route (`lp_tool.py`), click a waypoint on the gradient board (`waypoint_click.py`). |

The Pico 2 W runs `LocalPositioning/`. `RetoMicPDS/pds_pico/` is the diagnostic firmware for the microphone: FFT viewer and threshold calibration.

## Connections

The Pico 2 W and the Zumo 2040 each drive one MCP2515 + TJA1050 CAN module over SPI0. The connector names (J1 to J8) are the ones on the PCBTractor board.

### Pico 2 W to its MCP2515 module

| MCP2515 module | Pico 2 W | PCBTractor |
|----------------|----------|------------|
| SCK | GP18 | J2.2 |
| SI (MOSI) | GP19 | J2.3 |
| SO (MISO) | GP16 | J2.4 |
| CS | GP17 | J2.5 |
| INT | GP20 | J2.1 |
| VCC | 3V3 (pin 36) | J2.7 |
| GND | GND | |

### Zumo 2040 to its MCP2515 module

| MCP2515 module | Zumo 2040 |
|----------------|-----------|
| SCK | GP2 |
| SI (MOSI) | GP3 |
| SO (MISO) | GP0 |
| CS | GP1 |
| INT | GP28 |
| VCC | Pico 2 W 3V3, through J4.7 |
| GND | GND |

Do not use GP18 to GP22 on the Zumo. PCBTractor routes the Zumo SPI to those pins on J5, but the Zumo front sensor array also uses them. With the array attached, the MCP2515 does not answer and `CANSTAT` reads `0x00`. Connect jumper wires to GP0 to GP3 and GP28 instead.

GP0 to GP3 are also the Zumo OLED pins, and GP3 is the RGB LED data line. The OLED can show noise while the program runs. The CAN driver holds the RGB LED clock (GP6) low, so the LEDs ignore the SPI traffic.

The Zumo motors use GP10, GP11, GP14 and GP15 on the Zumo board. They need no wiring.

### CAN bus

- Connect CAN_H to CAN_H and CAN_L to CAN_L between the two modules (J7 on the Pico side, J8 on the Zumo side).
- Put the J1 termination jumper (120 Ω) on both modules. With the power off, the resistance between CAN_H and CAN_L must be about 60 Ω. Without termination, the Pico reports `NO ACK` and a high receive error count (REC).
- Both modules must have an 8 MHz crystal. The firmware sets 500 kbps for that crystal.

### Power

| Situation | J5.8 jumper | Zumo power switch |
|-----------|-------------|-------------------|
| Pico 2 W USB cable connected (flashing, serial monitor) | Removed | ON for any CAN test |
| Demo on the track, no Pico USB cable | Installed | ON |

- J5.8 connects the Zumo 3.3 V rail to the Pico VSYS pin, so the Zumo powers the Pico. If you connect the Pico USB cable with J5.8 installed, the USB 5 V reaches the Zumo 3.3 V rail.
- The 5 V supply of both TJA1050 transceivers (J3.1 and J6.1) comes from the Zumo batteries through the power switch. If the switch is OFF, the CAN bus does not work. USB power does not change this.
- If the Pico starts while the switch is OFF, its MCP2515 gets stuck: every frame prints `NO ACK` with `TEC=0`. After 3 frames without ACK, `LocalPositioning/` resets the MCP2515, so the bus recovers by itself a few seconds after you turn the switch ON.
- The Zumo MCP2515 module takes its 3.3 V from the Pico. If the Pico has no power, the Zumo prints `MCP2515 not responding` once a second until the Pico turns on.

### CAN message

The Pico 2 W sends the position of ArUco marker 3 to the Zumo in one frame.

| Field | Value |
|-------|-------|
| ID | `0x100` (standard 11-bit) |
| DLC | 7 |
| D0-D1 | x in mm, int16, big-endian |
| D2-D3 | y in mm, int16, big-endian |
| D4-D5 | Angle in degrees, int16, big-endian |
| D6 | Sequence number, 0 to 255, plus 1 for each frame |
| Period | 100 ms. If no new camera position arrived, the Pico skips the frame. |

The CAN CRC and ACK find damaged frames. The sequence number finds lost frames: the Zumo counts the gaps and prints them as `LPdata lost since start`. The Zumo also accepts DLC 6 from the older Pico firmware.

For the gradient-board mode of `WaypointLap_Zumo/`, the Pico 2 W also forwards the waypoint from `tools/waypoint_click.py`. It sends each new waypoint 5 times, one frame per 100 ms.

| Field | Value |
|-------|-------|
| ID | `0x101` (standard 11-bit) |
| DLC | 8 |
| D0-D3 | Waypoint x, y in mm, camera frame, int16, big-endian |
| D4-D7 | White corner x, y in mm, camera frame, int16, big-endian |

When the microphone detects a command tone, the Pico 2 W sends it 5 times, one frame per 100 ms. All 5 frames have the same sequence number, so the Zumo starts only one trip.

| Field | Value |
|-------|-------|
| ID | `0x102` (standard 11-bit) |
| DLC | 4 |
| D0 | Crop field: 1 = A (1000 Hz tone), 2 = B (1600 Hz tone) |
| D1-D2 | Tone amplitude in ADC counts, uint16, big-endian |
| D3 | Sequence number, plus 1 for each new command |

## Build

You need the Pico SDK. Run these commands inside one project folder:

```bash
cmake -B build -G Ninja
cmake --build build
```

The build writes the `.uf2` file to `build/`.

## Second delivery: waypoint lap

You need a laptop on the `embedded` Wi-Fi network. The laptop receives the same camera broadcast as the Pico 2 W.

### 1. Record the waypoints

The waypoints are the entrance and the exit of each turn, P1 to P14, as in the challenge drawing. The lap starts and stops at P14. Odd waypoints (P1, P3, ..., P13) are turn entrances.

```bash
python3 tools/lp_tool.py record
```

1. Put the Zumo on the waypoint, centered on the black line.
2. Turn the Zumo to face the travel direction (the green arrows in the drawing).
3. Press Enter. The tool averages the last 10 camera frames.
4. Do steps 1 to 3 for P1 to P14.

The tool writes `WaypointLap_Zumo/waypoints.h` and `tools/waypoints.csv`. It also finds how the camera angle maps to the direction of travel (`ANGLE_SIGN`, `ANGLE_OFFSET_DEG`). If it prints a warning about the angle fit, record the waypoints again.

You can also record from a log. Run `python3 tools/lp_tool.py log walk.csv`, put the Zumo on P1 to P14 in order, and stop for 2 s on each one. Then run `python3 tools/lp_tool.py extract walk.csv`. The tool finds the stops and uses the last 14.

The marker is not above the turning center of the Zumo. Both commands measure this distance from the 180-degree turns and write it as `MARKER_OFFSET_M`. The table holds turning-center positions, and the Zumo moves each camera pose to its turning center before it uses it. If you move the marker, record the waypoints again. To give a measured value instead, add `--marker-offset 0.06` before the command name.

### 2. Build and flash

Build `WaypointLap_Zumo/` (see Build) and copy `build/WaypointLapZumo.uf2` to the Zumo.

### 3. Run a lap

1. Put the Zumo on P14, facing up the track.
2. Turn on the Zumo power switch. The Pico 2 W must send LPdata.
3. Start the log on the laptop: `python3 tools/lp_tool.py log run1.csv`
4. Press button A on the Zumo. The Zumo starts 0.3 s later.
5. When the Zumo stops on P14, press Ctrl+C on the laptop.

If no LPdata arrives for 500 ms, the Zumo stops and waits. While it waits for button A, it prints the pose, the distance to P14 and the last lap time on USB serial.

### 4. Plot and lap time

```bash
uv run --with matplotlib tools/lp_tool.py plot run1.csv run2.csv run3.csv --out route.png
```

The plot shows the numbered waypoints, the desired route and each run. The tool prints the lap time of each run.

### How the Zumo follows the route

At each camera frame (about 10 per second, measured on 2026-12-02) the Zumo:

1. Averages the last 2 poses against the camera jitter (`POSE_AVG_N`, REQ-CAM-02). The heading is averaged as a unit vector.
2. Moves the pose forward by `LATENCY_S` plus half a camera period, because the average is about 200 ms old.
3. Finds the closest path point in the next 25 cm of the path. The progress never goes back, so the Zumo cannot skip a waypoint or jump to the next lane.
4. Takes the target point 9 cm ahead on the path.
5. Computes the pure pursuit curvature `k = 2 sin(alpha) / distance`, with alpha the angle from the heading to the target.
6. Takes the speed from the speed profile: fast on straights, slow on turns, with braking before each turn.
7. Sets left = v (1 - k b), right = v (1 + k b), with b half the track width.
8. At the final waypoint, it stops.

The average costs time in the turns. In the host test, 2 poses raise the largest distance from the path from 15 mm to 26 mm. 3 poses raise it to 48 mm, and the test fails.

### Tone commands

Play a tone near the Pico 2 W (`RetoMicPDS/tools/tonos/`). The marker must be in view.

- Tone A (1000 Hz): the Zumo drives to P14, the start of the lap, with the camera only. It prints the distance from the turning center to P14 when it stops.
- Tone B (1600 Hz): the Zumo drives S3 to the center of the gradient board, then runs the floor adjust, as after a click.

The board center and the white corner are `BOARD_CENTER_*` and `BOARD_CORNER_*` in `WaypointLap_Zumo/main.c`. If you run `tools/waypoint_click.py calibrate` again, it prints new values for these lines.

### Clicked waypoint and floor adjust

1. Run `uv run --with matplotlib tools/waypoint_click.py click` on the laptop.
2. Click a point inside the red square.
3. The Zumo drives S3 to the point with the camera.
4. Inside the green ring, the Zumo moves S3 along the ray until the floor reading matches the gray table.

The floor adjust stops after `ADJUST_MAX_S` (10 s). The Zumo then stops where it is.

The path is built once from the waypoint table. A straight section is a line. A turn section is the circle arc that starts tangent to the previous straight and ends on the exit waypoint. This keeps the Zumo over the track in the 90-degree and 180-degree turns.

### Tuning for a faster lap

The values are in `WaypointLap_Zumo/follow.h`.

- `V_STRAIGHT` and `V_TURN` set the speeds. Raise them in small steps.
- Measure `M_PER_UNIT`. Run the Zumo straight at a known command, take the speed from the log (m/s), and divide by the command.
- Set `LATENCY_S` to the `frame_age_ms` of the camera JSON plus about 50 ms.
- If the Zumo cuts the turns, lower `LOOKAHEAD_PTS` or raise `K_TURN`. If it weaves on the straights, raise `LOOKAHEAD_PTS`.

### Host tests

Run these on the PC, without the Zumo:

```bash
cd WaypointLap_Zumo && gcc -O2 -I. test/test_follow.c follow.c -lm -o /tmp/test_follow && /tmp/test_follow
```

```bash
cd AlphaAngle_Zumo && gcc -I. test/test_alpha.c alpha.c -lm -o /tmp/test_alpha && /tmp/test_alpha
```

```bash
cd WaypointLap_Zumo && gcc -O2 -I. test/test_polar.c polar.c -lm -o /tmp/test_polar && /tmp/test_polar
```

`test_follow` simulates one lap. The camera sends 5 frames per second with a 150 ms delay and 3 mm and 2 degree noise. One track slips 5 %. If the Zumo skips a waypoint or goes more than 35 mm off the path, the test fails. `test_alpha` checks the handout example (alpha = 30 degrees).

## Alpha angle (gray-level terrain)

`AlphaAngle_Zumo/` measures the angle alpha between the line of the five line sensors and the tangent to the terrain arc at the center sensor S3. The gray level of the terrain changes with the distance from the white corner.

1. Read the five sensors (RC method, `line_sensors.c`). DN1 to DN5 are GP22 to GP18. The emitters are on GP26.
2. Convert each reading to the distance r_i from the white corner with the calibration table `GRAY_CAL` in `main.c`.
3. Sensor i is at s_i on the sensor line (`SENSOR_POS_M` in `alpha.h`). The positions come from the Stage 1 measurement: -45, -10, 0, 10 and 45 mm.
4. The law of cosines gives r_i^2 = r_3^2 + 2 s_i r_3 sin(alpha) + s_i^2.
5. Least squares over the five sensors: sin(alpha) = sum s_i (r_i^2 - r_3^2 - s_i^2) / (2 r_3 sum s_i^2).

To calibrate, put S3 on the terrain at known distances from the white corner and write the raw S3 value in `GRAY_CAL`. The table in the repo holds placeholder values. If a reading is outside the table, the program marks the angle as `UNCERTAIN`.

This program does not use CAN. GP18 to GP22 are free because the MCP2515 uses GP0 to GP3.

## Waypoint with the line sensors (gradient board)

`WaypointLap_Zumo/` also drives the center line sensor S3 to a waypoint that you click on the 1.5 m board. The board is white at one corner and darker with the distance r from that corner. The Zumo moves in polar coordinates (r, theta) around the white corner:

1. ALIGN: the Zumo pivots to face away from the corner, or toward it.
2. RADIAL: the Zumo drives straight until S3 reads the waypoint radius.
3. TURN: the Zumo pivots 90 degrees, to the tangent of the circle.
4. ARC: the Zumo follows the circle. The radius error from S3 steers it. The Zumo stops at the waypoint angle theta from the camera.

The line sensor controls the motion. The camera gives the heading for the two pivots and the angle where the arc ends. If the marker is out of view, the radial leg and the arc continue. After 3 s without the camera, the Zumo stops.

To run it:

1. Flash `LocalPositioning/` on the Pico 2 W and `WaypointLap_Zumo/` on the Zumo.
2. Run `python3 tools/waypoint_click.py calibrate`. Place S3 on (0.10, 0.10), (1.40, 0.10) and (0.10, 1.40) m from the white corner, and press Enter at each point. The tool writes `tools/board.json`.
3. Run `uv run --with matplotlib tools/waypoint_click.py click` and click a point. The Zumo prints `New waypoint`. If the marker is in view, the Zumo starts at once.
4. Fill `GRAY_CAL` in `WaypointLap_Zumo/main.c`. While the Zumo waits, it prints `floor raw` and `r_cam` (the radius from the camera) twice a second. The floor reading is the mean of S2, S3 and S4. Put the Zumo at several radii, copy the pairs sorted by reading, set `GRAY_CAL_PLACEHOLDER` to 0, and flash again.
5. To stop a trip, press button A. The Zumo ignores a waypoint that you click during a lap or a trip.

Measure `SENSOR_AHEAD_M` in `polar.h`, the distance from the turning center to S3. The calibration tool reads it from `polar.h`, and the Zumo uses it to place S3 from the marker position.

## FreeRTOS on two cores

Both boards run FreeRTOS SMP (one scheduler for both cores), as in Labs 1 and 2 of Activity 4.

`WaypointLap_Zumo/` runs on the RP2040 of the Zumo. `config/FreeRTOSConfig.h` is the lab template with `configNUMBER_OF_CORES` set to 2. Each task has a fixed core (core affinity).

| Task | Core | Priority | Work |
|------|------|----------|------|
| `SensorTask` | 0 | 3 | Reads the five line sensors every 10 ms. The read is a busy wait of up to 2.7 ms. |
| `CanTask` | 0 | 2 | Reads the MCP2515 every 1 ms. Decodes the pose (0x100), the waypoint (0x101) and the tone command (0x102). |
| `ControlTask` | 1 | 2 | Waits for button A, a tone or a click. Runs the lap or the trip, sets the motors, and prints. |

Core 0 waits for the sensors and talks to the MCP2515. At the same time, core 1 does the control math and the USB prints. In the old single loop, each 10 ms step of the waypoint mode waited for the sensor read first. Now each new S3 sample starts one control step on core 1. During that step, core 0 reads the next sample.

The tasks share data through four queues of length 1: the pose, the waypoint, the tone command and the floor sample. The writer uses `xQueueOverwrite`, so the reader always gets the latest value. `SensorTask` has the highest priority on core 0, so `CanTask` cannot interrupt the timing of the sensor discharge.

The Zumo prints the execution time of each task every 5 s while it waits, and once after each run. The line shows the average and maximum time per call, and the busy percent of each core. The `one core` value is the sum of both cores. It is the load of one core that does all the work. Use these lines for the time and efficiency analysis. The control time counts only `follow_step` or `polar_step`, not the prints.

The CAN driver now also reads the second receive buffer (RXB1). The Pico 2 W sends the pose and the waypoint about 1 ms apart. If the first frame is still in RXB0, the second frame goes to RXB1. Without RXB1, that frame is lost.

`LocalPositioning/` runs on the RP2350 of the Pico 2 W. Its `config/FreeRTOSConfig.h` adds the RP2350 settings (FPU on, no TrustZone).

| Task | Core | Priority | Work |
|------|------|----------|------|
| `NetTask` | 0 | 2 | Wi-Fi and lwIP in poll mode. Parses the camera pose and the clicked waypoint. |
| `CanTask` | 0 | 3 | Every 100 ms, sends the newest pose, the waypoint and the tone commands. |
| `AudioTask` | 1 | 3 | Runs Goertzel on each 100 ms block of the microphone and queues each new tone command. |

A CAN send without ACK can block for 1 s. In its own task, it does not stop the Wi-Fi or the audio. The ADC and the DMA fill the audio blocks on core 1, and `AudioTask` has 100 ms for each block. The pose and the waypoint use queues of length 1, because only the newest value matters. The tone commands use a queue of 4, because every command is an event.

The Pico prints `Audio timing (core 1)` every 5 s: the Goertzel time per block, the overruns and the measured Fs. On 2026-12-02 it showed about 0.3 to 1 ms per 100 ms block, 0 overruns and 16000.0 Hz.
