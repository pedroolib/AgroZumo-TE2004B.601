# AgroZumo requirements and status

This file lists the requirements of the challenge specification (`Challenge_JohnDeere_AD26.pdf`) and the status of each one in this repo. The requirement text keeps the sentence structure of the specification ("The X shall ..."), as the professor asked.

Status values:

| Status | Meaning |
|--------|---------|
| Done | The repo has the code or the hardware, and it ran on the robot. |
| Done, not tested | The code is in the repo and passes host tests, but it did not run on the robot. |
| Partial | Part of the requirement is done. The last column says what is missing. |
| Missing | Nothing is done yet. |
| Environment | The test terrain or the camera system meets it. The team does not implement it. |
| Optional | The specification marks it as optional, or it is an innovation item. |

## Changes to the specification

The professor said that the topics of the Analysis and Design of Algorithms module are not implemented. These changes remove them:

1. REQ-AUD-07 is removed. It asked for the lowest-cost path from the barn to the selected crop field.
2. REQ-CAM-07 now says "follow a predefined route". It asked to calculate the route back to the barn.
3. The Dijkstra row is removed from the support algorithms.

## 1. Customized shield and communication

| ID | Requirement | Status | Evidence or what is missing |
|----|-------------|--------|-----------------------------|
| REQ-COM-01 | The tractor shall incorporate a customized shield based on the Raspberry Pi Pico 2 W. | Done | PCBTractor with the Pico 2 W. |
| REQ-COM-02 | The shield shall include a microphone and suitable signal conditioning or digital audio circuitry to capture audio commands. | Done | MAX4466 on GP26 (ADC0), `RetoMicPDS/`. The deployment diagram does not show it yet. |
| REQ-COM-03 | The shield shall include a CAN controller and a 3.3 V-compatible CAN transceiver. | Partial | MCP2515 at 3.3 V. The TJA1050 is a 5 V transceiver, and its RXD output can reach 5 V at the 3.3 V MCP2515. Check the PCB for a divider, or justify the part. A 3.3 V transceiver (for example SN65HVD230) meets the text exactly. |
| REQ-COM-04 | The shield shall receive the tractor's estimated position and orientation (x, y, θ) wirelessly from the ceiling-camera positioning system. | Done | `LocalPositioning/`: Wi-Fi, UDP port 5000, JSON, marker 3. |
| REQ-COM-05 | The shield shall transmit the received position and orientation to the Zumo 2040 through the CAN bus. | Done | CAN ID 0x100, DLC 6. If a new pose arrived, the Pico 2 W sends it at the next 100 ms tick. |
| REQ-COM-06 | The shield shall transmit detected tone commands and their confidence or magnitude values to the Zumo 2040 through the CAN bus. | Done | Frame 0x102 (field, amplitude, sequence number). On 2026-12-02 a 1000 Hz tone from a speaker reached the Zumo as "crop field A". |
| REQ-COM-07 | CAN messages shall include message identifiers, sequence numbers or timestamps, and error-detection information. | Done | IDs, the CAN CRC and ACK, and a sequence number in 0x100 and 0x102. The Zumo counts lost LPdata frames. 0x101 has no free byte, so its 5 repeats are grouped by a 1 s pause. |

## 2. Audio processing and crop-field selection

| ID | Requirement | Status | Evidence or what is missing |
|----|-------------|--------|-----------------------------|
| REQ-AUD-01 | Each crop field shall be associated with a predefined audio-tone frequency or sequence of frequencies. | Done | Field A = 1000 Hz, field B = 1600 Hz (`config.h`). |
| REQ-AUD-02 | The shield shall sample the microphone signal at a sampling frequency sufficient to detect all command tones. | Done | 16 kHz with ADC and DMA. On 2026-12-02 the Pico measured 16000.0 Hz with 0 overruns. |
| REQ-AUD-03 | The system shall apply a digital filter to the sampled audio or extracted signal-energy measurements to reduce noise and prevent unstable tone decisions. | Partial | A tone must win 3 windows in a row (300 ms), and the block mean is removed. The PDS professor asked for no FIR or IIR filter in this phase, so the filter waits for the noise phase. |
| REQ-AUD-04 | The system shall use an algorithm to measure the spectral energy at each predefined command frequency. | Done | Goertzel with 100 ms windows (N = 1600). The FFT checks it. |
| REQ-AUD-05 | The system shall reject ambiguous commands when two or more tone frequencies have similar magnitudes or when the signal-to-noise ratio is insufficient. | Done | The winner must be 4 times the other tone (about 12 dB) and above a calibrated threshold. |
| REQ-AUD-06 | A valid tone command shall select the corresponding crop field as the tractor's destination. | Done, not tested | Tone A drives the Zumo to P14 (lap start). Tone B drives it to the center of the gradient board. Not tested on the track yet. |
| ~~REQ-AUD-07~~ | Removed (Analysis and Design of Algorithms module). | | |

## 3. Crop-field operation using camera-based localization

| ID | Requirement | Status | Evidence or what is missing |
|----|-------------|--------|-----------------------------|
| REQ-CAM-01 | The ceiling-camera system shall estimate the tractor's x-coordinate, y-coordinate, and heading angle θ. | Environment | The camera PC sends x, y and angle for each marker. |
| REQ-CAM-02 | A digital filter shall be applied to a window of consecutive position or heading measurements to reduce camera-position jitter. | Done, not tested | Moving average of the last 2 poses in `follow.c`, heading as a unit vector. 3 poses made the host test fail (48 mm), so 2 is the limit. |
| REQ-CAM-03 | The tractor shall use the filtered position and orientation to calculate its distance and heading error relative to the next waypoint. | Done, not tested | Pure pursuit uses the averaged pose for the heading error to a point 9 cm ahead and the distance to the path. |
| REQ-CAM-04 | A waypoint shall be considered reached only when the tractor remains within a specified tolerance for a defined time. | Removed from the firmware | The crop-field mission was removed on 2026-12-02. Tone A and B now drive to P14 and to the board center. The old code is in commit f713c42. |
| REQ-CAM-05 | The tractor may perform a simulated agricultural operation at designated waypoints, using the buzzer, and RGB LEDs to represent actions such as planting, inspecting, spraying, or harvesting. | Optional | Not done. |
| REQ-CAM-06 | The tractor shall count and record the completed work waypoints. | Removed from the firmware | The crop-field mission was removed on 2026-12-02. Tone A and B now drive to P14 and to the board center. The old code is in commit f713c42. |
| REQ-CAM-07 | When all required field waypoints have been completed, the tractor shall follow a predefined route back to the barn. | Removed from the firmware | The crop-field mission was removed on 2026-12-02. Tone A and B now drive to P14 and to the board center. The old code is in commit f713c42. |
| REQ-CAM-08 | Additional localization information may include wheel encoder measurements, tractor orientation, to identify excessive wheel slip or localization errors. | Optional | Not done. If the Zumo is more than 10 cm from the path, the lap stops. |

## 4. Crop-field operation using gray

| ID | Requirement | Status | Evidence or what is missing |
|----|-------------|--------|-----------------------------|
| REQ-LOC-01 | The Zumo 2040 shall acquire reflectance measurements using its downward-facing reflectance sensor array. | Done | RC timing on GP18 to GP22 (`line_sensors.c`, Stage 1). |
| REQ-LOC-02 | The system shall operate within a square localization area measuring a minimum of 1.5 m × 1.5 m. | Environment | 1.5 m gradient board. |
| REQ-LOC-03 | The localization terrain shall contain distinguishable gray levels ranging from a dark region at one corner to a white region at the opposite corner. | Environment | Gradient board. |
| REQ-LOC-04 | One corner of the terrain shall be defined as the white reference corner and as the origin of the reflectance gradient. | Environment | `waypoint_click.py calibrate` finds this corner in the camera frame. |
| REQ-LOC-05 | The gray level of the terrain shall vary as a function of the radial distance from the white reference corner. | Environment | Gradient board. |
| REQ-LOC-06 | The terrain shall become progressively darker as the radial distance from the white reference corner increases. | Environment | Gradient board. |
| REQ-LOC-07 | The system shall perform a calibration procedure that relates reflectance sensor measurements to known radial distances from the white reference corner. | Partial | The procedure exists: Stage 1 `zumo_tools.py fit`, and the `S3 raw` and `r_cam` printout. The values in `GRAY_CAL` are placeholders. |
| REQ-LOC-08 | The calibration procedure shall include measurements from representative positions distributed throughout the 1.5 m × 1.5 m terrain. | Partial | The procedure supports it. The measurements are not done yet. |
| REQ-LOC-09 | The system shall combine measurements from multiple reflectance sensors to determine a representative floor reflectance measurement. | Done | The floor reading is the mean of S2, S3 and S4. `AlphaAngle_Zumo` uses all five sensors. |
| REQ-LOC-10 | The system shall filter or average reflectance measurements to reduce sensor noise and short-term variations. | Done, not tested | Low-pass filter on the radius in `polar.c` (`R_FILTER`). |
| REQ-LOC-11 | The system shall determine whether the current reflectance measurement falls within the calibrated reflectance range. | Done | `gray_in_range` in `alpha.c` checks the reading against the calibration table. |
| REQ-LOC-12 | Measurements outside the calibrated range shall be identified as invalid or uncertain. | Done | Out of range, the waypoint mode keeps the filtered radius and prints "out of range", and the alpha program prints "UNCERTAIN". |
| REQ-LOC-13 | The system shall support a localization mode in which the stored calibration model is used to estimate the tractor's radial position. | Done, not tested | Clicked-waypoint mode of `WaypointLap_Zumo`. The professor asked for a demonstration on the gray-level track at the final presentation. |
| REQ-LOC-14 | Additional localization information may include wheel encoder measurements, tractor orientation, or camera-based position measurements to identify excessive wheel slip or localization errors. | Partial | The waypoint mode uses the camera angle, and it prints `r_sensor` beside `r_cam`. It does not flag a mismatch. |

## 5. Innovation additions (optional)

| ID | Requirement | Status |
|----|-------------|--------|
| REQ-ZUM-01 | The quadrature encoders shall measure wheel speed, traveled distance, and differences between the left and right tracks. | Optional, not done |
| REQ-ZUM-02 | The motor controllers shall provide closed-loop or corrected differential-drive motion. | Optional, partial: the camera closes the loop, and `K_TURN` corrects for track slip |
| REQ-ZUM-03 | The reflectance sensors shall support boundary, row, line, or marker detection. | Optional, not done |
| REQ-ZUM-04 | The proximity sensors shall provide short-range obstacle detection. | Optional, not done |
| REQ-ZUM-05 | The IMU shall support terrain classification, heading estimation, stability monitoring, and slip detection. | Optional, not done |
| REQ-ZUM-06 | Battery voltage shall be monitored, and the tractor shall return to the barn or stop safely when the voltage falls below a defined threshold. | Optional, not done |
| REQ-ZUM-07 | The three pushbuttons shall provide start, pause/resume, and emergency stop or mode selection functions. | Optional, partial: button A starts a lap and stops a trip |
| REQ-ZUM-08 | The RGB LEDs shall indicate tractor states such as waiting, listening, navigating, working, avoiding an obstacle, returning, and fault. | Optional, not done |
| REQ-ZUM-09 | The OLED shall display system status and diagnostic information. | Optional, not done |
| REQ-ZUM-10 | The buzzer shall provide audible confirmation, warnings, and task-completion signals. | Optional, not done |

## Support algorithms

| Algorithm | Required application | Status |
|-----------|----------------------|--------|
| Moving average | Filter camera position, proximity measurements, audio energy, reflectance readings, and IMU measurements. | Done: camera pose (2 poses), floor reading (mean of 3 sensors and a low-pass filter). |
| Goertzel | Efficient detection of the predefined crop-selection tones. | Done |
| FFT | Full audio-spectrum analysis, noise estimation, calibration, and Goertzel verification. | Done |
| ~~Dijkstra~~ | Removed (Analysis and Design of Algorithms module). | |

## Course requirement: FreeRTOS on both cores

The course asks for FreeRTOS with the work split across the two cores, as in the labs of Activity 4.

| Board | Status |
|-------|--------|
| Zumo 2040 (`WaypointLap_Zumo`) | Done: SensorTask and CanTask on core 0, ControlTask on core 1. On 2026-12-02 it ran on the Zumo, received the pose by CAN and printed the timing (sensor 100 Hz, CAN 1 kHz, core 0 busy about 6 %). A full lap with this firmware is not done yet. |
| Pico 2 W (`LocalPositioning`) | Done: NetTask and CanTask on core 0, AudioTask on core 1. Tested on 2026-12-02: Wi-Fi, CAN with sequence numbers, and tone detection. `RetoMicPDS/pds_pico` stays a single-loop diagnostic firmware. |

## Professor feedback on the second delivery (grade 87)

| Item | Comment | Action |
|------|---------|--------|
| Context diagram | Larger font. The AA batteries are inside the AgroZumo. Add the environment noise, the tones from the operator and the gray-level reflectance of the terrain. | Edit `docs/context.dot`. |
| Requirements table | Use the sentence structure of the specification. Talk to the professor. | Use this file. |
| Deployment diagram | The microphone is missing. Use the standard boxes for the interfaces, without arrows. Name the boxes with the interfaces. | Edit `docs/deployment.dot`. |
| Activity diagram | Use swimlanes, as in class. Larger font. | Edit `docs/activity.dot`. |
| Turns | Explain to the professor how the team implemented the turns. | See the notes below. |
| Alpha angle | Approach described, but no test of the code. | Demonstrate it on the gray-level track at the final presentation. |
| Final delivery | Add the reflections and the bibliography. | |

How the turns work, for the talk with the professor:

1. `follow_init` builds the path once from the waypoint table. A turn section is a circle arc that starts tangent to the previous straight and ends on the exit waypoint.
2. The speed profile slows the Zumo before each turn (`DECEL_PER_PT`) and keeps it at `V_TURN` on the arc.
3. Pure pursuit steers to a point 9 cm ahead on the arc. The curvature is `k = 2 sin(alpha) / distance`.
4. `K_TURN = 1.15` turns harder than the geometry asks, because the tracks slip in the turns.
5. The pose is moved forward by 150 ms (`LATENCY_S`) before each step, so the Zumo does not turn late.
6. If the heading error is above 70 degrees, the Zumo spins in place.
