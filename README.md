# Alex to the Rescue

### Tele-operated search and rescue robot with a Raspberry Pi, an Arduino Mega, LiDAR SLAM and a robotic arm.

![C++](https://img.shields.io/badge/C++-00599C?style=for-the-badge&logo=cplusplus&logoColor=white)
![Arduino](https://img.shields.io/badge/Arduino_Mega-00878F?style=for-the-badge&logo=arduino&logoColor=white)
![AVR](https://img.shields.io/badge/Bare--metal_AVR-555555?style=for-the-badge&logo=microchip&logoColor=white)
![Raspberry Pi](https://img.shields.io/badge/Raspberry_Pi-A22846?style=for-the-badge&logo=raspberrypi&logoColor=white)
<br>
![Python](https://img.shields.io/badge/Python-3776AB?style=for-the-badge&logo=python&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS_2_Humble-22314E?style=for-the-badge&logo=ros&logoColor=white)
![Docker](https://img.shields.io/badge/Docker-2496ED?style=for-the-badge&logo=docker&logoColor=white)
![Tailscale](https://img.shields.io/badge/Tailscale-242424?style=for-the-badge&logo=tailscale&logoColor=white)
![Foxglove](https://img.shields.io/badge/Foxglove-6F3BE8?style=for-the-badge&logo=foxglove&logoColor=white)

Alex is a four-wheeled robot built for the Moonbase SG search and rescue challenge: drive through an unknown 3 m × 3 m arena, find the supply zones and deliver medpaks to injured astronauts. Two operators drive it remotely. One handles navigation from a terminal on the Raspberry Pi, using a live SLAM map, a low-resolution camera and a colour sensor. The other controls the four-joint robotic arm from a laptop over a TLS-encrypted link. The Raspberry Pi handles sensing, networking and mapping, and an Arduino Mega runs the motors, the arm and the emergency stop with bare-metal AVR code.

![Alex, side view](docs/images/alex_side_view.jpg)

**CG2111A Engineering Principles and Practice II, NUS**<br>
**Team B02-G9 | Semester 2 AY2025/2026**

---

## Contents

- [How it works](#how-it-works)
- [Gallery](#gallery)
- [Hardware](#hardware)
- [Repository layout](#repository-layout)
- [Setting up](#setting-up)
- [Driving Alex](#driving-alex)
- [SLAM mapping](#slam-mapping)
- [Pi to Arduino protocol](#pi-to-arduino-protocol)
- [Safety](#safety)
- [Earlier iterations](#earlier-iterations)
- [Lessons learnt](#lessons-learnt)
- [Team](#team)
- [References](#references)

---

## How it works

```mermaid
flowchart LR
    subgraph OP["Operators"]
        O1["Operator 1<br/>navigation terminal<br/>(pi_sensor.py over SSH)"]
        O2["Operator 2 laptop<br/>arm control client"]
        FG["Foxglove Studio<br/>live SLAM map"]
    end
    subgraph PI["Raspberry Pi"]
        PS["pi_sensor.py<br/>keyboard loop, camera, LiDAR"]
        RL["relay.py<br/>TLS server, port 65432"]
        DK["Docker: ROS 2 Humble<br/>lidar_node + slam_toolbox"]
    end
    subgraph MEGA["Arduino Mega"]
        FW["alex.ino<br/>command dispatcher"]
        MOT["4 DC motors<br/>L293D shield"]
        ARM["4-servo arm<br/>Timer5 PWM"]
        COL["TCS3200<br/>colour sensor"]
        ES["E-stop button<br/>INT3"]
    end
    O1 --> PS
    O2 -- "TLS over Tailscale" --> RL
    RL <--> PS
    PS -- "USB serial, 9600 baud<br/>103-byte frames" --> FW
    FW -. "responses" .-> PS
    FW --> MOT
    FW --> ARM
    FW --> COL
    ES --> FW
    LIDAR["RPLIDAR"] --> DK
    CAM["Pi camera"] --> PS
    DK -- "foxglove_bridge<br/>WebSocket" --> FG
```

**Two processors.** The Raspberry Pi does everything that needs an operating system: it reads the keyboard, talks to the camera and LiDAR, serves the second operator over the network and runs the SLAM stack. The Arduino Mega does everything that needs hard timing: motor PWM through an L293D shield, servo pulses from Timer5, colour frequency counting and the E-stop interrupt. The Mega runs a single polling loop with no OS, so its response time doesn't depend on what the Pi is doing.

**Pi to Arduino link.** The two boards exchange fixed 103-byte frames over USB serial at 9600 baud: a two-byte magic word `0xDEAD`, a 100-byte `TPacket` and an XOR checksum. On the Arduino side the UART is driven directly at register level with interrupt-driven ring buffers (128-byte TX, 256-byte RX). A corrupted or misaligned frame is dropped and the receiver scans forward to the next magic word. See [Pi to Arduino protocol](#pi-to-arduino-protocol).

**Two operators.** Operator 1 drives with W/A/S/D in a raw-mode terminal on the Pi, so keys register without pressing Enter. Operator 2 runs a client on a laptop that connects to the Pi over Tailscale, sends arm commands such as `b 90`, and sees every packet the Arduino sends back. The link is TCP with TLS 1.2 or later, each message carrying a 4-byte length prefix and one 103-byte frame. Splitting navigation and manipulation between two people meant neither had to switch modes during a run.

**Mapping.** ROS 2 Humble runs in Docker on the Pi. A custom `lidar_node` publishes the RPLIDAR scans on `/scan`, `slam_toolbox` builds the map in asynchronous mode so it never holds up the control loop, and `foxglove_bridge` streams `/map`, `/scan` and `/tf` to Foxglove Studio on a laptop. Drawing the map on the laptop keeps the Pi's CPU free for driving.

---

## Gallery

|                                                  |                                                    |
| :----------------------------------------------: | :------------------------------------------------: |
| ![Alex side view](docs/images/alex_side_view.jpg) | ![Alex front view](docs/images/alex_front_view.jpg) |
|        Side view: arm, Pi mount and E-stop        |       Front view: LiDAR and colour sensor        |

**System architecture**

![System architecture diagram](docs/images/system_architecture.png)

The full design is in the [final report](docs/CG2111A_B02-G9_Final_Report.pdf).

---

## Hardware

| Part                         | Role                                                                    |
| ---------------------------- | ----------------------------------------------------------------------- |
| Raspberry Pi + Pi camera     | High-level control, networking, camera frames, SLAM in Docker           |
| Arduino Mega 2560            | Low-level control: motors, arm, colour sensor, E-stop                   |
| L293D motor shield (AFMotor) | Drives 4 DC motors (front left M4, front right M1, back left M3, back right M2) |
| RPLIDAR                      | 360° distance scans for mapping                                         |
| 4-DOF servo arm              | Base, shoulder, elbow and gripper servos on Mega pins 62 to 65 (PORTK)  |
| TCS3200 colour sensor        | S0 to S3 on pins 23, 25, 27, 29; OUT on pin 49                          |
| Latching E-stop button       | Pin 18 (INT3), active low with the internal pull-up                     |
| Batteries                    | 8-cell and 6-cell packs for motors and servos, separate pack for the Pi |

**Layout.** The chassis has two decks. The bottom deck holds the motors, the Mega and the LiDAR, mounted low so it sees short obstacles at wheel height. The top deck carries the arm, the motor batteries and a raised stand for the Pi and camera.

**Separate power for the Pi.** The Pi and camera run off their own battery, so a voltage dip when the motors pull hard can't brown out the computer mid-run.

---

## Repository layout

```
CG2111A/
├── arduino/
│   └── alex/                 Mega firmware: open alex.ino in the Arduino IDE
│       ├── alex.ino          setup, main loop, command dispatcher, E-stop ISR, colour sensor
│       ├── robotlib.ino      motor control with the AFMotor library
│       ├── arm_driver.*      Timer5 servo PWM, smooth moves, joint limits
│       ├── serial_driver.h   bare-metal USART driver, ring buffers, frame sync
│       └── packets.h         TPacket struct, command and response codes
├── pi/                       runs on the Raspberry Pi
│   ├── pi_sensor.py          Operator 1 terminal and main control loop
│   ├── packets.py            Python mirror of packets.h
│   ├── alex_camera.py        greyscale camera capture and terminal rendering
│   ├── lidar/                RPLIDAR connect and scan helpers
│   ├── lidar_example_cli_plot.py   draws a LiDAR scan in the terminal
│   ├── second_terminal/      relay.py: TLS server that bridges Operator 2 to the Arduino
│   ├── slam/                 standalone terminal SLAM viewer (BreezySLAM), an earlier mapping approach
│   ├── pyrplidar/            vendored RPLIDAR library (MIT)
│   ├── setup_environment.sh  creates env/ and installs dependencies
│   └── install_slam.sh       installs BreezySLAM and textual for slam/
├── operator_client/
│   └── second_terminal/      Operator 2 arm control client (TLS)
├── ros/                      ROS 2 Humble SLAM stack
│   ├── Dockerfile            image with slam_toolbox, rplidar_ros, foxglove and shell aliases
│   ├── docker-compose.yml    runs the container with the LiDAR and Mega passed through
│   ├── slam_config.yaml      slam_toolbox parameters (Ceres solver, async mapping)
│   ├── force_pi.xml          Fast DDS profile that pins ROS traffic to the Tailscale interface
│   ├── start_docker.bat      opens a shell in the container on a Windows laptop
│   └── src/lidar_launch/     custom ROS 2 package: publishes RPLIDAR scans on /scan
├── extras/                   earlier iterations, not part of the final build
│   ├── arm_miniproject/      first bare-metal arm controller, before and after calibration
│   └── sensor_miniproject/   first Pi + Arduino sensor stack
└── docs/                     final report and images
```

---

## Setting up

### 1. Arduino firmware

1. Install the [Arduino IDE](https://www.arduino.cc/en/software) and the **Adafruit Motor Shield library (v1)**, which provides `AFMotor.h`.
2. Open `arduino/alex/alex.ino`. The IDE loads the other files in the folder as tabs.
3. Pick **Arduino Mega or Mega 2560** as the board and upload.

`serial_driver.h` has `USE_BAREMETAL_SERIAL 1`, so the sketch uses its own USART driver instead of `Serial`. Leave the Serial Monitor closed while the Pi is connected, since both would compete for the same port.

### 2. Raspberry Pi

```bash
cd pi
bash setup_environment.sh       # creates env/ and installs pyrplidar and the other dependencies
source env/bin/activate
```

The scripts expect the Arduino on `/dev/ttyACM0` and the LiDAR on `/dev/ttyUSB0`. Change `PORT` at the top of `pi_sensor.py` and `lidar/alex_lidar.py` if yours differ.

### 3. TLS certificate

Operator 2's link is encrypted, so the Pi needs a certificate and key. They aren't committed: generate your own on the Pi, with the Pi's Tailscale IP in the certificate so the client's hostname check passes.

```bash
cd pi
mkdir -p certs
openssl req -x509 -newkey rsa:2048 -nodes -days 365 \
  -keyout certs/server.key -out certs/server.crt \
  -subj "/CN=alex" \
  -addext "subjectAltName=DNS:localhost,DNS:raspberrypi,IP:127.0.0.1,IP:<PI_TAILSCALE_IP>"
```

Copy **only** `server.crt` to the operator laptop, into `operator_client/certs/`. The key stays on the Pi. `.gitignore` keeps both out of the repository.

### 4. Operator 2 laptop

1. Install [Tailscale](https://tailscale.com/) on the laptop and the Pi and join both to the same tailnet.
2. Set `PI_HOST` in `operator_client/second_terminal/second_terminal.py` to the Pi's Tailscale IP.
3. Put `server.crt` in `operator_client/certs/`.

The client only needs the Python standard library.

---

## Driving Alex

Start the Pi side first. It opens the serial port, then waits up to five minutes for Operator 2 to connect before carrying on without them.

```bash
# Operator 1, on the Pi (over SSH)
cd pi && source env/bin/activate
python3 pi_sensor.py
```

```bash
# Operator 2, on the laptop
cd operator_client
python3 -m second_terminal.second_terminal
```

### Operator 1: navigation (`pi_sensor.py`)

Keys act immediately, without Enter.

| Key       | Action                                                                     |
| --------- | -------------------------------------------------------------------------- |
| **W / S** | Drive forward / backward while held                                        |
| **A / D** | Turn left / right on the spot while held (turns run at full PWM)          |
| **+ / -** | Raise / lower drive speed by 25 (PWM 0 to 255, starts at 125)              |
| **C**     | Read the colour sensor: red, green and blue frequencies in Hz              |
| **P**     | Capture one 80 × 44 greyscale camera frame (15 per run)                    |
| **L**     | Take one LiDAR scan and draw it in the terminal                            |
| **E**     | Software E-stop                                                            |

Releasing a movement key stops the robot within 150 ms (see [Safety](#safety)).

### Operator 2: arm (`operator_client`)

Type a command and press Enter. Angles are in degrees.

| Command   | Action                                                          | Firmware limit |
| --------- | --------------------------------------------------------------- | -------------- |
| `b <deg>` | Rotate the base                                                 | 0 to 180       |
| `s <deg>` | Move the shoulder                                               | 25 to 175      |
| `e <deg>` | Move the elbow                                                  | 25 to 175      |
| `g <deg>` | Open or close the gripper                                       | 20 to 90       |
| `v <n>`   | Set arm speed: degrees stepped per update is n / 10 (default 15) |                |
| `x`       | Software E-stop                                                 |                |
| `q`       | Disconnect                                                      |                |

Out-of-range angles are clamped to the limits above, and every move is interpolated step by step so the arm doesn't jerk and drop the medpak. Operator 2 also sees every response and status packet from the Arduino, so both operators always know whether the robot is stopped.

---

## SLAM mapping

Build and start the container on the Pi, then open a shell in it:

```bash
cd ros
docker compose up -d --build
docker exec -it ros_slam bash
cd /ros2_ws && colcon build && source install/setup.bash
```

Then run each of these in its own shell inside the container. The aliases come from the `Dockerfile`.

| Shell | Command                                                                     | What it does                                            |
| ----- | --------------------------------------------------------------------------- | ------------------------------------------------------- |
| 1     | `start_bridge`                                                              | Foxglove WebSocket bridge                               |
| 2     | `ros2 run lidar_launch lidar_node`                                          | Team LiDAR node, publishes `/scan` (or `start_lidar` for the stock `rplidar_ros` driver) |
| 3     | `start_tf`                                                                  | Static transform from `base_link` to `laser`            |
| 4     | `ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file /ros2_ws/slam_config.yaml` | Asynchronous SLAM with the team's parameters (`start_slam` runs it with inline parameters) |

`docker-compose.yml` mounts `src/` into the container. To use `slam_config.yaml` at the path above, add `- ./slam_config.yaml:/ros2_ws/slam_config.yaml` under `volumes`, or pass its path wherever you keep it.

On the laptop, open [Foxglove Studio](https://foxglove.dev/), choose **Open connection → Foxglove WebSocket** and connect to `ws://<PI_TAILSCALE_IP>:8765`. Add a Map panel for `/map` and a 3D panel for `/scan` and `/tf`.

`ROS_DOMAIN_ID` is 30. `force_pi.xml` restricts Fast DDS to the Pi's Tailscale address; edit the IP in it to match yours.

There's no wheel odometry, so `odom_frame` is set to `base_link` and `slam_toolbox` estimates motion from scan matching alone. Graph optimisation (Ceres) and loop closure correct the drift that builds up.

---

## Pi to Arduino protocol

Defined in `arduino/alex/packets.h` and mirrored in `pi/packets.py` and `operator_client/second_terminal/packets.py`. The three files have to stay in sync.

```
| 0xDE | 0xAD |          TPacket (100 bytes)          | XOR checksum |
   2 bytes magic                                          1 byte       = 103 bytes
```

```c
typedef struct {
    uint8_t  packetType;   // COMMAND / RESPONSE / MESSAGE
    uint8_t  command;      // command or response code
    uint8_t  dummy[2];     // padding for alignment
    char     data[32];     // ASCII payload
    uint32_t params[16];   // numeric parameters
} TPacket;
```

The checksum is the XOR of all 100 payload bytes. A frame with a bad checksum is discarded and the receiver resumes scanning for `0xDEAD`.

| Command                               | Code | Action                           |
| ------------------------------------- | ---- | -------------------------------- |
| `COMMAND_ESTOP`                       | 0    | Software E-stop                  |
| `COMMAND_COLOR`                       | 1    | Read the colour sensor           |
| `COMMAND_BOT_FORWARD`                 | 2    | Drive forward                    |
| `COMMAND_BOT_BACKWARD`                | 3    | Drive backward                   |
| `COMMAND_BOT_LEFT`                    | 4    | Turn left                        |
| `COMMAND_BOT_RIGHT`                   | 5    | Turn right                       |
| `COMMAND_CHANGE_MOTOR_SPEED_INCREASE` | 6    | Speed up                         |
| `COMMAND_CHANGE_MOTOR_SPEED_DECREASE` | 7    | Slow down                        |
| `COMMAND_STOP`                        | 8    | Stop all motors                  |
| `COMMAND_ARM`                         | 9    | `params[0]` joint letter, `params[1]` angle |

| Response      | Code | Payload                                                     |
| ------------- | ---- | ----------------------------------------------------------- |
| `RESP_OK`     | 0    | Acknowledgement                                             |
| `RESP_STATUS` | 1    | `params[0]`: 0 running, 1 stopped                           |
| `RESP_COLOR`  | 2    | `params[0..2]`: red, green, blue frequency in Hz            |

**Colour sensing.** For each channel the Mega selects the filter with S2/S3, counts rising edges on the sensor's output for 100 ms, and multiplies by 10 to get a frequency in Hz. The operator reads the dominant channel to identify the floor marker.

---

## Safety

**Hardware E-stop.** The latching button on pin 18 fires `INT3` on every edge. Pushing it in stops every motor and puts the Mega in the STOPPED state, where it ignores commands; releasing it resumes. The firmware follows the pin level rather than counting presses, so a broken wire reads as pressed and the robot stays stopped. Edges are debounced in software (125 ms).

**Software E-stop is one way.** `E` from Operator 1 or `x` from Operator 2 sends `COMMAND_ESTOP`, which can stop the robot but never restart it. Only the physical button resumes, so a stray packet can't set the robot moving again.

**Dead-man switch.** While a movement key is held, the Pi keeps sending the command. If no movement key arrives for 150 ms, it sends `COMMAND_STOP`, so a dropped connection or a released key always stops the robot.

**State stays in sync.** The Mega reports every E-stop change with `RESP_STATUS`. The Pi stops sending commands while the robot is stopped, and relays the status to Operator 2.

---

## Earlier iterations

`extras/` keeps two earlier stages of the project for reference. Neither is part of the final build.

| Folder                                       | What it shows                                                                                                                         |
| -------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------- |
| `arm_miniproject/serial_arm_bare_metal/`     | First arm controller: Timer1 servo PWM on PORTC driven by text commands, with the full 0 to 180° allowed on every joint             |
| `arm_miniproject/serial_arm_bare_metal_v2/`  | The same controller after measuring the real arm, with tighter per-joint limits. The final `arm_driver.cpp` grew out of this, moved to Timer5 and PORTK |
| `sensor_miniproject/`                        | First framed Pi to Arduino link with the colour sensor, camera and LiDAR, before motors, the arm, the relay and TLS were added        |

---

## Lessons learnt

- **Integration takes longer than the parts.** Movement, sensing and networking each worked alone, but packet formats and timing weren't pinned down early, and joining them took more debugging than building them.
- **Test under run conditions.** Most testing happened in a calm, predictable setting. Communication lag, operator reaction time and noisy sensor readings only showed up properly on the day, and the run was slower because of it.
- **Practise as a team.** The system worked, but more full rehearsals with both operators would have made the final run much smoother.
- **Tune early.** SLAM parameters in particular needed more time than was left at the end of the project.

---

## Team

| Member                 | Sub-team            | Components                                                                                         |
| ---------------------- | ------------------- | -------------------------------------------------------------------------------------------------- |
| **Khushi Madnani**     | Software            | Raspberry Pi system (camera and LiDAR), Arduino control system, system integration, report compilation |
| **Goh Rou Hui Ashley** | Hardware            | Assembly and hardware troubleshooting, final run driver (SLAM, camera, arm and motors), report graphics |
| **Amit Manoj**         | Software            | Raspberry Pi system (camera and LiDAR), Arduino servo arm                                          |
| **Oliver Koh**         | Hardware + Software | Assembly, debugging, software logic, TLS and communications                                        |

The starting templates for the Pi scripts, the Arduino sketch and the relay came from the CG2111A studios.

---

## References

- Microchip, [ATmega640/1280/1281/2560/2561 datasheet](https://ww1.microchip.com/downloads/en/DeviceDoc/ATmega640-1280-1281-2560-2561-DataSheet-DS40002211A.pdf)
- Slamtec, [RPLIDAR documentation](https://www.slamtec.com/en/Lidar)
- Open Robotics, [ROS 2 Humble documentation](https://docs.ros.org/en/humble/)
- S. Macenski, [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox)
- [PyRPlidar](https://github.com/Hyun-je/pyrplidar) (MIT), vendored in `pi/pyrplidar/`
- Clearpath Robotics, [Husky UGV](https://clearpathrobotics.com/husky-unmanned-ground-vehicle/), reviewed in the report alongside RAPOSA
