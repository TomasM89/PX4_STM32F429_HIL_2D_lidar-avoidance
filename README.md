# PX4 Hardware-in-the-Loop UAV Test Bench (STM32F429 + Gazebo Harmonic)

An Embedded Hardware-in-the-Loop (HIL) test bench that runs the PX4 autopilot on a
non-native STM32F429 microcontroller and validates autonomous guidance and 2D-LiDAR
obstacle avoidance against a simulated X500 quadrotor in Gazebo Harmonic. The
flight-control loop runs on real embedded hardware, while a **Docker** container on the host
runs the simulator and the communication bridges that close the loop.

*Author: Tomas Mihalik (Student ID 240056365)
*Programme: MSc Robotics, AI and Autonomous Systems — City St George's, University of London
*Supervisor: Prof. Nabil Aouf

---

## System overview

```
        ┌──────────────────────── Docker container (ROS 2 Jazzy + Gazebo Harmonic) ───────────────────────┐
        │                                                                                                  │
        │   Gazebo Harmonic ──IMU/baro/GPS/LiDAR──►  gz_hil_bridge.py ──┐                                  │
        │   (x500_lidar_2d,                                             │  HIL_SENSOR / HIL_GPS            │
        │    avoidance world)  ◄── rotor rad/s ── ros_gz_bridge ◄── motor_bridge.py ◄──┐                   │
        └──────────────────────────────────────────────────────────────┼─────────────┼───────────────────┘
                                                                        │             │ HIL_ACTUATOR_CONTROLS
                                             (host)  bridge.py  ◄───────┴─────────────┘
                                                        │ serial COM4 @ 921600 (USB-to-UART)
                                                        ▼
                                             STM32F429 running PX4 (custom firmware)
```

The three Python bridges and the standard `ros_gz_bridge` run **inside the Docker
container**; `bridge.py` runs on the **Windows host** because it owns the physical COM4
serial port to the board.

---

## Repository structure

```
.
├── bridges/
│   ├── bridge.py           # Host serial bridge: COM4 <-> UDP 14560 / TCP 14580
│   ├── gz_hil_bridge.py    # Gazebo -> board sensor stream (HIL_SENSOR / HIL_GPS)
│   └── motor_bridge.py     # PX4 HIL_ACTUATOR_CONTROLS -> Gazebo rotor speeds
├── worlds/
│   ├── avoidance.sdf       # Gazebo world with two obstacles (box + sphere)
│   └── x500_lidar_2d/      # X500 model with the 2D-LiDAR sensor
├── firmware/
│   └── f429-disc/          # Custom PX4/NuttX board-support package for the STM32F429I-DISC1
├── avoid_altctl.py         # Rule-based (if-condition) 2D-LiDAR avoidance guidance
├── sim.sh                  # Container-side launcher (server, spawn, sensors, motors, rosbridge)
├── Dockerfile              # Container image (ROS 2 Jazzy + Gazebo Harmonic + PX4 toolchain)
├── LICENSE
└── README.md
```

> Adjust the folder names to match how you actually lay the files out — the structure above
> is a suggestion that keeps the bridges, world and firmware clearly separated.

---

## Components

### 1. Communication bridges

The bridges form the closed HIL loop between the embedded board and the simulator.

| File | Runs on | Role |
|---|---|---|
| `bridge.py` | Windows host | Opens the serial link to the STM32F429 on **COM4 @ 921600 baud** and forwards MAVLink both ways over **UDP 14560** and **TCP 14580** (also to QGroundControl). |
| `gz_hil_bridge.py` | Container | Subscribes to the Gazebo IMU, magnetometer, barometer and GPS topics and streams them to the board as **HIL_SENSOR** and **HIL_GPS** messages. |
| `motor_bridge.py` | Container | Receives PX4 **HIL_ACTUATOR_CONTROLS**, converts the normalised commands to rotor angular velocities (rad/s) and publishes them for the simulated rotors. |

The standard **`ros_gz_bridge`** (launched via `sim.sh rosbridge`) carries the motor-speed
command from ROS 2 into Gazebo. It is a stock tool, not part of this project's source.

### 2. Gazebo world

The `worlds/` directory contains the **avoidance world** (`avoidance.sdf`) — a ground plane
with two obstacles (a box and a sphere) — and the **`x500_lidar_2d`** model: the standard
PX4 X500 quadrotor fitted with a **360° 2D LiDAR** (0.1–30 m range) used for obstacle
detection. The world is served by Gazebo Harmonic (Gazebo Sim v8.11.0).

### 3. STM32F429 firmware

The `firmware/f429-disc/` directory holds the **custom PX4/NuttX board-support package** for
the **STM32F429I-DISC1 Discovery** board, derived from an existing reference target and
adapted to the board's peripherals. Key files:

- `default.px4board` — selected PX4 drivers and modules
- `nuttx-config/` — NuttX MCU, clock, UART, SPI/I²C settings
- `src/` — board init, GPIO/LED, flash-parameter definitions
- `init/` — HIL startup scripts and MAVLink configuration

The firmware is compiled with the ARM GNU toolchain inside the Docker container and flashed
to the board over **ST-LINK (SWD)**. UART7 carries host-side MAVLink; USART1 is the console.

> Commit only the **source** files above — do not commit the `build/` output.

---

## The Docker environment

All of the simulation side runs in a single container (`PX4_ROS2_DRL`) built from the
`Dockerfile`, which provides **ROS 2 Jazzy**, **Gazebo Harmonic**, and the **PX4 build
toolchain** on a Linux base. The host project folder is **bind-mounted** into the container
so that source files are shared and persist independently of the (disposable) container.

Requirements:
- Windows 11 host with **Docker Desktop** (WSL2 backend)
- **STM32F429I-DISC1** board + ST-LINK and a USB-to-serial adapter (COM4)
- Python 3 with `pymavlink` and `pyserial` on the host
- **VcXsrv** (optional, only to show the Gazebo GUI)
- **QGroundControl** (optional, for supervision)

Build / start the container:
```powershell
docker build -t px4_ros2_drl .
docker start PX4_ROS2_DRL          # if the container already exists
```

---

## Running the HIL simulation

Two kinds of terminal: a **host** PowerShell (`PS C:\...>`) and a **container** shell
(`docker exec -it PX4_ROS2_DRL bash`, prompt `root@docker-desktop:/workspace#`).

```bash
# --- container ---
bash sim.sh server        # Gazebo server + avoidance world
bash sim.sh spawn         # spawn the x500_lidar_2d model
```
```powershell
# --- host --- (then press the board reset button)
python bridges/bridge.py  # serial COM4 @ 921600
```
```bash
# --- container ---
bash sim.sh sensors       # gz_hil_bridge.py
bash sim.sh motors        # motor_bridge.py
bash sim.sh rosbridge     # ros_gz_bridge
gz service -s /world/default/control --reqtype gz.msgs.WorldControl \
  --reptype gz.msgs.Boolean --timeout 3000 --req 'pause: false'
```
```powershell
# --- host --- fly the 2D-LiDAR obstacle-avoidance mission:
python avoid_altctl.py --method rule
```

> `bridge.py` must be running **before** `sim.sh sensors` and `sim.sh motors`, because both
> connect to the board through it.

---

## Results (summary)

| Experiment | Key result |
|---|---|
| HIL waypoint (square) | cross-track error RMS ≈ 0.02 m; correct waypoint sequencing and return-to-launch |
| HIL obstacle avoidance | goal reached, no collision; minimum clearance 1.86 m; 3 avoidance manoeuvres |
| Computational cost | ~341–437 % CPU, ~1.5 GiB RAM, ~99 % real-time factor on an Intel i7-11800H |

---

## Future work

- Implement and compare the Vector Field Histogram Plus (VFH+) method against the rule-based baseline.
- Add a no-avoidance baseline and repeat runs for statistical repeatability.

---

## Citation

> Tomas.Mihalik, "PX4 autopilot framework: an Embedded hardware-in-the-loop test bench for UAV
> control and 2D-LiDAR obstacle avoidance," MSc dissertation, City St George's, University of
> London, 2026.

## License

Released under the MIT License — see [LICENSE](LICENSE).
