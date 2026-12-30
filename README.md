# Hexarover

A six-wheeled ROS 2 robot that detects a person and follows them. Built by a team of five students at Gdańsk University of Technology (2026).

![Hexarover, a six-wheeled robot with a lidar and a camera](docs/hexarover.jpg)

![The real robot follows a person outdoors and turns when they change direction](docs/robot.gif)

*The real robot following a person, at 1.5x speed.*

## How it works

1. **Detect:** YOLOv8n (NCNN, 256 px) finds a person in the camera image and gives their angle.
2. **Measure:** lidar points are split into clusters. The nearest cluster within ±12° of that angle gives the distance.
3. **Follow:** a PID controller keeps the robot about 0.75 m from the person.
4. **Search:** if the person disappears, the robot drives to their last known position and turns to look for them.

![Gazebo simulation: the robot follows a person around an obstacle](docs/simulation.gif)

*Simulation at 1.6x video speed. Left: camera with person detection. Right: the map, with the person marked in red. The robot loses the person behind the obstacle, drives around it and finds them again.*

```mermaid
flowchart LR
  subgraph RPi5[Raspberry Pi 5]
    CAM[Camera] --> V[vision_node]
    L[RPLidar A2M12] --> V
    L --> SM[laser odometry + EKF]
    V --> F[follower_node]
    SM --> F
    F --> M[twist_mux]
    M --> C[cytron_node]
  end
  subgraph RPi4[Raspberry Pi 4]
    S[slam_toolbox] --> N[Nav2]
  end
  L -.-> S
  F -. goal .-> N
  N -. velocity .-> M
  C --> W[6 DC motors]
```

The two computers are connected over Ethernet.

## How the project developed

1. **Simulation:** we first built the robot model, SLAM, Nav2 and person following in Gazebo, where the robot avoids obstacles on its way.
2. **Single computer:** the first hardware version ran on one mini PC with an Intel N150.
3. **Distributed system:** after a hardware failure took out the mini PC, we split the work between two Raspberry Pis. The Pi 5 handles sensors, vision and motors, and the Pi 4 handles SLAM and Nav2.

## Status

| Feature | State |
|---|---|
| Person detection and following | Works |
| SLAM | Runs, but slowly on the Raspberry Pi |
| Obstacle avoidance with Nav2, simulation | Works in Gazebo |
| Obstacle avoidance with Nav2, real robot | Not finished |

**Known limitation:** the vision node takes the nearest lidar cluster in the person's direction. If a table stands between the robot and the person, the table is measured instead.

## Hardware

- Dagu Wild Thumper 6WD chassis, 3S LiPo battery
- Raspberry Pi 5 and Raspberry Pi 4
- RPLidar A2M12, USB camera
- Cytron MDDS30 motor driver
- MMA7660FC accelerometer (I2C), not used in the main launch files

## Packages

| Package | Role |
|---|---|
| `hexarover_vision` | Person detection, lidar matching, following |
| `cytron_driver` | Motor control over serial |
| `imu_publisher` | Accelerometer readings |
| `hexarover_description` | Robot model (URDF) |
| `hexarover_bringup` | Launch files and configuration |

## Running

Requires Ubuntu 24.04 and ROS 2 Jazzy. The scripts expect the workspace in `~/ros2_ws`.

```bash
git clone --recurse-submodules https://github.com/SzymonKow1/hexarover.git ~/ros2_ws
cd ~/ros2_ws
bash scripts/dependencies.sh

bash scripts/rpi5-run.sh   # on the Raspberry Pi 5
bash scripts/rpi4-run.sh   # on the Raspberry Pi 4
```

Serial ports and the model path are set for our robot, so they need changing on other hardware. Setup notes (in Polish) are in [`docs/`](docs/).

### Simulation

The Gazebo version is on the [`nav2`](https://github.com/SzymonKow1/hexarover/tree/nav2) branch, together with its own setup instructions.
