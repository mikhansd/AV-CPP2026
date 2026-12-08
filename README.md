# Autonomous Vehicle Platform (AV-CPP2026)

Senior Design Project – Cal Poly Pomona (EGR 4820 / 4830)

AV-CPP2026 is Cal Poly Pomona’s senior design project for an autonomous ground vehicle. This repository brings together the onboard ROS 2 software for perception, localization, and vehicle control, the Arduino firmware for drive and lighting, and the Windows and browser tools used to monitor and test the vehicle. The platform supports autonomous waypoint following and manual driving from the Windows client.

---

## Project Overview

- **Vehicle software.** The [`vehicle_core`](Vehicle/src/vehicle_core/) package handles vehicle modes, drive arbitration, TCP telemetry and commands, and the I²C connection to the Arduino controllers. Base bringup starts LiDAR scanning, GPS, Ackermann wheel odometry, EKF localization, camera capture, raw RTSP video, and a pure-pursuit autopilot that follows a KML waypoint route.
- **Mapping and navigation.** `slam.launch.py` starts SLAM Toolbox and Nav2. Its bridge from Nav2 velocity commands to the drive arbiter is disabled by default. `map_localization.launch.py` starts the map server and AMCL for localization against saved occupancy grids in [`maps/`](maps/).
- **Perception.** The separately launched [`object_detector`](Vehicle/src/object_detector/) package clusters LiDAR scans and publishes obstacle information used by the drive arbiter for slowing and stopping. [`computer_vision`](Vehicle/src/computer_vision/) provides a separate YOLOv8 Nano component that publishes camera detections and annotated images.
- **Operator tools.** [`TCPClient`](TCPClient/) is a Windows GUI for telemetry, manual driving, autopilot controls, and optional FFmpeg-based RTSP viewing. [`web_visualizer`](web_visualizer/) contains browser views for GPS, LiDAR scans, LiDAR detections, and raw or annotated camera feeds.
- **Microcontroller firmware.** The Arduino sketches in [`Subsystems`](Subsystems/) control steering, throttle, braking, and lights over I²C. The drive controller reports measured speed and steering position back to the onboard software.

---

## Repository Structure

```text
AV-CPP2026/
├── Vehicle/                            # ROS 2 workspace
│   └── src/
│       ├── vehicle_core/               # Onboard control, sensors, TCP server, and RTSP
│       │   ├── launch/                 # Base bringup, SLAM/Nav2, and saved-map localization
│       │   ├── cfg/                    # ROS parameters for vehicle and navigation nodes
│       │   ├── behavior_trees/         # Nav2 behavior trees for Ackermann steering
│       │   ├── data/                   # KML waypoint route
│       │   ├── msg/                    # Custom ROS messages
│       │   ├── srv/                    # Custom ROS services
│       │   ├── urdf/                   # Vehicle model and sensor frames
│       │   └── rviz/                   # RViz configuration
│       ├── computer_vision/            # YOLO inference and annotated camera images
│       ├── object_detector/            # LiDAR clustering and obstacle reporting
│       ├── ldlidar_stl_ros2/            # External LiDAR driver
│       ├── geometry_tutorials/         # External ROS geometry tutorials
│       ├── tf_tree_terminal/           # External transform-tree tool
│       └── twist_to_internal_drive.py  # Optional Nav2-to-drive command bridge
├── TCPClient/                          # Windows operator application
│   ├── src/                            # GUI, vehicle connection, and RTSP playback
│   ├── assets/                         # Client fonts
│   ├── cmake/                          # Dependency configuration
│   └── Dependencies/                   # Third-party client dependencies
├── Subsystems/                         # Arduino firmware
│   ├── drive_subsystem/
│   │   └── DriveSubsystem/
│   │       └── DriveSubsystem.ino        # Steering, throttle, braking, and drive feedback
│   └── lighting_subsystem/
│       └── LightingSubsystem.ino        # Vehicle lights
├── Shared/                             # Headers shared by the vehicle and TCP client
├── maps/                               # Saved occupancy grids (.pgm and .yaml)
├── web_visualizer/                     # Browser dashboards and Python web server
├── Documentation/                      # Guides, reports, and wiring references
│   └── 2025/                           # 2025 setup guide, user guide, and final report
├── CMakeLists.txt                      # Desktop client build entry point
├── CMakePresets.json                   # Build presets, including Windows MinGW
├── start_d300_lidar.sh                 # Standalone LiDAR startup script
└── start_mapping_october_2.sh          # Standalone SLAM Toolbox startup script
```

## Setup ##

This repository depends on the existence of other repositories (as packages in ROS) within the ROS workspace in the directory `Vehicle/`.
To automatically load these repositories, set the working directory to `Vehicle/` and use `vcs` to import them like so:

```bash
cd Vehicle/
vcs import < av_cpp2026.repos
```

## Documentation

Detailed instructions for setup, development workflow, and runtime operation are located in:
'Documentation/2025/'
This includes:
- Setup Guide
- User Guide
- Final Report (architecture, design rationale, testing results)
- Wiring diagram (.drawio file)

## Credits

Mohammad Khan
Jaiden Phung
Eric Reynosa
Advisor: Dr. Tamer Omar

This project is intended for academic and research use within EGR 4820/4830.