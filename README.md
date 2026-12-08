# Autonomous Vehicle Platform (AV-CPP2026)

Senior Design Project – Cal Poly Pomona (EGR 4820 / 4830)

AV-CPP2026 is Cal Poly Pomona’s senior design project for an autonomous ground vehicle. The ROS 2 software builds maps from LiDAR scans, localizes the vehicle on saved maps, and supports navigation with Nav2 and a waypoint-following autopilot. The repository also includes the Arduino firmware and operator tools used to drive, monitor, and test the vehicle.

---

## Project Overview

- **Mapping.** SLAM Toolbox builds an occupancy grid from LiDAR scans as the vehicle moves. Saved maps are stored in [`maps/`](maps/) as paired `.pgm` and `.yaml` files.
- **Localization.** Base bringup runs GPS and Ackermann wheel odometry with an extended Kalman filter for the vehicle’s local pose estimate. [`map_localization.launch.py`](Vehicle/src/vehicle_core/launch/map_localization.launch.py) starts the map server and AMCL to estimate the vehicle’s pose on a saved map.
- **Navigation.** [`slam.launch.py`](Vehicle/src/vehicle_core/launch/slam.launch.py) starts Nav2 alongside SLAM Toolbox for route planning and navigation. The bridge that forwards Nav2 commands to the drive arbiter is disabled by default. The onboard pure-pursuit autopilot follows a [KML waypoint route](Vehicle/src/vehicle_core/data/Vehicle_Path.kml).
- **Vehicle control.** The [`vehicle_core`](Vehicle/src/vehicle_core/) package handles vehicle modes, drive arbitration, and TCP telemetry and commands. The Arduino firmware in [`Subsystems/`](Subsystems/) controls steering, throttle, braking, and lights over I²C and reports drive feedback.
- **Operator tools.** [`TCPClient`](TCPClient/) provides a Windows GUI for telemetry, manual driving, and autopilot control. [`web_visualizer`](web_visualizer/) includes browser views for checking GPS fixes and LiDAR scans.

---

## Repository Structure

```text
AV-CPP2026/
├── Vehicle/                            # ROS 2 workspace
│   └── src/
│       ├── vehicle_core/               # Onboard mapping, localization, navigation, and control
│       │   ├── launch/                 # Base bringup, SLAM/Nav2, and saved-map localization
│       │   ├── cfg/                    # ROS parameters for vehicle and navigation nodes
│       │   ├── behavior_trees/         # Nav2 behavior trees for Ackermann steering
│       │   ├── data/                   # KML waypoint route
│       │   ├── msg/                    # Custom ROS messages
│       │   ├── srv/                    # Custom ROS services
│       │   ├── urdf/                   # Vehicle model and sensor frames
│       │   └── rviz/                   # RViz configuration
│       ├── ldlidar_stl_ros2/            # External LiDAR driver
│       ├── geometry_tutorials/         # External ROS geometry tutorials
│       ├── tf_tree_terminal/           # External transform-tree tool
│       └── twist_to_internal_drive.py  # Optional Nav2-to-drive command bridge
├── TCPClient/                          # Windows operator application
│   ├── src/                            # GUI, vehicle networking, and monitoring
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

## Documentation

Detailed instructions for setup, development workflow, and runtime operation are located in:
'Documentation/2025/'
This includes:
- Setup Guide
- User Guide
- Final Report (architecture, design rationale, testing results)
- Wiring diagram (.drawio file)

## Credits

- Mohammad Khan
- Jaiden Phung
- Eric Reynosa
- Dr. Tamer Omar (advisor)

This project is intended for academic and research use within EGR 4820/4830.