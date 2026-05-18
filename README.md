# msimu_cpp

A ROS2 C++ package for simulating magnetic field measurements onboard a drone.
It is a full C++ port of the original Python package **mSIMU-version-ROS2**,
targeting **ROS2 Humble (LTS)** on Ubuntu 22.04 (Jammy).

---

## Overview

The simulator models the magnetic environment experienced by a drone carrying
one or more magnetometer sensors.  Given a flight path (a sequence of
georeferenced poses), it computes the expected sensor readings by summing:

- A **regional background field** (e.g. Earth's magnetic field at the site).
- Contributions from **Cable** sources modelled with the Biot–Savart law for
  finite straight wires.
- Contributions from **Dipole** sources using the magnetic dipole field formula.

Coordinates are expressed in **LLD** (Longitude / Latitude / Depth) in the
configuration file and are converted internally to a local **NED**
(North / East / Down) frame using the GeographicLib Transverse Mercator
projection.

---

## Architecture

```
msimu_cpp/
├── include/msimu_cpp/
│   ├── interfaces/          # Abstract base classes (ITarget, IWorld, ISensor, IDrone)
│   ├── simu_objects/        # Concrete classes (Target, Sensor, World, Drone, Clock)
│   ├── utils/               # Coordinate conversion + initialisation helpers
│   └── experiment.hpp       # Top-level simulation orchestrator
│
├── src/                     # Implementations (.cpp files)
├── config/Test.yaml         # Example parameter file
└── launch/mag_simu.launch.py
```

### Class diagram

```
ITarget  ◄──── Cable
         ◄──── Dipole

ISensor  ◄──── Fluxgate   (3-component vector magnetometer)
         ◄──── Scalar      (total-field magnetometer)

IWorld   ◄──── World       (holds N targets + regional field)
IDrone   ◄──── Drone       (holds M sensors + pointer to World)

Experiment  ──owns──►  World
            ──owns──►  Drone
            ──uses──►  Clock  (singleton)
```

### ROS2 interfaces

| Direction | Topic | Message type | Description |
|---|---|---|---|
| Subscribed | `/drone_path` | `sim_interfaces/OdometryPath` | Sequence of drone poses |
| Published  | `/sensor_data` | `sensor_msgs/MagneticField` | Last measurement of sensor 0 (Tesla) |

---

## Dependencies

| Dependency | Ubuntu package | Role |
|---|---|---|
| ROS2 Humble | `ros-humble-rclcpp` etc. | Middleware |
| Eigen3 | `libeigen3-dev` | Matrix / vector math (replaces numpy) |
| GeographicLib | `libgeographic-dev` | LLD ↔ NED coordinate conversion (replaces pyproj) |
| nlohmann/json | `nlohmann-json3-dev` | JSON parameter parsing |
| sim_interfaces | (in workspace) | Custom `OdometryPath` message |

Install system dependencies:

```bash
sudo apt update
sudo apt install \
  libeigen3-dev \
  libgeographic-dev \
  nlohmann-json3-dev \
  ros-humble-rclcpp \
  ros-humble-sensor-msgs \
  ros-humble-geometry-msgs \
  ros-humble-nav-msgs
```

---

## Building

```bash
cd ~/ros2_ws_simu
source /opt/ros/humble/setup.bash

# Build this package (sim_interfaces must also be in src/)
colcon build --packages-select msimu_cpp

source install/setup.bash
```

---

## Configuration

Parameters are passed via a YAML file loaded by the launch file.
The structure mirrors the original Python config.  All geographic coordinates
use **decimal degrees** for longitude/latitude and **metres** for depth
(positive = downward).

```yaml
# config/Test.yaml
mag_simu_node:
  ros__parameters:

    experiment: '{"name": "bb_S90"}'

    world: '{
      "name": "WT1",
      "reference_longitude": -4.503754158369759,
      "reference_latitude":  48.49209220724089,
      "reference_depth":     0,
      "simulation_radius":   50,
      "regional_magnetic_field": [21271, -100, 43023]
    }'
    # regional_magnetic_field: [North, East, Down] in nanoTesla

    cables: '[{
      "name":               "Cable_south",
      "starting_longitude": -4.503827049110521,
      "starting_latitude":  48.492313209033945,
      "starting_depth":     1.5,
      "ending_longitude":   -4.50434496199812,
      "ending_latitude":    48.49227909392259,
      "ending_depth":       1.0,
      "current":            6,
      "current_frequency":  0
    }]'

    drone: '{"name": "drone_cyclope"}'

    sensors: '[{
      "name":              "sensor_UNO",
      "type":              "Fluxgate",
      "relative_position": [0, 0, 0]
    }]'
```

### Sensor types

| Type | Output | Description |
|---|---|---|
| `Fluxgate` | `[Bx, By, Bz]` nT in body frame | 3-component vector magnetometer |
| `Scalar` | `[‖B‖, 0, 0]` nT | Total-field magnetometer |

### Adding more targets

Cables and dipoles can be added as extra objects in their JSON arrays.

**Dipole example:**
```yaml
dipoles: '[{
  "name":            "dipole_A",
  "center_longitude": -4.5040,
  "center_latitude":  48.4921,
  "center_depth":     2.0,
  "dipole_moment":   [0, 0, 1e6]
}]'
```

### Adding more sensors

```yaml
sensors: '[
  {"name": "fwd",  "type": "Fluxgate", "relative_position": [ 0.5, 0, 0]},
  {"name": "rear", "type": "Fluxgate", "relative_position": [-0.5, 0, 0]},
  {"name": "total","type": "Scalar",   "relative_position": [ 0,   0, 0]}
]'
```

`relative_position` is expressed in the **body frame** `[x, y, z]` in metres
(x = forward, y = right, z = down).

---

## Running

```bash
ros2 launch msimu_cpp mag_simu.launch.py
```

To use a custom config file:

```bash
ros2 launch msimu_cpp mag_simu.launch.py \
  config:=<absolute_path_to_your_config.yaml>
```

---

## Visualising with rqt_plot

Install once:
```bash
sudo apt install ros-humble-rqt-plot
```

Plot the three field components in real time (in a separate terminal after
sourcing the workspace):

```bash
ros2 run rqt_plot rqt_plot \
  /sensor_data/magnetic_field/x \
  /sensor_data/magnetic_field/y \
  /sensor_data/magnetic_field/z
```

Values are published in **Tesla** (SI unit) as required by
`sensor_msgs/MagneticField`.  The simulation computes internally in
**nanoTesla** and converts on publish (`nT × 10⁻⁹ = T`).

For raw inspection:
```bash
ros2 topic echo /sensor_data
ros2 topic hz   /sensor_data
```

---

## Coordinate Frames

| Frame | Axes | Used for |
|---|---|---|
| **LLD** | Longitude (°), Latitude (°), Depth (m ↓) | Config file, incoming poses |
| **NED** | North (m), East (m), Down (m) | Internal simulation, field vectors |
| **Body** | x = forward, y = right, z = down | Sensor offsets, Fluxgate output |

Conversion chain:
```
Pose (LLD)  ──lldToNed()──►  Drone NED  ──bodyToNed()──►  Sensor NED
                                                               │
                                              World::calculateEntireFieldAtPosition()
                                                               │
                                         Fluxgate ──nedToBody()──►  Body-frame [Bx,By,Bz]
                                         Scalar   ──norm()──────►  [‖B‖, 0, 0]
```

---

## Key Differences from the Python Version

| Aspect | Python (original) | C++ (this package) |
|---|---|---|
| Matrix math | numpy | Eigen3 |
| Geo conversion | pyproj | GeographicLib |
| JSON parsing | `json` stdlib | nlohmann/json |
| Abstract classes | `ABC` + `@abstractmethod` | pure virtual (`= 0`) |
| Singleton | custom metaclass | Meyer's singleton |
| Visualisation | matplotlib (real-time) | rqt_plot |
| Build system | `ament_python` / `setup.py` | `ament_cmake` / `CMakeLists.txt` |

---

## License

MIT