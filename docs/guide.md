# Running Conflux

[Back to Conflux](../README.md)

## Try the scheduler from a fresh clone

This repository contains the `conflux_swarm` package. The scheduler, geometry, and warehouse tests run on Ubuntu without ROS 2, Gazebo, or the rest of the workspace.

```bash
git clone https://github.com/Wruqe/confluxSystems.git conflux_swarm
cd conflux_swarm
sudo apt update
sudo apt install g++ libgtest-dev nlohmann-json3-dev

g++ -std=c++17 -Iinclude -DTEST_LAYOUT='"test/layout.json"' \
  src/scheduler.cpp src/warehouse.cpp test/test_core.cpp \
  -lgtest_main -lgtest -pthread -o /tmp/conflux-core-tests
/tmp/conflux-core-tests
```

Expect four passing tests covering warehouse loading, robot eligibility, nearest-rover selection, and exclusive dock ownership.

## Run the full simulation in UTM

![Warehouse layout showing rack aisles, work stations, and rover staging areas](warehouse_preview.png)

*Layout illustration of the 180 × 110 m simulated warehouse.*

I tested Conflux in an Ubuntu 24.04 LTS ARM64 virtual machine running in UTM, with ROS 2 Jazzy, Gazebo Sim 8, and Nav2. The commands below run inside the Ubuntu guest. Start with one rover on a VM. Each additional rover adds a physics model, lidar, and a separate Nav2 stack.

### Workspace requirements

**A clone of this repository alone cannot launch the simulation.** The full setup also needs the companion `conflux_interfaces` message package, the warehouse assets, and the workspace Makefile. The [launch file](../launch/warehouse_simulation.launch.py) currently looks for them under `~/conflux_ws`.

```text
~/conflux_ws/
├── Makefile
├── config/
│   ├── nav2_rover01.yaml
│   └── warehouse_layout.json
├── maps/
│   ├── warehouse.pgm
│   └── warehouse.yaml
├── models/aeris_rover/model.sdf
├── worlds/aeris_warehouse.sdf
└── src/
    ├── conflux_interfaces/
    └── conflux_swarm/            # This repository
```

The guest needs a graphical desktop for Gazebo, ROS 2 Jazzy with Nav2 and `ros_gz`, colcon, CMake, Make, Git, a C++17 compiler, PyYAML, and nlohmann/json. CMake fetches FTXUI v5.0.0 for the dashboard during the first build.

### Build

From the complete workspace, run the following in the Ubuntu guest.

```bash
cd ~/conflux_ws
source /opt/ros/jazzy/setup.bash
make build
```

### Start the fleet

Open three terminals in `~/conflux_ws`. Run `source /opt/ros/jazzy/setup.bash` in each. The Makefile sources the built workspace automatically.

| Terminal | Command | What to expect |
| --- | --- | --- |
| 1 | `make sim ROVERS=1` | Gazebo opens, the rover spawns, and the shared map and Nav2 start. |
| 2 | `make fleet ROVERS=1` | The coordinator starts assigning jobs once odometry and Nav2 are available. |
| 3 | `make tui` | The terminal dashboard displays robot and task state. |

Use the same `ROVERS` value for the simulation and coordinator. Press **Q** to close the dashboard and **Ctrl+C** in the other terminals to stop the run.

To try two rovers, restart both commands with `ROVERS=2`. The layout has 192 spawn points. The launcher requires explicit opt-in above 16 rovers, and practical capacity depends on the VM.

### Check a running fleet

In another terminal, inspect the first rover and the shared fleet state.

```bash
cd ~/conflux_ws
source install/setup.bash
ros2 topic hz /rover_01/odom
# Press Ctrl+C after a few samples.
ros2 action info /rover_01/navigate_to_pose
ros2 topic echo /fleet/state --once
```

If a rover stays idle, check that odometry is arriving and the action reports a server. If Gazebo and the coordinator disagree about station locations, rebuild after editing the layout. Gazebo's launcher reads the workspace JSON directly, while the coordinator defaults to the installed copy.

## How a delivery works

1. The coordinator generates 100 jobs from the warehouse's pickup and drop-off stations.
2. Every 500 ms, it checks odometry, battery level, and Nav2 availability. For each pending job it reserves the eligible rover closest to the pickup point by straight-line distance.
3. The rover receives a pickup goal in the shared `map` frame. Once Nav2 reports success, Conflux sends the drop-off goal.
4. After delivery, the rover becomes available again. If navigation fails, Conflux marks the job as failed and releases the rover.

Idle rovers below 20% battery reserve the nearest free dock. A failed dispatch, rejected goal, abort, or cancellation releases the reservation. A successful arrival holds the dock until charging finishes. **Battery depletion is not simulated yet.** Rovers start fully charged, so the charging tests set a low battery level directly.

## Reading the dashboard

Follow a task by matching its ID in the robot registry and task queue. **1/2 PICKUP** means the rover is heading to collect the order. **2/2 DROP-OFF** means pickup succeeded and the rover is heading to the delivery point. The distance updates with odometry and measures a straight line to the current target. It can increase when a rover detours around a rack. After delivery, the task stays listed as **COMPLETED** and the rover can take another job.

Use **← / →** to page through robots and **↑ / ↓** to page through tasks. Press **Q** to quit. The dashboard fits a 60 × 12 terminal. At 80 columns it also shows robot positions and task owners, and at 92 columns it adds battery gauges.

## ROS 2 interfaces

| Name | Type | Direction from the coordinator |
| --- | --- | --- |
| `/<rover_id>/odom` | `nav_msgs/msg/Odometry` | Subscribes |
| `/<rover_id>/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Sends goals |
| `/fleet/state` | `conflux_interfaces/msg/FleetState` | Publishes |

The `swarm_manager` node accepts `rover_count` (default `1`) and `warehouse_layout_path` (default package share file `config/warehouse_layout.json`). To use the workspace layout directly, run this instead of `make fleet`.

```bash
cd ~/conflux_ws
source install/setup.bash
ros2 run conflux_swarm swarm_oop --ros-args \
  -p use_sim_time:=true -p rover_count:=1 \
  -p warehouse_layout_path:="$HOME/conflux_ws/config/warehouse_layout.json"
```

## Code guide

| Component | Responsibility |
| --- | --- |
| [Fleet model](../include/fleetModel.hpp) | Robot, task, station, and dock data |
| [Geometry](../include/geometry.hpp) | Squared distance comparisons |
| [Warehouse](../src/warehouse.cpp) | JSON loading, station indexing, and spawn points |
| [Scheduler](../src/scheduler.cpp) | Eligibility, nearest-rover selection, and reservations |
| [SwarmManager](../include/swarm_manager.hpp) | ROS 2 timers, odometry, action callbacks, and state publishing |
| [Fleet monitor](../src/fleet_monitor.cpp) | FTXUI terminal dashboard |

### Run the package tests

After building the complete workspace, run the [core tests](../test/test_core.cpp) and [charging callback tests](../test/test_charging.cpp) with the simulation stopped.

```bash
cd ~/conflux_ws
source install/setup.bash
colcon test --packages-select conflux_swarm --ctest-args -R '^(test_core|test_charging)$'
colcon test-result --verbose
```

Omit `--ctest-args -R '^(test_core|test_charging)$'` to include the package lint checks.
