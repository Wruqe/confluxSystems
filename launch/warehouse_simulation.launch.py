"""Conflux fulfillment-center bringup (ROS 2 Jazzy / Gazebo Harmonic).

ros2 launch /path/to/warehouse_simulation.launch.py rover_count:=2

Uses the working nav2_rover01.yaml as a template. Stop the single-rover
launch before starting this one. No changes are made to the template.
"""

import json
import shutil
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, GroupAction,
    IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node, PushRosNamespace
from launch_ros.event_handlers import OnStateTransition




def rover_parameters(template, rover):
    """Copy the working settings and replace only robot-specific names."""

    def rewrite(value, key=None):
        if isinstance(value, dict):
            return {k: rewrite(v, k) for k, v in value.items()}
        if isinstance(value, list):
            return [rewrite(v) for v in value]
        if isinstance(value, str):
            if key == "odom_topic":
                return f"/{rover}/odom"
            value = value.replace("rover_01", rover)
            # Absolute costmap paths would otherwise bypass the namespace.
            if value.startswith(("/local_costmap/", "/global_costmap/")):
                return f"/{rover}{value}"
        return value

    config = rewrite(template)

    # All rovers use the same static map but different odometry and sensors.
    for name in ("local_costmap", "global_costmap"):
        params = config[name][name]["ros__parameters"]
        params["map_topic"] = "/map"
        if name == "global_costmap":
            # Match the large warehouse occupancy map. Keep local precision.
            params["resolution"] = 0.2
        for plugin_name in params.get("plugins", []):
            plugin = params.get(plugin_name, {})
            if plugin_name == "static_layer" or str(
                plugin.get("plugin", "")
            ).endswith("StaticLayer"):
                plugin["map_topic"] = "/map"
                plugin["map_subscribe_transient_local"] = True

    # The controller can use the same odometry stream as the smoother.
    config["controller_server"]["ros__parameters"]["odom_topic"] = (
        f"/{rover}/odom"
    )

    return config


def static_tf(rover, name, parent, child, xyz):
    """A transform belongs to this rover's own TF topic, not global /tf."""
    x, y, z = xyz
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=name,
        namespace=rover,
        arguments=[
            "--x", str(x), "--y", str(y), "--z", str(z),
            "--roll", "0", "--pitch", "0", "--yaw", "0",
            "--frame-id", parent, "--child-frame-id", child,
        ],
        remappings=[
            ("/tf", f"/{rover}/tf"),
            ("/tf_static", f"/{rover}/tf_static"),
        ],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )


def navigation_group(rover, params_path, nav2_launch):
    """The namespace isolates Nav2 nodes and relative ROS topic names."""
    return GroupAction(
        scoped=True,
        actions=[
            PushRosNamespace(rover),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(nav2_launch)),
                launch_arguments={
                    # Jazzy uses namespace to scope the parameter file.
                    "namespace": rover,
                    "params_file": str(params_path),
                    "use_sim_time": "True",
                    "autostart": "True",
                    "use_composition": "False",
                }.items(),
            ),
        ],
    )


def build_simulation(context):
    count = int(LaunchConfiguration("rover_count").perform(context))

    workspace = Path.home() / "conflux_ws"
    world = workspace / "worlds/aeris_warehouse.sdf"
    model = workspace / "models/aeris_rover/model.sdf"
    map_yaml = workspace / "maps/warehouse.yaml"
    layout_file = workspace / "config/warehouse_layout.json"
    template_file = workspace / "config/nav2_rover01.yaml"
    nav2_launch = (
        Path(get_package_share_directory("nav2_bringup"))
        / "launch/navigation_launch.py"
    )

    for path in (world, model, map_yaml, layout_file, template_file, nav2_launch):
        if not path.is_file():
            raise FileNotFoundError(f"Required file missing: {path}")

    layout = json.loads(layout_file.read_text())
    slots = layout["spawn_points"]
    world_name = layout["world"]
    if not 1 <= count <= len(slots):
        raise ValueError(f"rover_count must be between 1 and {len(slots)}")
    allow_heavy = LaunchConfiguration("allow_heavy").perform(context).lower() == "true"
    if count > 16 and not allow_heavy:
        raise RuntimeError(
            "More than 16 full Gazebo/Nav2 stacks may exhaust this VM. "
            "Use allow_heavy:=true only after measuring resource usage."
        )
    template = yaml.safe_load(template_file.read_text())
    # Keep generated configs in a dedicated, temporary directory.
    config_dir = Path(tempfile.mkdtemp(prefix="aeris_nav2_"))

    def cleanup(event, context):
        shutil.rmtree(config_dir, ignore_errors=True)
        return []

    # Shared world, map, and simulation clock.
    gazebo = ExecuteProcess(
        cmd=["gz", "sim", "-r", str(world)], output="screen"
    )
    map_server = LifecycleNode(
        package="nav2_map_server",
        executable="map_server",
        namespace="",
        name="map_server",
        parameters=[{
            "yaml_filename": str(map_yaml),
            "use_sim_time": True,
            "topic_name": "map",
            "frame_id": "map",
        }],
        output="screen",
    )
    map_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_map",
        parameters=[{
            "use_sim_time": True,
            "autostart": True,
            "node_names": ["map_server"],
        }],
        output="screen",
    )

    bridge_args = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]
    bridge_remaps = []
    spawners = []
    transforms = []
    navigation_groups = []

    # Generate one independent navigation stack per rover.
    for i in range(count):
        slot = slots[i]
        rover = slot["id"]
        x, y, z = slot["x"], slot["y"], slot["z"]
        if slot["yaw"] != 0:
            raise ValueError("This bringup requires zero-yaw spawn slots for static map->odom")
        gz_model = f"/model/{rover}"
        gz_scan = (
            f"/world/{world_name}/model/{rover}/link/chassis/sensor/lidar/scan"
        )

        spawners.append(Node(
            package="ros_gz_sim",
            executable="create",
            name=f"spawn_{rover}",
            arguments=[
                "-world", world_name, "-file", str(model),
                "-name", rover, "-x", str(x), "-y", str(y),
                "-z", str(z),
            ],
            output="screen",
        ))

        # Gazebo uses model-specific topics; expose clean ROS namespaces.
        bridge_args.extend([
            f"{gz_model}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            f"{gz_model}/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
            f"{gz_scan}@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            f"{gz_model}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        ])
        bridge_remaps.extend([
            (f"{gz_model}/odometry", f"/{rover}/odom"),
            (f"{gz_model}/tf", f"/{rover}/tf"),
            (gz_scan, f"/{rover}/scan"),
            (f"{gz_model}/cmd_vel", f"/{rover}/cmd_vel"),
        ])

        # map -> odom (known spawn position; no AMCL correction).
        # Gazebo provides odom -> chassis via its own TF stream.
        transforms.extend([
            static_tf(rover, "map_to_odom", "map", f"{rover}/odom",
                      (x, y, 0.0)),
            static_tf(rover, "chassis_to_lidar", f"{rover}/chassis",
                      f"{rover}/chassis/lidar", (0.0, 0.0, 0.5)),
        ])

        params_path = config_dir / f"nav2_{rover}.yaml"
        params_path.write_text(yaml.safe_dump(
            rover_parameters(template, rover), sort_keys=False
        ))
        navigation_groups.append(navigation_group(
            rover, params_path, nav2_launch
        ))

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="conflux_swarm_bridge",
        arguments=bridge_args,
        remappings=bridge_remaps,
        output="screen",
    )

    # Launch Nav2 only once the shared map is active.
    map_ready = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=map_server,
        goal_state="active",
        handle_once=True,
        entities=[
            LogInfo(msg=f"Shared map active. Starting {count} Nav2 stacks."),
            *navigation_groups,
        ],
    ))

    infrastructure = [
        LogInfo(msg="All rovers spawned. Starting bridge, TF and map server."),
        bridge, *transforms, map_server, map_manager,
    ]

    # Spawn in sequence. Every successful create starts the next one.
    # The final spawn starts the shared infrastructure.
    def after_spawn(index):
        def handler(event, context):
            if event.returncode != 0:
                return [
                    LogInfo(msg=f"Spawn {index + 1} failed: {event.returncode}"),
                    EmitEvent(event=Shutdown(reason="Rover spawn failed")),
                ]
            if index + 1 < count:
                return [spawners[index + 1]]
            return infrastructure

        return handler

    spawn_handlers = [
        RegisterEventHandler(OnProcessExit(
            target_action=spawn,
            on_exit=after_spawn(i),
        ))
        for i, spawn in enumerate(spawners)
    ]

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=cleanup)),
        RegisterEventHandler(OnProcessExit(
            target_action=gazebo,
            on_exit=[EmitEvent(event=Shutdown(reason="Gazebo exited"))],
        )),
        map_ready,
        *spawn_handlers,
        gazebo,
        spawners[0],
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "rover_count",
            default_value="2",
            description="Number of physical rovers to spawn (1 to 192)",
        ),
        DeclareLaunchArgument(
            "allow_heavy",
            default_value="false",
            choices=["true", "false"],
            description="Permit more than 16 full per-rover Nav2 stacks",
        ),
        OpaqueFunction(function=build_simulation),
    ])
