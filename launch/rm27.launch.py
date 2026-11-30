import math
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def setup(context):
    val = lambda key: LaunchConfiguration(key).perform(context)
    spawn = [float(x) for x in val("spawn").split(",")]
    bias = [float(x) for x in val("seed_bias").split(",")]
    yaw = float(val("yaw"))
    if len(spawn) != 2 or len(bias) != 2:
        raise ValueError("spawn and seed_bias must be comma-separated x,y values")
    # Determine the IMU datum elevation from the map at the approximate spawn pose.
    # Only the configured start and prior are used here; runtime truth never feeds localization.
    from rm_nav.common import LIDAR_POS, ROBOT, planar
    from rm_nav.obstacle_robots import DEFAULT_SPAWNS, NAMES
    from rm_nav.scene import prior_for_scene
    from rm_nav.terrain import Terrain
    demo_mode = IfCondition(LaunchConfiguration("relocalize_demo")).evaluate(context)
    centered_imu = demo_mode or IfCondition(LaunchConfiguration("centered_imu")).evaluate(context)
    markers = demo_mode and IfCondition(LaunchConfiguration("relocalize_markers")).evaluate(context)
    prior = prior_for_scene(markers)
    terrain = Terrain()
    if not terrain.navigable(spawn) or terrain.in_low_lane(spawn):
        raise ValueError(f"Spawn {spawn} must lie on an open drivable cell outside a low passage")
    z = float(terrain.ground(spawn)[0] + ROBOT["base_z_above_ground"])
    # Point-LIO's odom origin is the IMU, while spawn and seed_bias describe base_link.
    offset = (0., 0., 0.) if centered_imu else planar(yaw) @ LIDAR_POS
    seed = [float(x+a) for x, a in zip((spawn[0]+bias[0], spawn[1]+bias[1], z), offset)]
    seed += [0., 0., yaw]
    cmd = [str(ROOT / ".venv/bin/python"), "-m", "rm_nav.bridge", "--spawn", *map(str, spawn),
           "--yaw", str(yaw), "--chassis-spin", val("chassis_spin"), "--gimbal-spin", val("gimbal_spin"),
           "--gimbal-bump-at", val("gimbal_bump_at"), "--prior", str(prior)]
    avoid = IfCondition(LaunchConfiguration("dynamic_avoidance")).evaluate(context)
    robots = IfCondition(LaunchConfiguration("obstacle_robots")).evaluate(context)
    actor_spawns = []
    if robots:
        chosen_spawns = {}
        for name in NAMES:
            xy = val(name+"_spawn")
            if xy and xy != "off":
                p = tuple(map(float, xy.split(",")))
                if len(p) != 2 or not all(map(math.isfinite, p)):
                    raise ValueError(f"{name}_spawn must be x,y or off")
                chosen_spawns[name] = p
        for name, default in zip(NAMES, DEFAULT_SPAWNS):
            xy = val(name+"_spawn")
            if not xy:
                # Preserve custom start poses even if they overlap a parking position.
                chosen = next((p for p in (default, (-10.5, -1.7), (-9.3, -.55), (-9.9, -2.3))
                               if terrain.navigable(p) and not terrain.in_low_lane(p)
                               and math.dist(p, spawn) >= .85
                               and all(math.dist(p, q) >= .85 for q in chosen_spawns.values())), None)
                xy = ",".join(map(str, chosen)) if chosen is not None else "off"
                if chosen is not None:
                    chosen_spawns[name] = chosen
            actor_spawns.append(xy)
            cmd.append(f"--{name}-spawn={xy}")
    if not avoid:
        cmd += ["--no-dynamic-avoidance"]
    if val("demo"):
        cmd += ["--demo", *val("demo").split(",")]
    if val("csv"):
        cmd += ["--csv", val("csv")]
    if centered_imu:
        cmd += ["--centered-imu"]
    gui = [str(ROOT / ".venv/bin/python"), "-m", "rm_nav.gui"]
    if demo_mode:
        cmd += ["--relocalize-demo", "--recovery-start", *map(str, seed[:2])]
        gui += ["--relocalize-demo"]
    if val("capture"):
        gui += ["--capture", val("capture")]
    viewer = [str(ROOT / ".venv/bin/python"), "-m", "rm_nav.viewer3d"]
    if any(xy != "off" for xy in actor_spawns):
        viewer += ["--obstacle-robots"]
        gui += ["--obstacle-robots"]
    if markers:
        cmd += ["--recovery-markers"]
        viewer += ["--recovery-markers"]
    if val("capture3d"):
        viewer += ["--capture", val("capture3d"), "--capture-state", val("capture3d_state")]
    cloud = [str(ROOT / ".venv/bin/python"), "-m", "rm_nav.cloud_view", "--prior", str(prior)]
    if all(IfCondition(LaunchConfiguration(name)).evaluate(context) for name in ("gui", "viewer")):
        if IfCondition(LaunchConfiguration("cloud")).evaluate(context):
            gui += ["--stacked"]
            viewer += ["--stacked"]
            cloud += ["--stacked"]
        else:
            gui += ["--paired"]
            viewer += ["--paired"]
    cmd += ["--ros-args", "-r", "/cloud_registered:=" + val("registered_cloud_input")]
    gui += ["--ros-args", "-p", "use_sim_time:=true"]
    return [
        ExecuteProcess(cmd=cmd, cwd=str(ROOT), name="mujoco_rm27", output="screen",
                       additional_env={"PYTHONUNBUFFERED": "1"},
                       on_exit=[EmitEvent(event=Shutdown(reason="MuJoCo bridge closed"))]),
        Node(package="point_lio", executable="pointlio_mapping", name="point_lio",
             parameters=[str(ROOT / "config/point_lio.yaml")], cwd=str(ROOT), output="screen",
             condition=IfCondition("false" if demo_mode else "true")),
        Node(package="small_gicp_relocalization", executable="small_gicp_relocalization_node",
             name="small_gicp_relocalization",
             parameters=[{"use_sim_time": True, "num_threads": 3, "num_neighbors": 18,
                          "global_leaf_size": .075, "registered_leaf_size": .065,
                          "max_dist_sq": .65, "map_frame": "map", "odom_frame": "gicp_candidate",
                          # The PCD is already in map, so no upstream lidar-to-base PCD correction.
                          "base_frame": "base_link", "lidar_frame": "base_link",
                          "robot_base_frame": "base_link", "input_cloud_topic": "/registered_scan",
                          "init_pose": seed, "prior_pcd_file": str(prior)}],
             remappings=[("initialpose", "/relocalization_seed")], output="screen"),
        Node(package="nav2_planner", executable="planner_server", name="planner_server",
             parameters=[str(ROOT / "config/nav2.yaml")], output="screen"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation",
             parameters=[{"use_sim_time": True, "autostart": True,
                          "node_names": ["planner_server"], "bond_timeout": 0.0}], output="screen"),
        ExecuteProcess(cmd=gui, cwd=str(ROOT), name="rm27_map_window",
                       condition=IfCondition(LaunchConfiguration("gui")), output="screen",
                       on_exit=[EmitEvent(event=Shutdown(reason="RM27 map window closed"))]),
        ExecuteProcess(cmd=viewer, cwd=str(ROOT), name="rm27_mujoco_3d", output="screen",
                       additional_env={"LP_NUM_THREADS": "4"},
                       condition=IfCondition(LaunchConfiguration("viewer"))),
        ExecuteProcess(cmd=cloud,
                       cwd=str(ROOT), name="rm27_point_cloud", output="screen",
                       condition=IfCondition(LaunchConfiguration("cloud"))),
        Node(package="rviz2", executable="rviz2", name="rviz2", output="screen",
             arguments=["-d", str(ROOT / "config/rm27.rviz")], parameters=[{"use_sim_time": True}],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ]


def generate_launch_description():
    from rm_nav.gimbal import GROUND_SPIN_RATE

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("viewer", default_value=LaunchConfiguration("gui")),
        DeclareLaunchArgument("cloud", default_value=LaunchConfiguration("gui")),
        DeclareLaunchArgument("dynamic_avoidance", default_value="true",
                              description="Use right LiDAR for live obstacle detection and prediction"),
        DeclareLaunchArgument("obstacle_robots", default_value=LaunchConfiguration("gui"),
                              description="Spawn the keyboard-driven Hero 1 and Infantry 3"),
        DeclareLaunchArgument("hero1_spawn", default_value="", description="Hero 1 x,y or off"),
        DeclareLaunchArgument("infantry3_spawn", default_value="", description="Infantry 3 x,y or off"),
        DeclareLaunchArgument("centered_imu", default_value="true",
                              description="Use the virtual IMU at the chassis rotation center"),
        DeclareLaunchArgument("relocalize_demo", default_value="false",
                              description="Enable drag-to-teleport and blind global relocalization"),
        DeclareLaunchArgument("relocalize_markers", default_value="true",
                              description="Add optional asymmetric landmarks only to the recovery demo"),
        DeclareLaunchArgument("capture3d", default_value=""),
        DeclareLaunchArgument("capture3d_state", default_value="TRACKING_MPC"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("capture", default_value=""),
        DeclareLaunchArgument("spawn", default_value="-8.0,-2.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        DeclareLaunchArgument("seed_bias", default_value="0.30,-0.20"),
        DeclareLaunchArgument("chassis_spin", default_value="4.0", description="Chassis yaw rate in the field frame (rad/s)"),
        DeclareLaunchArgument("gimbal_spin", default_value=str(GROUND_SPIN_RATE),
                              description="Gimbal yaw rate in the field frame (rad/s)"),
        DeclareLaunchArgument("gimbal_bump_at", default_value="inf",
                              description="Apply yaw disturbance at this simulation second or on the first passage"),
        DeclareLaunchArgument("demo", default_value=""),
        DeclareLaunchArgument("csv", default_value=""),
        DeclareLaunchArgument("registered_cloud_input", default_value="/cloud_registered",
                              description="Point-LIO registered cloud topic consumed by the bridge"),
        OpaqueFunction(function=setup),
    ])
