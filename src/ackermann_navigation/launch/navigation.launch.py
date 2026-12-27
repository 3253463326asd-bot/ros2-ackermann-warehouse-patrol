"""Start the sensor-equipped lab and the local Humble Nav2 runtime."""

import os
import yaml
from pathlib import Path
import uuid

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    own = Path(get_package_share_directory("ackermann_navigation"))
    sim = Path(get_package_share_directory("ackermann_sim"))
    perception = Path(get_package_share_directory("ackermann_perception"))
    log_dir = Path(LaunchConfiguration("sim_log_dir").perform(context)).resolve()
    log_dir.mkdir(parents=True, exist_ok=True)
    warehouse = LaunchConfiguration("warehouse").perform(context).lower() == "true"
    map_file = perception / ("maps/warehouse.yaml" if warehouse else "maps/inspection_lab.yaml")
    if warehouse:
        map_file = LaunchConfiguration("warehouse_map").perform(context) or map_file
    params = str(own / "config/nav2.yaml")
    if warehouse:
        # Circumscribed safety polygon centered 0.325 m forward of the rear axle.
        config = yaml.safe_load(Path(params).read_text())
        cost = config["global_costmap"]["global_costmap"]["ros__parameters"]
        cost["footprint"] = "[[1.25,0.25],[1.00,0.68],[0.57,0.93],[0.08,0.93],[-0.35,0.68],[-0.60,0.25],[-0.60,-0.25],[-0.35,-0.68],[0.08,-0.93],[0.57,-0.93],[1.00,-0.68],[1.25,-0.25]]"
        cost["always_send_full_costmap"] = True
        cost["inflation_layer"]["inflation_radius"] = 1.25
        params = str(log_dir / "warehouse_nav2.yaml")
        with open(params, "x") as file:
            yaml.safe_dump(config, file, sort_keys=False)
    env = {"ROS_LOG_DIR": str(log_dir / "ros")}
    clock = {"use_sim_time": True}
    managed = ["map_server", "amcl", "planner_server", "controller_server", "bt_navigator"]

    def node(package, executable, name, extra=None, remappings=None):
        return Node(package=package, executable=executable, name=name, output="screen",
                    parameters=[params, clock, extra or {}], remappings=remappings or [],
                    additional_env=env,
                    on_exit=[EmitEvent(event=Shutdown(reason=f"{name} exited"))])

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(sim / "launch/sim.launch.py")),
            launch_arguments={"sensors": "true", "warehouse": LaunchConfiguration("warehouse"), "sim_log_dir": str(log_dir),
                              "partition": LaunchConfiguration("partition"),
                              "crossing_obstacle": LaunchConfiguration("crossing_obstacle"),
                              "sensor_rendering": LaunchConfiguration("sensor_rendering"),
                              "safety_config": str(own / "config/warehouse_cbf.yaml") if warehouse else LaunchConfiguration("safety_config")}.items()),
        node("nav2_map_server", "map_server", "map_server", {"yaml_filename": str(map_file)}),
        node("nav2_amcl", "amcl", "amcl"),
        node("nav2_planner", "planner_server", "planner_server"),
        node("nav2_controller", "controller_server", "controller_server",
             remappings=[("cmd_vel", "/navigation/cmd_vel")]),
        node("nav2_bt_navigator", "bt_navigator", "bt_navigator",
             {"default_nav_to_pose_bt_xml": str(own / "config/to_pose.xml"),
              "default_nav_through_poses_bt_xml": str(own / "config/through_poses.xml")}),
        node("nav2_lifecycle_manager", "lifecycle_manager", "lifecycle_manager_navigation",
             {"autostart": True, "node_names": managed, "bond_timeout": 5.0}),
        node("ackermann_navigation", "twist_to_drive", "nav_twist_to_drive", {"require_permit": warehouse}),
    ]


def generate_launch_description():
    own = Path(get_package_share_directory("ackermann_navigation"))
    partition = "navlab_" + uuid.uuid4().hex[:16]
    return LaunchDescription([
        DeclareLaunchArgument("warehouse", default_value="false"),
        DeclareLaunchArgument("warehouse_map", default_value=""),
        DeclareLaunchArgument("partition", default_value=partition),
        DeclareLaunchArgument("crossing_obstacle", default_value="false"),
        DeclareLaunchArgument("sensor_rendering", default_value="egl"),
        DeclareLaunchArgument("safety_config", default_value=str(own / "config/nav_cbf.yaml")),
        DeclareLaunchArgument("sim_log_dir", default_value=os.path.join(os.getcwd(), "results", partition)),
        OpaqueFunction(function=setup),
    ])

