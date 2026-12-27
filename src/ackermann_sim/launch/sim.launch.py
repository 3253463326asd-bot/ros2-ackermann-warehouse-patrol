"""Run the accepted flat world in Fortress Server and start the ROS graph."""

import math
import os
from pathlib import Path
import subprocess
import uuid
from xml.etree import ElementTree as ET

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def safety_world(base, config, controller, logfile_dir):
    safety = yaml.safe_load(config.read_text())["cbf_node"]["ros__parameters"]
    chassis = yaml.safe_load(Path(controller).read_text())["chassis_node"]["ros__parameters"]
    # This world has the phase-one vehicle and an odom origin coincident with the world origin.
    required = {"wheelbase_m": .650, "front_track_m": .585, "rear_track_m": .585,
                "wheel_radius_m": .164, "max_inner_steering_rad": math.pi/6}
    if (any(not math.isclose(chassis[key], value, rel_tol=1e-9) for key, value in required.items())
            or chassis["odom_frame"] != "odom" or chassis["base_frame"] != "base_link"):
        raise RuntimeError("CBF requires the calibrated vehicle geometry and odom/base_link frames")
    if (safety.get("acceleration_mps2", .35) > chassis["max_acceleration_mps2"]
            or safety.get("braking_mps2", .55) > chassis["max_braking_mps2"]
            or safety.get("virtual_steering_rate_radps", .48)
            > .5207 * chassis["max_front_steering_rate_radps"]):
        raise RuntimeError("CBF slew rates exceed the chassis command envelope")
    values = safety["static_obstacles"]
    if (not isinstance(values, list) or not values or len(values) % 3
            or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)):
        raise RuntimeError("static_obstacles must be a nonempty list of finite x, y, radius triples")

    document = ET.parse(base)
    world = document.find("world")
    for i in range(0, len(values), 3):
        x, y, radius = values[i:i+3]
        if radius <= 0:
            raise RuntimeError("Obstacle radius must be positive")
        model = ET.SubElement(world, "model", name=f"cbf_obstacle_{i//3}")
        ET.SubElement(model, "static").text = "true"
        ET.SubElement(model, "pose").text = f"{x} {y} 0.3 0 0 0"
        link = ET.SubElement(model, "link", name="body")
        for tag in ("collision", "visual"):
            shape = ET.SubElement(link, tag, name=tag)
            geom = ET.SubElement(shape, "geometry")
            cylinder = ET.SubElement(geom, "cylinder")
            ET.SubElement(cylinder, "radius").text = str(radius)
            ET.SubElement(cylinder, "length").text = "0.6"
            if tag == "visual":
                material = ET.SubElement(shape, "material")
                ET.SubElement(material, "ambient").text = "0.9 0.3 0.08 1"
                ET.SubElement(material, "diffuse").text = "0.9 0.3 0.08 1"
    output = logfile_dir / "cbf_world.sdf"
    with output.open("xb") as stream:
        document.write(stream, encoding="utf-8", xml_declaration=True)
    return output


def setup(context):
    description = Path(get_package_share_directory("ackermann_description"))
    sim = Path(get_package_share_directory("ackermann_sim"))
    logs = Path(LaunchConfiguration("sim_log_dir").perform(context)).resolve()
    logs.mkdir(parents=True, exist_ok=True)
    partition = LaunchConfiguration("partition").perform(context)
    config = LaunchConfiguration("controller_config").perform(context)
    safety_config = LaunchConfiguration("safety_config").perform(context)
    sensors_enabled = LaunchConfiguration("sensors").perform(context).lower() == "true"
    fixture_config = LaunchConfiguration("fixture_config").perform(context)
    wrench_test = LaunchConfiguration("wrench_test").perform(context).lower() == "true"
    if fixture_config and safety_config:
        raise RuntimeError("Choose one source for the physical obstacle fixture")
    crossing = LaunchConfiguration("crossing_obstacle").perform(context).lower() == "true"
    version = subprocess.check_output(["ign", "gazebo", "--version"], text=True)
    if "Gazebo Sim, version 6.18.0\n" not in version:
        raise RuntimeError(f"Expected Fortress 6.18.0, got {version.strip()}")

    env = {
        "ROS_LOG_DIR": str(logs / "ros"),
        "IGN_PARTITION": partition,
        "GZ_PARTITION": partition,
        "IGN_GAZEBO_RESOURCE_PATH": str(description / "models"),
        "SDF_PATH": str(description / "models"),
        "IGN_HOMEDIR": str(logs),
        "GZ_HOMEDIR": str(logs),
    }
    robot = (description / "urdf/inspection_vehicle.urdf").read_text()
    world = description / "worlds/flat_test.sdf"
    extra_nodes, control_remaps = [], []
    bridge_config = sim / "config/bridge.yaml"
    render_args = []
    warehouse = LaunchConfiguration("warehouse").perform(context).lower() == "true"
    if warehouse and (not sensors_enabled or not safety_config or crossing or fixture_config):
        raise RuntimeError("Warehouse requires sensors and a live filter, without legacy fixtures")
    if not warehouse and (fixture_config or safety_config):
        world = safety_world(world, Path(fixture_config or safety_config).resolve(), config, logs)
    if safety_config:
        path = Path(safety_config).resolve()
        control_remaps = [("drive_command", "/cbf/filtered_drive")]
        extra_nodes.append(Node(
            package="ackermann_safety", executable="cbf_node", name="cbf_node",
            parameters=[str(path), {"use_sim_time": True}], output="screen", additional_env=env,
            remappings=[("drive_nominal", "/perception/drive_safe")] if sensors_enabled else [],
            on_exit=[EmitEvent(event=Shutdown(reason="CBF safety filter exited"))],
        ))
    if sensors_enabled:
        rendering = LaunchConfiguration("sensor_rendering").perform(context)
        if rendering not in ("egl", "x11") or (rendering == "x11" and not os.environ.get("DISPLAY")):
            raise RuntimeError("Choose egl or x11 sensor rendering. X11 requires an active DISPLAY.")
        from ackermann_perception.scene import derive
        perception = Path(get_package_share_directory("ackermann_perception"))
        world, model_resources, robot = derive(world, description,
                                               perception / ("maps/warehouse.json" if warehouse else "maps/inspection_lab_geometry.json"),
                                               logs, crossing)
        bridge_entries = yaml.safe_load(bridge_config.read_text()) + yaml.safe_load(
            (perception / "config/sensor_bridge.yaml").read_text())
        bridge_config = logs / "sensor_bridge.yaml"
        with bridge_config.open("x") as stream:
            yaml.safe_dump(bridge_entries, stream, sort_keys=False)
        env.update({"IGN_GAZEBO_RESOURCE_PATH": str(model_resources), "SDF_PATH": str(model_resources),
                    "LIBGL_ALWAYS_SOFTWARE": "1", "GALLIUM_DRIVER": "llvmpipe"})
        render_args = ["--headless-rendering"] if rendering == "egl" else []
        if warehouse:
            control_remaps.append(("odom", "/wheel_odom"))
            extra_nodes.append(Node(package="ackermann_perception", executable="fused_odom",
                parameters=[{"use_sim_time": True}], output="screen", additional_env=env,
                on_exit=[EmitEvent(event=Shutdown(reason="Odometry fusion stopped"))]))
        if not safety_config:
            control_remaps = [("drive_command", "/perception/drive_safe")]
        extra_nodes.append(Node(
            package="ackermann_perception", executable="perception_node", name="perception_node",
            parameters=[{"use_sim_time": True, "track_surfaces": warehouse}], output="screen", additional_env=env,
            on_exit=[EmitEvent(event=Shutdown(reason="Perception gate exited"))],
        ))
    if wrench_test:
        scene = ET.parse(world)
        ET.SubElement(scene.find("world"), "plugin",
                      filename="ignition-gazebo-apply-link-wrench-system",
                      name="ignition::gazebo::systems::ApplyLinkWrench")
        world = logs / "wrench_world.sdf"
        with world.open("xb") as output:
            scene.write(output, encoding="utf-8", xml_declaration=True)
    return [
        ExecuteProcess(cmd=["ign", "gazebo", "-s", "-r", "-v", "3",
                            "--physics-engine", "ignition-physics-dartsim-plugin",
                            *render_args, str(world)],
                       output="screen", additional_env=env, cwd=str(logs),
                       on_exit=[EmitEvent(event=Shutdown(reason="Fortress server exited"))]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="fortress_bridge",
             parameters=[{"config_file": str(bridge_config)}],
             output="screen", additional_env=env,
             on_exit=[EmitEvent(event=Shutdown(reason="Fortress bridge exited"))]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"use_sim_time": True, "robot_description": robot}],
             output="screen", additional_env=env),
        Node(package="ackermann_sim", executable="chassis_node", name="chassis_node",
             parameters=[config, {"use_sim_time": True, "publish_odom_tf": not warehouse}], output="screen",
             remappings=control_remaps,
             additional_env=env,
             on_exit=[EmitEvent(event=Shutdown(reason="Chassis controller exited"))]),
    ] + extra_nodes


def generate_launch_description():
    sim = Path(get_package_share_directory("ackermann_sim"))
    partition = f"ackermann_{uuid.uuid4().hex[:16]}"
    return LaunchDescription([
        DeclareLaunchArgument("partition", default_value=partition),
        DeclareLaunchArgument("warehouse", default_value="false"),
        DeclareLaunchArgument("sensors", default_value="false"),
        DeclareLaunchArgument("sensor_rendering", default_value="egl"),
        DeclareLaunchArgument("crossing_obstacle", default_value="false"),
        DeclareLaunchArgument("fixture_config", default_value="",
                              description="Physical obstacles only for isolated comparisons"),
        DeclareLaunchArgument("wrench_test", default_value="false"),
        DeclareLaunchArgument("safety_config", default_value="",
                              description="Static obstacle CBF YAML, empty for direct chassis mode"),
        DeclareLaunchArgument("controller_config", default_value=str(sim / "config/controller.yaml")),
        DeclareLaunchArgument("sim_log_dir",
                              default_value=os.path.join(os.getcwd(), "results", partition)),
        OpaqueFunction(function=setup),
    ])

