#!/usr/bin/python3
# -- coding: utf-8 --

import os

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription, Substitution
from launch.actions import DeclareLaunchArgument, ExecuteProcess, Shutdown, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


class BagNameSubstitution(Substitution):
    def __init__(self, bag):
        self.bag = bag

    def perform(self, context):
        bag_path = context.perform_substitution(self.bag).rstrip("/")
        return os.path.basename(bag_path) or "hilti"


class ConfigValueSubstitution(Substitution):
    def __init__(self, config, key, default):
        self.config = config
        self.key = key
        self.default = default

    def perform(self, context):
        config_path = context.perform_substitution(self.config)
        try:
            with open(config_path, "r", encoding="utf-8") as stream:
                data = yaml.safe_load(stream) or {}
            params = data.get("/**", {}).get("ros__parameters", {})
            value = params.get("common", {}).get(self.key, self.default)
            return str(value)
        except Exception:
            return str(self.default)


class CameraConfigSubstitution(Substitution):
    def __init__(self, config, config_dir):
        self.config = config
        self.config_dir = config_dir

    def perform(self, context):
        config_path = context.perform_substitution(self.config)
        name = os.path.basename(config_path.rstrip("/"))
        if name.endswith(".yaml"):
            name = name[:-5]
        camera_path = os.path.join(self.config_dir, "camera_fisheye_%s.yaml" % name)
        if os.path.isfile(camera_path):
            return camera_path
        return os.path.join(self.config_dir, "camera_fisheye_HILTI22.yaml")


def generate_launch_description():
    pkg_share = get_package_share_directory("fast_livo")
    pkg_prefix = get_package_prefix("fast_livo")
    ws_root = os.path.abspath(os.path.join(pkg_prefix, "..", ".."))

    for subdir in ("result", "PCD", "Colmap/sparse/0", "ref_cur_combine"):
        os.makedirs(os.path.join(ws_root, "Log", subdir), exist_ok=True)

    config_dir = os.path.join(pkg_share, "config")
    avia_config_cmd = os.path.join(config_dir, "HILTI22.yaml")
    rviz_config_cmd = os.path.join(pkg_share, "rviz_cfg", "hilti_livo.rviz")
    default_bag = "/home/ly/datasets/HiltiSLAMChallenge/2022/exp01_construction_ground_level"

    avia_params_file = LaunchConfiguration("avia_params_file")

    bag_arg = DeclareLaunchArgument(
        "bag",
        default_value=default_bag,
        description="Path to the ROS2 bag to replay",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="False",
        description="Whether to launch RViz2",
    )
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation (bag) clock",
    )
    play_rate_arg = DeclareLaunchArgument(
        "play_rate",
        default_value="1.0",
        description="Bag playback rate",
    )
    seq_name_arg = DeclareLaunchArgument(
        "seq_name",
        default_value=BagNameSubstitution(LaunchConfiguration("bag")),
        description="Sequence name used for trajectory output",
    )
    avia_config_arg = DeclareLaunchArgument(
        "avia_params_file",
        default_value=avia_config_cmd,
        description="Full path to the FAST-LIVO2 parameters file",
    )
    camera_config_arg = DeclareLaunchArgument(
        "camera_params_file",
        default_value=CameraConfigSubstitution(avia_params_file, config_dir),
        description="Full path to the camera parameters file",
    )
    rviz_config_arg = DeclareLaunchArgument(
        "rviz_config_file",
        default_value=rviz_config_cmd,
        description="Full path to the RViz configuration file",
    )

    bag_play = ExecuteProcess(
        cmd=[
            "ros2", "bag", "play", LaunchConfiguration("bag"),
            "--clock",
            "--rate", LaunchConfiguration("play_rate"),
            "--disable-keyboard-controls",
            "--topics",
            ConfigValueSubstitution(avia_params_file, "imu_topic", "/alphasense/imu"),
            ConfigValueSubstitution(avia_params_file, "img_topic", "/alphasense/cam0/image_raw"),
            ConfigValueSubstitution(avia_params_file, "lid_topic", "/hesai/pandar"),
        ],
        output="screen",
    )

    fast_livo_node = Node(
        package="fast_livo",
        executable="fastlivo_mapping",
        name="laserMapping",
        parameters=[
            avia_params_file,
            LaunchConfiguration("camera_params_file"),
            {
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool),
                "evo.seq_name": LaunchConfiguration("seq_name"),
            },
        ],
        output="screen",
        on_exit=Shutdown(),
    )

    rviz_node = Node(
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", LaunchConfiguration("rviz_config_file")],
        output="screen",
    )

    return LaunchDescription([
        bag_arg,
        use_rviz_arg,
        use_sim_time_arg,
        play_rate_arg,
        seq_name_arg,
        avia_config_arg,
        camera_config_arg,
        rviz_config_arg,
        fast_livo_node,
        TimerAction(period=2.0, actions=[bag_play]),
        rviz_node,
    ])
