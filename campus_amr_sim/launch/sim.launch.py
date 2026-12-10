import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("campus_amr_sim")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    payload_mass = LaunchConfiguration("payload_mass")
    world_file = LaunchConfiguration("world")

    xacro_file = os.path.join(pkg_share, "urdf", "campus_amr.urdf.xacro")
    bridge_cfg = os.path.join(pkg_share, "config", "gz_bridge.yaml")
    default_world = os.path.join(pkg_share, "worlds", "campus_test.sdf")

    robot_description = ParameterValue(
        Command(["xacro ", xacro_file, " payload_mass:=", payload_mass]),
        value_type=str,
    )

    # Ensure Gazebo Harmonic resolves package://campus_amr_sim/meshes/...
    gz_resource_path = os.path.dirname(pkg_share)
    existing_gz_path = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    full_gz_path = f"{gz_resource_path}:{existing_gz_path}" if existing_gz_path else gz_resource_path

    return LaunchDescription([
        DeclareLaunchArgument("payload_mass", default_value="0.0", description="Payload mass in kg (0.0 to 40.0)"),
        DeclareLaunchArgument("world", default_value=default_world, description="Gazebo Harmonic SDF world path"),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", full_gz_path),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")
            ),
            launch_arguments={"gz_args": ["-r ", world_file]}.items(),
        ),

        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "robot_description": robot_description,
            }],
        ),

        Node(
            package="ros_gz_sim",
            executable="create",
            output="screen",
            arguments=[
                "-name", "campus_amr",
                "-topic", "robot_description",
                "-x", "0.0",
                "-y", "0.0",
                "-z", "0.05",
            ],
        ),

        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            output="screen",
            parameters=[{
                "config_file": bridge_cfg,
                "use_sim_time": True,
            }],
        ),
    ])
