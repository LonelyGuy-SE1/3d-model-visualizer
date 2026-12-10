import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory("amr_sim")
    nav2_share = get_package_share_directory("nav2_bringup")
    slam_share = get_package_share_directory("slam_toolbox")

    use_slam = LaunchConfiguration("slam")
    payload_mass = LaunchConfiguration("payload_mass")
    world_file = LaunchConfiguration("world")

    default_world = os.path.join(pkg_share, "worlds", "test_arena.sdf")
    nav2_params = os.path.join(pkg_share, "config", "nav2_params.yaml")
    slam_params = os.path.join(pkg_share, "config", "mapper_params_online_async.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("slam", default_value="true", description="Launch slam_toolbox online async mapping"),
        DeclareLaunchArgument("payload_mass", default_value="0.0", description="Payload mass in kg (0.0 to 40.0)"),
        DeclareLaunchArgument("world", default_value=default_world, description="Gazebo SDF world file path"),

        # 1. Gazebo Harmonic + Robot + Bridge
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_share, "launch", "sim.launch.py")
            ),
            launch_arguments={"payload_mass": payload_mass, "world": world_file}.items(),
        ),

        # 2. Online Async SLAM (map -> odom TF + live occupancy grid)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_share, "launch", "online_async_launch.py")
            ),
            condition=IfCondition(use_slam),
            launch_arguments={
                "use_sim_time": "true",
                "slam_params_file": slam_params,
            }.items(),
        ),

        # 3. Nav2 Navigation Stack (planner, RPP controller, smoother, collision monitor)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_share, "launch", "navigation_launch.py")
            ),
            launch_arguments={
                "use_sim_time": "true",
                "params_file": nav2_params,
            }.items(),
        ),
    ])
