from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    default_params = PathJoinSubstitution([
        FindPackageShare("simtofly_precision_landing"), "config", "precision_landing.yaml"
    ])
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("params_file", default_value=default_params),
        Node(package="simtofly_precision_landing", executable="joint_state_adapter",
             name="simtofly_gimbal_joint_state_adapter", output="screen",
             parameters=[params_file, {"use_sim_time": use_sim_time}]),
        Node(package="simtofly_precision_landing", executable="precision_landing_node",
             name="simtofly_precision_landing", output="screen",
             parameters=[params_file, {"use_sim_time": use_sim_time}]),
    ])
