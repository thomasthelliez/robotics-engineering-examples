from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="timeline",
                              description="timeline injects stale input and silence; normal publishes continuously"),
        Node(package="ros2_architecture_demo", executable="proposal_source", namespace="demo",
             output="screen", parameters=[{"mode": LaunchConfiguration("mode"), "use_sim_time": False}]),
        Node(package="ros2_architecture_demo", executable="proposal_guard", namespace="demo",
             output="screen", parameters=[{"use_sim_time": False}]),
        Node(package="ros2_architecture_demo", executable="decision_observer", namespace="demo",
             output="screen", parameters=[{"use_sim_time": False}]),
    ])
