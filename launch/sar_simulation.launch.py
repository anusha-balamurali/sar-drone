import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory("sar_drone")
    world_file = os.path.join(pkg, "worlds", "disaster_world.sdf")
    urdf_file  = os.path.join(pkg, "urdf", "sar_drone.urdf.xacro")
    bridge_cfg = os.path.join(pkg, "config", "ros_gz_bridge.yaml")

    robot_desc = ParameterValue(Command(["xacro ", urdf_file]), value_type=str)

    return LaunchDescription([

        ExecuteProcess(
            cmd=["gz", "sim", "-r", world_file],
            output="screen"
        ),

        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            parameters=[{"robot_description": robot_desc, "use_sim_time": True}],
            output="screen"
        ),

        TimerAction(period=3.0, actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                arguments=["-name", "sar_drone", "-topic", "/robot_description",
                           "-x", "0", "-y", "0", "-z", "0.5"],
                output="screen"
            )
        ]),

        TimerAction(period=5.0, actions=[
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                arguments=["--ros-args", "-p", "config_file:=" + bridge_cfg],
                output="screen"
            )
        ]),

        TimerAction(period=8.0, actions=[
            Node(package="sar_drone", executable="mission_manager.py",
                 name="mission_manager", output="screen")
        ]),

        TimerAction(period=8.0, actions=[
            Node(package="sar_drone", executable="victim_detector.py",
                 name="victim_detector", output="screen")
        ]),

        TimerAction(period=10.0, actions=[
            Node(package="sar_drone", executable="drone_controller.py",
                 name="drone_controller", output="screen")
        ]),

    ])
