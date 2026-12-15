"""Launch the ares_stair_climb controller node.

Run this in the same ROS domain as the simulation (e.g. ROS_DOMAIN_ID=27),
after the sim has been started. The controller uses sim time via the /clock
topic the simulator publishes.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# The default command topic is defined once, in the node module; the launch
# argument must not hard-code a second copy of the value.
from ares_stair_climb.stair_climb_node import CHASSIS_VEL_TOPIC


def generate_launch_description():
    share = get_package_share_directory("ares_stair_climb")
    config = os.path.join(share, "config", "stair_climb.yaml")

    # After the ramp phase the simulator keeps its gated chassis input
    # (/ares/br/chassis/level_vel) when it was started with ramp_level:=true.
    # Run with chassis_vel_topic:=/ares/br/chassis/level_vel in that case.
    chassis_vel_topic = LaunchConfiguration("chassis_vel_topic")

    node = Node(
        package="ares_stair_climb",
        executable="stair_climb_node",
        name="ares_stair_climb",
        output="screen",
        parameters=[{"use_sim_time": True,
                     "chassis_vel_topic": chassis_vel_topic}, config],
    )

    return LaunchDescription([
        DeclareLaunchArgument("chassis_vel_topic",
                              default_value=CHASSIS_VEL_TOPIC),
        node,
    ])
