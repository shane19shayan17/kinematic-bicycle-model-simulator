import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Launch the simulator with its installed YAML configuration."""
    ld = LaunchDescription()
    
    sim_config_path = os.path.join(
        get_package_share_directory("sim"), "config", "sim.yaml"
    )
    
    controller_config_path = os.path.join(
        get_package_share_directory("controller"), "config", "controller.yaml"
    )
    
    simulator = Node(
        package="sim",
        executable="sim",
        name="sim",
        output="screen",
        parameters=[sim_config_path],
    )
    
    controller = Node(
        package="controller",
        executable="controller",
        name="controller",
        parameters=[controller_config_path]
    )
    
    ld.add_action(simulator)
    ld.add_action(controller)

    return ld
