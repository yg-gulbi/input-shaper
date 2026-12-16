"""전용 로컬 에뮬레이터와 RViz만 사용한다."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import EnvironmentVariable
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    ns = "shaper_sim"
    desc = Path(get_package_share_directory("dsr_description2"))
    params = Path(get_package_share_directory("dsr_controller2")) / "config/dsr_controller2.yaml"
    urdf = xacro.process_file(str(desc / "xacro/m0609.urdf.xacro"), mappings={
        "name": ns, "host": "127.0.0.1", "port": "15345", "rt_host": "127.0.0.1",
        "mode": "virtual", "model": "m0609", "update_rate": "100",
    }).toxml()
    description = {"robot_description": urdf}

    def spawner(name):
        return Node(package="controller_manager", executable="spawner", namespace=ns,
                    arguments=[name, "-c", "controller_manager"])

    js = spawner("joint_state_broadcaster")
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             namespace=ns, parameters=[description]),
        Node(package="controller_manager", executable="ros2_control_node",
             namespace=ns, parameters=[description, str(params)]),
        RegisterEventHandler(OnProcessExit(target_action=js, on_exit=[spawner("dsr_controller2")])),
        js,
        Node(package="rviz2", executable="rviz2", namespace=ns,
             condition=IfCondition(EnvironmentVariable("SHAPER_RVIZ", default_value="true")),
             arguments=["-d", str(desc / "rviz/default.rviz")]),
    ])
