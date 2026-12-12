from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os
from launch.conditions import IfCondition

def generate_launch_description():

    go2_desc_pkg = get_package_share_directory("go2_description")
    go2_driver_pkg = get_package_share_directory("go2_driver")

    use_rviz = DeclareLaunchArgument(
        name="use_rviz",
        default_value="false"
    )

    enable_twist_bridge = DeclareLaunchArgument(
        name="enable_twist_bridge",
        default_value="true",
        description="Whether to launch go2_twist_bridge (/cmd_vel -> /api/sport/request)"
    )

    return LaunchDescription([
        use_rviz,
        enable_twist_bridge,
        # 机器人模型可视化
        IncludeLaunchDescription(
            launch_description_source=PythonLaunchDescriptionSource(
                launch_file_path=os.path.join(go2_desc_pkg, "launch", "display.launch.py")
            ),
            launch_arguments=[("use_joint_state_publisher", "false")]
        ),
        # 包含 rviz2
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", os.path.join(go2_driver_pkg, "rviz", "display.rviz")],
            condition=IfCondition(LaunchConfiguration("use_rviz"))
        ),
        # 速度消息桥接（受安全开关控制）
        Node(
            package="go2_twist_bridge",
            executable="twist_bridge",
            condition=IfCondition(LaunchConfiguration("enable_twist_bridge"))
        ),
        # base_footprint -> base_link 动态坐标转换
        Node(
            package="go2_driver",
            executable="footprint_to_link"
        ),
        # 里程计、TF、关节状态发布
        Node(
            package="go2_driver",
            executable="driver",
            parameters=[os.path.join(go2_driver_pkg, "params", "driver.yaml")]
        ),
        # IMU 发布
        Node(
            package="go2_driver",
            executable="lowstate_to_imu"
        )
    ])
