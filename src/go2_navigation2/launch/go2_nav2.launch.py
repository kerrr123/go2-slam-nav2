from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
import os


def generate_launch_description():
    go2_nav2_pkg = get_package_share_directory("go2_navigation2")
    nav2_bringup_pkg = get_package_share_directory("nav2_bringup")
    go2_core_pkg = get_package_share_directory("go2_core")
    go2_driver_pkg = get_package_share_directory("go2_driver")
    go2_perception_pkg = get_package_share_directory("go2_perception")

    use_sim_time = LaunchConfiguration("use_sim_time")
    map_yaml_path = LaunchConfiguration("map")
    nav2_param_path = LaunchConfiguration("params_file")
    enable_twist_bridge = LaunchConfiguration("enable_twist_bridge")
    use_rviz = LaunchConfiguration("use_nav2_rviz")

    rviz_config_dir = os.path.join(nav2_bringup_pkg, "rviz", "nav2_default_view.rviz")

    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time", default_value="false"
    )
    declare_map = DeclareLaunchArgument(
        "map",
        default_value=os.path.expanduser("~/go2slam/maps/go2_map.yaml"),
        description="Full path to map yaml file to load"
    )
    declare_params_file = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(go2_nav2_pkg, "config", "nav2_params.yaml"),
        description="Full path to the ROS2 parameters file for Nav2"
    )
    declare_enable_twist_bridge = DeclareLaunchArgument(
        "enable_twist_bridge",
        default_value="false",
        description="Safety gate: default false (dry-run in RViz2 only). Set true to send /cmd_vel to Go2!"
    )
    declare_use_rviz = DeclareLaunchArgument(
        "use_nav2_rviz", default_value="true"
    )

    # 1. 完整 Go2 底层驱动（odom/TF/URDF/IMU，控制桥接默认断开）
    go2_driver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_driver_pkg, "launch", "driver.launch.py")
        ),
        launch_arguments=[
            ("use_rviz", "false"),
            ("enable_twist_bridge", enable_twist_bridge),
        ]
    )

    # 2. EKF 里程计融合
    go2_robot_localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_core_pkg, "launch", "go2_robot_localization.launch.py")
        )
    )

    # 3. 4D L1 点云累积 + 转 2D /scan
    go2_perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_perception_pkg, "launch", "go2_pointcloud.launch.py")
        )
    )

    # 4. 地图服务器 + AMCL 定位（使用独立 lifecycle_manager_localization 避免重名冲突）
    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[{
            "yaml_filename": map_yaml_path,
            "use_sim_time": use_sim_time,
            "topic_name": "map"
        }]
    )

    amcl = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=[nav2_param_path, {"use_sim_time": use_sim_time}]
    )

    lifecycle_manager_localization = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "autostart": True,
            "node_names": ["map_server", "amcl"]
        }]
    )

    # 5. Nav2 规划与控制栈（planner/controller/behavior/bt_navigator/velocity_smoother）
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_pkg, "launch", "navigation_launch.py")
        ),
        launch_arguments=[
            ("params_file", nav2_param_path),
            ("use_sim_time", use_sim_time),
        ]
    )

    # 6. RViz2（Nav2 默认视图）
    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config_dir],
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
        condition=IfCondition(use_rviz)
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_map,
        declare_params_file,
        declare_enable_twist_bridge,
        declare_use_rviz,
        go2_driver_launch,
        go2_robot_localization,
        go2_perception_launch,
        map_server,
        amcl,
        lifecycle_manager_localization,
        nav2_launch,
        rviz2,
    ])
