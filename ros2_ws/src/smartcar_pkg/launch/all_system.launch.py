import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_smartcar = get_package_share_directory('smartcar_pkg')
    
    #  加载SLAM配置文件
    slam_params_file = os.path.join(pkg_smartcar, 'config', 'slam_params.yaml')
    
    # IMU 节点
    imu_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('wit_ros2_imu'),
                'launch',
                'rviz_and_imu.launch.py'
            )
        ),
        launch_arguments={'use_sim_time': 'false'}.items()
    )
    
    # 激光雷达节点
    scan_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('lslidar_driver'),
                'launch',
                'lsm10p_net_launch.py'
            )
        ),
        launch_arguments={
            'host_ip': '192.168.1.102',
            'use_sim_time': 'false'
        }.items()
    )
    
    # 基础控制器
    base_controller = Node(
        package='smartcar_pkg',
        executable='base_controller_node',
        name='base_controller',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )
    
    # 速度控制器
    velocity_controller_node = Node(
        package='smartcar_pkg',
        executable='velocity_controller_node',
        name='velocity_controller',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )
    
    # 融合节点
    fusion = Node(
        package='smartcar_pkg',
        executable='fusion_node',
        name='fusion',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )
    
    # URDF发布
    xacro_file_path = os.path.join(pkg_smartcar, 'urdf', 'smartcar.xacro')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file_path]),
        value_type=str
    )
    
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}]
    )
    
    # 关节状态转换
    car_status_to_joint = Node(
        package='smartcar_pkg',
        executable='car_status_to_joint_node',
        name='car_status_to_joint',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )
    
    #  SLAM节点（使用配置文件）
    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params_file]  # 从文件加载
    )

    return LaunchDescription([
        imu_launch,
        scan_launch,
        base_controller,
        fusion,
        robot_state_publisher,
        velocity_controller_node,
        car_status_to_joint,
        slam_toolbox_node,
    ])
