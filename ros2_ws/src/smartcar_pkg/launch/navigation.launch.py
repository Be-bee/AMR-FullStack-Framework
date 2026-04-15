import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch.substitutions import Command, LaunchConfiguration
import xacro

def generate_launch_description():
    
    # --- 1. 定义所有需要的路径 ---
    pkg_smartcar_pkg = get_package_share_directory('smartcar_pkg')
    
    # 地图文件路径
    map_file_path = os.path.join(pkg_smartcar_pkg, 'maps', 'map_xjl_213.yaml') 
    
    # Nav2参数文件路径 (我们之前创建的)
    nav2_params_file_path = os.path.join(pkg_smartcar_pkg, 'config', 'nav2_params.yaml') 
    
    # URDF/XACRO 文件路径
    xacro_file_path = os.path.join(
        get_package_share_directory('smartcar_pkg'),
        'urdf',
        'smartcar.xacro'
    )

    # --- 2. 声明启动参数 ---
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    
    # --- 3. 启动所有底层硬件节点 ---
    
    imu_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('wit_ros2_imu'), 'launch', 'rviz_and_imu.launch.py')
        ),
        launch_arguments={'use_sim_time': 'false'}.items()
    )

    scan_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('lslidar_driver'), 'launch', 'lsm10p_net_launch.py')
        ),
        launch_arguments={
            'host_ip': '192.168.1.102',
            'use_sim_time': 'false'
        }.items()
    )

    # --- 4. 启动您的所有 smartcar_pkg 节点 ---
    
    # “通信员”节点 (订阅/car_cmd，发布/car_status)
    base_controller = Node(
        package='smartcar_pkg',
        executable='base_controller_node',
        name='base_controller',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )
    
    # “总教练”节点 (订阅/cmd_vel 和 /odom, 发布 /car_cmd)
    velocity_controller_node = Node(
        package='smartcar_pkg',
        executable='velocity_controller_node',
        name='velocity_controller',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )
    
    # 里程计融合节点
    fusion = Node(
        package='smartcar_pkg',
        executable='fusion_node',
        name='fusion',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )
    
    # 关节状态发布节点 (给RViz用)
    car_status_to_joint = Node(
        package='smartcar_pkg',
        executable='car_status_to_joint_node',
        name='car_status_to_joint',
        output='screen',
        parameters=[{'use_sim_time': False}]

    )


    # --- 5. URDF模型发布节点 ---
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

    # --- 6. 启动Nav2导航栈 ---
    nav2_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('nav2_bringup'),
                'launch',
                'bringup_launch.py'
            )
        ),
        launch_arguments={
            'map': map_file_path,
            # (关键修正) 这里必须指向您创建的 .yaml 参数文件
            'params_file': nav2_params_file_path,
            'use_sim_time': 'false'
        }.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false', description='Use simulation time if true'),
        
        # 启动所有节点
        imu_launch,
        scan_launch,
        base_controller,
        fusion,
        robot_state_publisher,
        car_status_to_joint,
        velocity_controller_node,
        nav2_bringup_launch
    ])