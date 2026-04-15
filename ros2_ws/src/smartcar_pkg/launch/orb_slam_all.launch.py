import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, RegisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.event_handlers import OnProcessStart

def generate_launch_description():
    # ========================================================================
    # 1. 基础设施配置 (IMU, URDF, 底盘) - 保留原有的
    # ========================================================================
    
    # --- IMU 启动 ---
    # 如果您后续跑 VI-SLAM (视觉惯性) 模式，这个非常重要
    imu_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('wit_ros2_imu'), 'launch', 'rviz_and_imu.launch.py')
        ),
        launch_arguments={'use_sim_time': 'false', 'use_ros_time': 'false'}.items()
    )

    # --- URDF 模型发布 (非常重要，提供 base_link 等 TF 树基础) ---
    xacro_file_path = os.path.join(get_package_share_directory('smartcar_pkg'), 'urdf', 'smartcar.xacro')
    robot_description = Command(['xacro ', xacro_file_path])
    
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}]
    )

    # --- 底盘控制相关节点 ---
    base_controller_node = Node(
        package='smartcar_pkg',
        executable='base_controller_node',
        name='base_controller',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )
    
    velocity_controller_node = Node(
        package='smartcar_pkg',
        executable='velocity_controller_node',
        name='velocity_controller',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )
    
    fusion_node = Node( # 传感器融合 (Odom)
        package='smartcar_pkg',
        executable='fusion_node',
        name='fusion',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )

    car_status_to_joint_node = Node( # 用于 RVIz 车轮转动显示
        package='smartcar_pkg',
        executable='car_status_to_joint_node',
        name='car_status_to_joint',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )

    # ========================================================================
    # 2. 视觉核心配置 (新增：相机 + 裁切)
    # ========================================================================

    # --- A. 原始相机驱动 (640x480) ---
    # 使用 ExecuteProcess 直接调用，避免 XML 解析问题，更稳定
    camera_cmd = ExecuteProcess(
        cmd=['ros2', 'launch', 'astra_camera', 'gemini.launch.xml'],
        output='screen',
        name='astra_camera_node'
    )

    # --- B. 暴力裁切节点 (640x480 -> 640x400) ---
    # 指向您在宿主机创建的 Python 脚本绝对路径
    cropper_node = Node(
        package='camera_utils',       # 您的新包名
        executable='cropper_node',    # 您在 setup.py 里注册的可执行文件名
        name='force_cropper',
        output='screen'
    )

    # [可选优化] 让裁切节点等待相机启动后再运行，避免一开始报错
    delayed_cropper = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=camera_cmd,
            on_start=[cropper_node]
        )
    )

    # ========================================================================
    # 3. 组合所有节点
    # ========================================================================
    return LaunchDescription([
        # --- 基础硬件 ---
        imu_launch,
        base_controller_node,
        velocity_controller_node,
        fusion_node,
        car_status_to_joint_node,
        
        # --- TF 基础 ---
        robot_state_publisher_node,
        
        # --- 视觉核心 ---
        camera_cmd,
        delayed_cropper, # 延时启动的裁切节点
    ])