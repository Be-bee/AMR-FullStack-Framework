#!/usr/bin/python3
# -*- coding: utf-8 -*-
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # ==================================================================
    # [配置区域] 在这里修改 ROS 相关参数，无需再动 YAML
    # ==================================================================
    ros_params_dict = {
        # --- 话题名称 (必须与宿主机 'ros2 topic list' 一致) ---
        "rgb_image_topic_name": "/camera/color/image_cropped",
        "depth_image_topic_name": "/camera/depth/image_raw",
        "imu_topic_name": "/camera/imu", # RGBD模式暂不用，留着无妨
        
        # --- 坐标系设置 ---
        "robot_base_frame": "base_footprint",
        "odom_frame": "odom",
        "global_frame": "map",
        
        # --- QoS设置 (解决有话题无数据问题的关键) ---
        "subscribe_best_effort": True,
        "qos_reliability": "BEST_EFFORT",
        "qos_durability": "VOLATILE",
        
        # --- 其他 ---
        "use_sim_time": False,
        "visualization": True,
        "publish_tf": True,         # 暂时不发TF，防止冲突
        "odometry_mode": True      # 关闭里程计模式

    }

    # ==================================================================
    # 定义启动核心逻辑
    # ==================================================================
    def all_nodes_launch(context, *args, **kwargs):
        # 1. 获取 ORB 字典路径
        orb_voc_file = "/home/orb/ORB_SLAM3/Vocabulary/ORBvoc.txt"
        # 2. 获取我们那个纯净 YAML 文件的路径 (直接指向 src 目录，方便修改)
        orb_settings_file = "/root/colcon_ws/src/orb_slam3_ros2_wrapper/params/gemini_rgbd.yaml"

        orb_slam3_node = Node(
            package='orb_slam3_ros2_wrapper',
            executable='rgbd',
            output='screen',
            namespace=LaunchConfiguration('robot_namespace'),
            # [关键] arguments: 传给 ORB-SLAM3 C++核心的纯文件路径
            arguments=[orb_voc_file, orb_settings_file],
            # [关键] parameters: 传给 ROS 2 节点的参数字典
            parameters=[ros_params_dict]
        )
        return [orb_slam3_node]

    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value='robot', description='Robot namespace'),
        OpaqueFunction(function=all_nodes_launch)
    ])