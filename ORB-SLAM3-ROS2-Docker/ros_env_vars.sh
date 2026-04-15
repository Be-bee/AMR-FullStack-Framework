#export ROS_DOMAIN_ID=55
export ROS_DOMAIN_ID=42                     # 改成 42 (和宿主机一致)
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp  # 改成 fastrtps
#export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
#export CYCLONEDDS_URI=/root/.ros/cyclonedds.xml
# 添加 Sophus 库的头文件路径，解决编译时的 fatal error
export CPLUS_INCLUDE_PATH=$CPLUS_INCLUDE_PATH:/home/orb/ORB_SLAM3/Thirdparty/Sophus