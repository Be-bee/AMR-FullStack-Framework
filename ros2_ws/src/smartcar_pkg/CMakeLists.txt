cmake_minimum_required(VERSION 3.8)
project(smartcar_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --- 查找所有必要的ROS2包和外部库 ---
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(smartcar_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)
# --- 已删除 find_package(nlohmann_json...) ---

# ==========================================================
# ============        定义可执行文件及其依赖        ============
# ==========================================================

add_executable(base_controller_node src/base_controller_node.cpp)
# --- 关键指令：告诉 base_controller_node 在本包的 include 文件夹里找头文件 ---
target_include_directories(base_controller_node PUBLIC include)
# ament_target_dependencies 只负责ROS2的包
ament_target_dependencies(base_controller_node
  rclcpp
  std_msgs
  smartcar_interfaces
  geometry_msgs 
)
# target_link_libraries 只负责链接需要编译的库（比如Boost）
target_link_libraries(base_controller_node Boost::system)
# --- 已删除 target_link_libraries(... nlohmann_json::nlohmann_json) ---


add_executable(fusion_node src/fusion_node.cpp)
ament_target_dependencies(fusion_node
  rclcpp
  geometry_msgs
  sensor_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  smartcar_interfaces
)

add_executable(car_status_to_joint_node src/car_status_to_joint_node.cpp)
ament_target_dependencies(car_status_to_joint_node
  rclcpp
  sensor_msgs
  smartcar_interfaces
)

add_executable(velocity_controller_node src/velocity_controller_node.cpp)
ament_target_dependencies(velocity_controller_node 
  rclcpp 
  geometry_msgs 
  nav_msgs 
  std_msgs
)

# ==========================================================
# ============        安装所有目标和资源        ============
# ==========================================================

install(TARGETS
  base_controller_node  
  fusion_node
  car_status_to_joint_node
  velocity_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch urdf maps 
  DESTINATION share/${PROJECT_NAME}
)

ament_package()