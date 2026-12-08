cmake_minimum_required(VERSION 3.16)
project(charuco_pose)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(interfaces REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(charuco_pose_node src/charuco_pose_node.cpp)
target_compile_features(charuco_pose_node PRIVATE cxx_std_17)
target_compile_options(charuco_pose_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(charuco_pose_node
  rclcpp
  sensor_msgs
  cv_bridge
  geometry_msgs
  builtin_interfaces
  interfaces
)
target_include_directories(charuco_pose_node PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(charuco_pose_node ${OpenCV_LIBS})

install(TARGETS charuco_pose_node
  DESTINATION lib/${PROJECT_NAME})

# 板子参数沿用仓库根目录的 config/board.yaml，安装时复制一份进 share/
install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../../config/board.yaml
  DESTINATION share/${PROJECT_NAME}/config)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
