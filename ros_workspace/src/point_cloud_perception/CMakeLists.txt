cmake_minimum_required(VERSION 3.8)
project(point_cloud_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# -------------------------------------------------------------------
# 1. TROVA LE DIPENDENZE 
# -------------------------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED) 
find_package(PCL REQUIRED COMPONENTS filters segmentation io)
find_package(OpenCV REQUIRED)

# -------------------------------------------------------------------
# 2. CONFIGURA DIRECTORY E DEFINIZIONI
# -------------------------------------------------------------------
include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

include_directories(
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  include
  
)

# -------------------------------------------------------------------
# 3. DEFINIZIONE DEGLI ESEGUIBILI (Target)
# -------------------------------------------------------------------

# Nodo 1: voxel_filter_node
add_executable(voxel_filter_node src/voxel_filter_node.cpp)
ament_target_dependencies(voxel_filter_node rclcpp sensor_msgs pcl_conversions)
target_link_libraries(voxel_filter_node ${PCL_LIBRARIES})

# Nodo 2: plane_segmentation_node
add_executable(plane_segmentation_node src/plane_segmentation_node.cpp)
ament_target_dependencies(plane_segmentation_node rclcpp sensor_msgs pcl_conversions)
target_link_libraries(plane_segmentation_node ${PCL_LIBRARIES})


# -------------------------------------------------------------------
# 4. INSTALLAZIONE DEI TARGET
# -------------------------------------------------------------------
install(TARGETS
  voxel_filter_node
  plane_segmentation_node
  DESTINATION lib/${PROJECT_NAME}
)

# Installazione dei file di launch
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

# -------------------------------------------------------------------
# 5. TESTING
# -------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()


install(PROGRAMS
  src/frontier_exploration.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()