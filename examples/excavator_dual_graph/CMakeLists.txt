cmake_minimum_required(VERSION 3.16)
project(excavator_dual_graph)

#
# Find dependencies
#
find_package(ament_cmake REQUIRED)
find_package(graph_msf REQUIRED)
find_package(graph_msf_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(message_filters REQUIRED)
find_package(GTSAM REQUIRED)

# Optional: clang tooling
find_package(cmake_clang_tools QUIET)

#
# Build settings
#
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

#
# Library
#
add_library(${PROJECT_NAME}
  src/lib/ExcavatorEstimator.cpp
  src/lib/readParams.cpp
  src/lib/ExcavatorStaticTransforms.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  graph_msf
  graph_msf_ros
  geometry_msgs
  nav_msgs
  sensor_msgs
  rclcpp
  std_msgs
  tf2
  tf2_ros
  message_filters
)

# Link GTSAM (plain signature only)
if(GTSAM_LIBRARIES)
  target_link_libraries(${PROJECT_NAME} ${GTSAM_LIBRARIES})
endif()

if(GTSAM_UNSTABLE_LIBRARIES)
  target_link_libraries(${PROJECT_NAME} ${GTSAM_UNSTABLE_LIBRARIES})
endif()

#
# Executable node
#
add_executable(${PROJECT_NAME}_node src/dual_graph_node.cpp)

target_include_directories(${PROJECT_NAME}_node
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

ament_target_dependencies(${PROJECT_NAME}_node
  graph_msf
  graph_msf_ros
  geometry_msgs
  nav_msgs
  sensor_msgs
  rclcpp
  std_msgs
  tf2
  tf2_ros
  message_filters
)

# Link node with library — plain signature, avoids error
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME})

#
# Optional clang tooling
#
if(cmake_clang_tools_FOUND AND NOT DEFINED NO_CLANG_TOOLING)
  add_clang_tooling(
    TARGET ${PROJECT_NAME}
    SOURCE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/src ${CMAKE_CURRENT_SOURCE_DIR}/include
    CT_HEADER_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/include
    CF_FIX
  )
endif()

#
# Install
#
install(
  TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_node
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/${PROJECT_NAME}/
  DESTINATION include/${PROJECT_NAME}
)

install(
  DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

#
# Export to downstream packages
#
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  graph_msf
  graph_msf_ros
  geometry_msgs
  nav_msgs
  sensor_msgs
  rclcpp
  std_msgs
  tf2
  tf2_ros
  message_filters
)

ament_package()
