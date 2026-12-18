cmake_minimum_required(VERSION 3.8)
project(acre_cbf)

cmake_policy(SET CMP0074 NEW)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(octomap REQUIRED)
find_package(octomap_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(acre_core REQUIRED)

add_executable(gauss_sdf_cbf src/barriers/gauss_sdf_cbf.cpp)

target_include_directories(gauss_sdf_cbf PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
  ${OCTOMAP_INCLUDE_DIRS}
)

target_link_libraries(gauss_sdf_cbf
  ${OpenCV_LIBS}
  ${OCTOMAP_LIBRARIES}
)

ament_target_dependencies(gauss_sdf_cbf
  rclcpp
  geometry_msgs
  nav_msgs
  message_filters
  grid_map_ros
  grid_map_msgs
  octomap_msgs
)

# Barrier plugins (loaded by the safety filter through pluginlib)
add_library(acre_cbf_plugins SHARED
  src/plugins/grid_map_barrier.cpp
)

target_include_directories(acre_cbf_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(acre_cbf_plugins acre_core::acre_core)

ament_target_dependencies(acre_cbf_plugins
  rclcpp
  grid_map_ros
  grid_map_msgs
  pluginlib
)

pluginlib_export_plugin_description_file(acre_cbf plugins.xml)

# Safety filter node
add_executable(safety_filter src/safety_filter.cpp)

target_include_directories(safety_filter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(safety_filter acre_core::acre_core)

# grid_map_core is not used here, but its CMake config adds a global Eigen plugin
# define to every target in this package, which needs grid_map_core's headers.
ament_target_dependencies(safety_filter
  rclcpp
  geometry_msgs
  nav_msgs
  pluginlib
  grid_map_core
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS acre_cbf_plugins
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  gauss_sdf_cbf
  safety_filter
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_grid_map_barrier test/test_grid_map_barrier.cpp)
  target_link_libraries(test_grid_map_barrier acre_cbf_plugins acre_core::acre_core)
endif()

# Lets other packages write their own barrier plugins against acre_cbf::BarrierFunction
ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp acre_core grid_map_ros grid_map_msgs pluginlib)

ament_package()