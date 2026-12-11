cmake_minimum_required(VERSION 3.5)
project(assignment5)

find_package(ament_cmake REQUIRED)
find_package(nav2_common REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_amcl REQUIRED)
find_package(pluginlib REQUIRED)
find_package(clearpath_common REQUIRED)
find_package(clearpath_sensors_description REQUIRED)
find_package(clearpath_simulator REQUIRED)

include(CheckSymbolExists)
check_symbol_exists(drand48 stdlib.h HAVE_DRAND48)

set(executable_name amcl)

add_executable(${executable_name} src/main.cpp)

set(library_name ${executable_name}_asbr)
add_library(${library_name} SHARED src/amcl_node.cpp src/laser.cpp )

add_library(asbr_motion_lib SHARED src/odometry_model.cpp)
target_link_libraries(asbr_motion_lib)
ament_target_dependencies(asbr_motion_lib pluginlib nav2_util nav2_amcl)

install(TARGETS
  asbr_motion_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

target_include_directories(${library_name} PRIVATE src/include)

if(HAVE_DRAND48)
  target_compile_definitions(${library_name} PRIVATE "HAVE_DRAND48")
endif()

set(dependencies
  rclcpp
  rclcpp_lifecycle
  rclcpp_components
  message_filters
  tf2_geometry_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_srvs
  tf2_ros
  tf2
  nav2_util
  nav2_msgs
  pluginlib
  nav2_amcl
  )

ament_target_dependencies(${executable_name} ${dependencies})

target_link_libraries(${executable_name} ${library_name})

ament_target_dependencies(${library_name} ${dependencies})

target_link_libraries(${library_name})

install(TARGETS ${library_name}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS ${executable_name}
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install( DIRECTORY launch DESTINATION share/${PROJECT_NAME} )
install( DIRECTORY config DESTINATION share/${PROJECT_NAME} )
install( DIRECTORY models DESTINATION share/${PROJECT_NAME} )
install( DIRECTORY worlds DESTINATION share/${PROJECT_NAME} )
install( DIRECTORY maps   DESTINATION share/${PROJECT_NAME} )
install( DIRECTORY rviz   DESTINATION share/${PROJECT_NAME} )

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_libraries(${library_name})
ament_export_dependencies(${dependencies})
pluginlib_export_plugin_description_file(nav2_amcl plugins.xml)
ament_package()
