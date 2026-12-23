cmake_minimum_required(VERSION 3.11)
project(rosbot_hardware_interfaces)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)

add_library(${PROJECT_NAME} SHARED src/rosbot_system.cpp
                                   src/rosbot_imu_sensor.cpp)
target_include_directories(${PROJECT_NAME} PRIVATE include)

target_link_libraries(
  ${PROJECT_NAME}
  diagnostic_msgs::diagnostic_msgs
  hardware_interface::hardware_interface
  realtime_tools::realtime_tools
  rclcpp_lifecycle::rclcpp_lifecycle
  rclcpp::rclcpp
  pluginlib::pluginlib
  std_msgs::std_msgs)

target_compile_definitions(${PROJECT_NAME}
                           PRIVATE "ROSBOT_HARDWARE_INTERFACES_BUILDING_DLL")

# target_compile_definitions(${PROJECT_NAME} PUBLIC
# "PLUGINLIB__DISABLE_BOOST_FUNCTIONS"s)
pluginlib_export_plugin_description_file(hardware_interface
                                         rosbot_hardware_interfaces.xml)

install(DIRECTORY include/ DESTINATION include)

install(
  TARGETS ${PROJECT_NAME}
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)

ament_export_include_directories(include)

ament_export_libraries(${PROJECT_NAME})

ament_export_dependencies(diagnostic_msgs hardware_interface realtime_tools
                          rclcpp_lifecycle rclcpp std_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_plugins test/test_plugins.cpp ENV ROS_DOMAIN_ID=87
                  ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_link_libraries(test_plugins hardware_interface::hardware_interface
                        pluginlib::pluginlib rclcpp::rclcpp)

  ament_add_gtest(test_activation test/test_activation.cpp ENV ROS_DOMAIN_ID=87
                  ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_include_directories(test_activation PRIVATE include)
  target_link_libraries(test_activation ${PROJECT_NAME})
endif()

ament_package()
