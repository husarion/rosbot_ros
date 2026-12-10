cmake_minimum_required(VERSION 3.11)
project(rosbot_localization)

find_package(ament_cmake REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_localization REQUIRED)

add_executable(ekf_node src/ekf_node.cpp)
target_compile_features(ekf_node PUBLIC cxx_std_17)
target_link_libraries(ekf_node ${lifecycle_msgs_TARGETS} rclcpp::rclcpp
                      robot_localization::rl_lib)

install(TARGETS ekf_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_pytest_test(test_ekf_config test/test_ekf_config.py)
  ament_add_pytest_test(test_launch test/test_launch.py)
endif()

ament_package()
