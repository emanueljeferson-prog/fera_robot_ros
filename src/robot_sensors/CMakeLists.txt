cmake_minimum_required(VERSION 3.8)
project(robot_sensors)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(imu_data_node src/imu_data_node.cpp)
target_include_directories(imu_data_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../../utils>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(imu_data_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  imu_data_node
  "ament_index_cpp"
  "rclcpp"
  "robot_interfaces"
)
target_link_libraries(imu_data_node yaml-cpp)

install(TARGETS imu_data_node
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS src/imu_plot_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME imu_plot_node)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/../../configurations.yaml"
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
