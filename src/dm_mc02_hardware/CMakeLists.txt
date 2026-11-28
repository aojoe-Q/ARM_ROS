cmake_minimum_required(VERSION 3.16)
project(dm_mc02_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(controller_interface REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pinocchio REQUIRED)

# Hardware interface library
add_library(${PROJECT_NAME} SHARED
  src/serial_port.cpp
  src/arm_link.cpp
  src/dm_mc02_system.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

# Load Pinocchio only when ros2_control loads the gravity controller plugin.
add_library(dm_mc02_gravity_controller SHARED src/gravity_compensation_controller.cpp)
target_include_directories(dm_mc02_gravity_controller PRIVATE include)
ament_target_dependencies(dm_mc02_gravity_controller
  hardware_interface
  controller_interface
  ament_index_cpp
  pluginlib
  rclcpp
  rclcpp_lifecycle
)
target_link_libraries(dm_mc02_gravity_controller pinocchio::pinocchio)
# Keep the build-time Pinocchio library directory available after installation.
set_target_properties(dm_mc02_gravity_controller PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)

pluginlib_export_plugin_description_file(hardware_interface pluginlib_export_plugin.xml)
pluginlib_export_plugin_description_file(controller_interface controller_plugins.xml)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS dm_mc02_gravity_controller LIBRARY DESTINATION lib)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config urdf
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/gravity_torque_broadcaster.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/gravity_model.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME test_real_model COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_real_model.py)
  add_executable(test_link test/test_link.cpp src/arm_link.cpp)
  target_include_directories(test_link PRIVATE include)
  add_test(NAME test_link COMMAND test_link)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_protocol test/test_protocol.cpp
    src/arm_link.cpp
  )
  target_include_directories(test_protocol PUBLIC include)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

ament_package()
