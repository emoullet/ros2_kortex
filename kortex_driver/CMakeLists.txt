cmake_minimum_required(VERSION 3.14)
project(kortex_driver)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

# this is needed by the kortex_api to tell it we are compiling for linux
add_definitions(-D_OS_UNIX=1)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(kortex_api REQUIRED)

## COMPILE
add_library(
  ${PROJECT_NAME}
  SHARED
  src/hardware_interface.cpp
  src/velocity_hardware.cpp
  src/velocity_mode.cpp
  src/kortex_math_util.cpp
)
find_package(Threads REQUIRED)
target_link_libraries(${PROJECT_NAME} PRIVATE ${kortex_api_LIBRARIES} Threads::Threads)
target_include_directories(
  ${PROJECT_NAME}
  PRIVATE
  include
)
# ament_target_dependencies() was removed in Rolling; link the modern
# namespaced CMake targets directly instead.
target_link_libraries(
  ${PROJECT_NAME}
  PUBLIC hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
)
target_include_directories(
  ${PROJECT_NAME}
  SYSTEM PUBLIC
  ${kortex_api_INCLUDE_DIRS}
)

pluginlib_export_plugin_description_file(hardware_interface hardware_interface_plugin.xml)

# INSTALL
install(
  TARGETS ${PROJECT_NAME}
  DESTINATION lib
)
install(
  DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_velocity_mode test/test_velocity_mode.cpp)
  target_include_directories(test_velocity_mode PRIVATE include src)
  target_link_libraries(test_velocity_mode ${PROJECT_NAME})
endif()

## EXPORTS
ament_export_include_directories(
  include
)
ament_export_libraries(
  ${PROJECT_NAME}
)
ament_export_dependencies(
  hardware_interface
  kortex_api
  pluginlib
  rclcpp
)
ament_package()
