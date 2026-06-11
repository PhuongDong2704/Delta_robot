cmake_minimum_required(VERSION 3.8)
project(gz_delta_controller2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-plugin1 REQUIRED)
find_package(ignition-transport11 REQUIRED)
find_package(ignition-msgs8 REQUIRED)

add_library(gz_delta_controller2 SHARED
  src/DeltaMotorController2.cc
)

target_include_directories(gz_delta_controller2
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(gz_delta_controller2
  ignition-gazebo6::core
  ignition-plugin1::core
  ignition-transport11::ignition-transport11
  ignition-msgs8::ignition-msgs8
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS gz_delta_controller2
  LIBRARY DESTINATION lib/${PROJECT_NAME}
)

ament_package()