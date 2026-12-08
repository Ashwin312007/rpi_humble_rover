cmake_minimum_required(VERSION 3.16)
project(rpi_bot_hardware)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

find_path(LGPIO_INCLUDE_DIR lgpio.h)
find_library(LGPIO_LIBRARY lgpio)

if(LGPIO_INCLUDE_DIR AND LGPIO_LIBRARY)
  message(STATUS "Found lgpio: ${LGPIO_LIBRARY} (include: ${LGPIO_INCLUDE_DIR})")
  set(RPI_BOT_HAS_LGPIO 1)
else()
  message(STATUS "liblgpio not found - building rpi_bot_hardware in dry-run mock mode (RPI_BOT_HAS_LGPIO=0)")
  set(RPI_BOT_HAS_LGPIO 0)
endif()

add_library(${PROJECT_NAME} SHARED
  src/rpi_diff_drive_hardware.cpp
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_definitions(${PROJECT_NAME} PRIVATE
  RPI_BOT_HAS_LGPIO=${RPI_BOT_HAS_LGPIO}
)

if(RPI_BOT_HAS_LGPIO)
  target_include_directories(${PROJECT_NAME} PRIVATE ${LGPIO_INCLUDE_DIR})
  target_link_libraries(${PROJECT_NAME} PRIVATE ${LGPIO_LIBRARY})
endif()

ament_target_dependencies(${PROJECT_NAME} PUBLIC
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

pluginlib_export_plugin_description_file(hardware_interface rpi_bot_hardware.xml)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_hardware_plugin test/test_hardware_plugin.cpp)
  if(TARGET test_hardware_plugin)
    add_dependencies(test_hardware_plugin ${PROJECT_NAME})
    ament_target_dependencies(test_hardware_plugin
      hardware_interface
      pluginlib
      rclcpp
      rclcpp_lifecycle
    )
  endif()
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

ament_package()
