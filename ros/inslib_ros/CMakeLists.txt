cmake_minimum_required(VERSION 3.16)
project(inslib_ros C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# --- 1. Find the INSLIB repo root (works when the package is symlinked) ---
get_filename_component(PKG_REAL_DIR "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
get_filename_component(INSLIB_ROOT_DEFAULT "${PKG_REAL_DIR}/../.." ABSOLUTE)
set(INSLIB_ROOT "${INSLIB_ROOT_DEFAULT}" CACHE PATH "INSLIB repository root")
message(STATUS "INSLIB_ROOT = ${INSLIB_ROOT}")
set(INSLIB_SRC ${INSLIB_ROOT}/src)
set(KFCORE_SRC ${INSLIB_ROOT}/KFCore/c)
if(NOT EXISTS ${KFCORE_SRC}/kalman_udu.c)
  message(FATAL_ERROR "KFCore not found in ${KFCORE_SRC} - run: git submodule update --init --recursive")
endif()

# --- 2. INSLIB core as a static library (files used in place, not copied) ---
add_library(inslib_core STATIC
  ${INSLIB_SRC}/nav_suite.c
  ${INSLIB_SRC}/ins.c
  ${INSLIB_SRC}/ahrs.c
  ${INSLIB_SRC}/baro_alt.c
  ${INSLIB_SRC}/geodetic_toolbox.c
  ${INSLIB_SRC}/magnetic_model.c
  ${INSLIB_SRC}/log.c
  ${KFCORE_SRC}/kalman_udu.c
  ${KFCORE_SRC}/linalg.c
  ${KFCORE_SRC}/miniblas.c)
target_include_directories(inslib_core PUBLIC ${INSLIB_SRC} ${KFCORE_SRC})
target_compile_definitions(inslib_core PRIVATE _GNU_SOURCE)
set_target_properties(inslib_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(inslib_core PUBLIC m)

# --- 3. ROS-free wrapper logic (frame conversion + epoch handling), unit-testable ---
add_library(inslib_wrapper STATIC src/frame_conv.cpp src/filter_core.cpp)
target_include_directories(inslib_wrapper PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(inslib_wrapper PUBLIC inslib_core)
set_target_properties(inslib_wrapper PROPERTIES POSITION_INDEPENDENT_CODE ON)

# --- 4. ROS 2 node ---
add_executable(inslib_node src/main.cpp src/inslib_node.cpp src/params.cpp)
target_link_libraries(inslib_node inslib_wrapper)
ament_target_dependencies(inslib_node rclcpp sensor_msgs nav_msgs geometry_msgs tf2_ros)

install(TARGETS inslib_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/csv_to_rosbag.py DESTINATION lib/${PROJECT_NAME})

# --- 5. Unit tests (colcon test) ---
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_frame_conv test/test_frame_conv.cpp)
  target_link_libraries(test_frame_conv inslib_wrapper)
  ament_add_gtest(test_filter_core test/test_filter_core.cpp)
  target_link_libraries(test_filter_core inslib_wrapper)
endif()

# --- must stay the LAST line ---
ament_package()