cmake_minimum_required(VERSION 3.14)
project(mpc_tracking)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -O2)
endif()

# --- ROS 2 dependencies ---------------------------------------------------
find_package(ament_cmake     REQUIRED)
find_package(rclcpp           REQUIRED)
find_package(nav_msgs         REQUIRED)
find_package(geometry_msgs    REQUIRED)
find_package(std_msgs         REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2              REQUIRED)
find_package(tf2_ros          REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(erp42_racing_msgs REQUIRED)

# --- Third-party -----------------------------------------------------------
find_package(Eigen3 REQUIRED)

find_package(PkgConfig REQUIRED)
pkg_check_modules(IPOPT REQUIRED ipopt)

# CppAD is header-only; default search path usually suffices.
# Override with -DCPPAD_INCLUDE_DIR=... if installed elsewhere.
if(NOT DEFINED CPPAD_INCLUDE_DIR)
  set(CPPAD_INCLUDE_DIR "/usr/include")
endif()

# --- Library --------------------------------------------------------------
set(LIB_SOURCES
  src/erp42_bridge.cpp
  src/mpc_solver.cpp
  src/mpc_solver_utils.cpp
  src/tracking_controller.cpp
  src/mpc_tracking_node.cpp
)

add_library(mpc_tracking_lib STATIC ${LIB_SOURCES})

target_include_directories(mpc_tracking_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
  ${CPPAD_INCLUDE_DIR}
  ${IPOPT_INCLUDE_DIRS}
)

target_link_libraries(mpc_tracking_lib
  ${IPOPT_LIBRARIES}
)

ament_target_dependencies(mpc_tracking_lib
  rclcpp
  nav_msgs
  geometry_msgs
  std_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  erp42_racing_msgs
)

# --- Executable -----------------------------------------------------------
add_executable(mpc_tracking_node src/main.cpp)
target_link_libraries(mpc_tracking_node mpc_tracking_lib)

# --- Install --------------------------------------------------------------
install(TARGETS mpc_tracking_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
  OPTIONAL
)

ament_package()
