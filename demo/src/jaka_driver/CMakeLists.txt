cmake_minimum_required(VERSION 3.8)
project(jaka_driver)

set(CMAKE_BUILD_TYPE Debug)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(jaka_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# Optionally find additional dependencies
# find_package(Boost REQUIRED)

# Declare ROS 2 message and service dependencies
find_package(rosidl_default_generators REQUIRED)

# Declare executable targets
add_executable(jaka_driver src/jaka_driver.cpp)
add_executable(rc_ctrl_node
  src/rc_ctrl_node.cpp
  src/pgi140_gripper.cpp
  src/pgi140_protocol.cpp
)

# Link libraries
ament_target_dependencies(jaka_driver
  rclcpp
  std_msgs
  std_srvs
  geometry_msgs
  sensor_msgs
  jaka_msgs
  action_msgs
  control_msgs
)


ament_target_dependencies(rc_ctrl_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  jaka_msgs
)

# For including directories in ROS 2
target_include_directories(jaka_driver
  PUBLIC
    include
  PRIVATE
    ${ament_INCLUDE_DIRS}
)



target_include_directories(rc_ctrl_node
  PUBLIC
    include
  PRIVATE
    ${ament_INCLUDE_DIRS}
)



# Specify where to find external libraries
set(LIBRARY_DIR ${CMAKE_CURRENT_SOURCE_DIR}/lib)

# Add the directory to the search path
link_directories(${LIBRARY_DIR})

# Find the library and link it properly
target_link_libraries(jaka_driver ${LIBRARY_DIR}/libjakaAPI.so)
target_link_libraries(rc_ctrl_node ${LIBRARY_DIR}/libjakaAPI.so)
set_target_properties(jaka_driver rc_ctrl_node PROPERTIES
  BUILD_RPATH "${LIBRARY_DIR}"
  INSTALL_RPATH "$ORIGIN"
)

# Experimental EDG node is built only when explicitly requested. Give it the
# matching V2.3 headers and a private runtime library; legacy nodes stay intact.
option(XRT_BUILD_EDG_TELEOP "Build experimental EDG Cartesian teleop node" OFF)
if(XRT_BUILD_EDG_TELEOP)
  set(EDG_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../others/jaka_edg_aarch64_min/linux-aarch64")
  foreach(header JAKAZuRobot.h jktypes.h jkerr.h)
    configure_file("${EDG_ROOT}/include/cpp/${header}"
                   "${CMAKE_CURRENT_BINARY_DIR}/edg_include/jaka_driver/${header}" COPYONLY)
  endforeach()
  add_executable(rc_ctrl_edg_node src/rc_ctrl_node.cpp src/pgi140_gripper.cpp src/pgi140_protocol.cpp)
  target_compile_definitions(rc_ctrl_edg_node PRIVATE XRT_EDG_BACKEND=1)
  target_include_directories(rc_ctrl_edg_node BEFORE PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/edg_include" include)
  ament_target_dependencies(rc_ctrl_edg_node rclcpp std_msgs geometry_msgs sensor_msgs jaka_msgs)
  target_link_libraries(rc_ctrl_edg_node "${EDG_ROOT}/lib/libjakaAPI.so")
  set_target_properties(rc_ctrl_edg_node PROPERTIES BUILD_RPATH "${EDG_ROOT}/lib" INSTALL_RPATH "$ORIGIN/edg")
  install(TARGETS rc_ctrl_edg_node DESTINATION lib/${PROJECT_NAME})
  install(FILES "${EDG_ROOT}/lib/libjakaAPI.so" DESTINATION lib/${PROJECT_NAME}/edg)
endif()

# Install executables
install(TARGETS
  jaka_driver
  rc_ctrl_node
  DESTINATION lib/${PROJECT_NAME}
)

# Keep the ARM64 JAKA SDK beside the nodes that load it. The installed nodes
# use $ORIGIN as their RPATH so the library is found after colcon install.
install(FILES lib/libjakaAPI.so
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(pgi140_protocol_test
    test/pgi140_protocol_test.cpp
    src/pgi140_protocol.cpp
  )
  target_include_directories(pgi140_protocol_test PRIVATE include)
  add_test(NAME pgi140_protocol_test COMMAND pgi140_protocol_test)

  add_executable(servo_guard_test test/servo_guard_test.cpp)
  target_include_directories(servo_guard_test PRIVATE include)
  add_test(NAME servo_guard_test COMMAND servo_guard_test)

  add_executable(orientation_math_test test/orientation_math_test.cpp)
  target_include_directories(orientation_math_test PRIVATE include)
  add_test(NAME orientation_math_test COMMAND orientation_math_test)
endif()

ament_package()
