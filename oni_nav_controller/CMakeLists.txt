cmake_minimum_required(VERSION 3.8)
project(oni_nav_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(oni_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

set(ACADOS_INSTALL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../deps/acados_install" CACHE PATH "Acados install directory")
get_filename_component(ACADOS_INSTALL_DIR "${ACADOS_INSTALL_DIR}" ABSOLUTE)
set(ACADOS_INCLUDE_DIR "${ACADOS_INSTALL_DIR}/include")
set(ACADOS_LIB_DIR "${ACADOS_INSTALL_DIR}/lib")

if(EXISTS "${ACADOS_LIB_DIR}/libacados.so")
  set(ONI_NAV_WITH_ACADOS ON)
  message(STATUS "Building with Acados NMPC from ${ACADOS_INSTALL_DIR}")
  add_subdirectory(c_generated_code)
else()
  set(ONI_NAV_WITH_ACADOS OFF)
  message(WARNING "Acados not found at ${ACADOS_LIB_DIR}; NMPC disabled")
endif()

set(ONI_NAV_CORE_SOURCES
  src/lidar_point_filter.cpp
  src/state_estimator.cpp
  src/phase_fsm.cpp
  src/failsafe.cpp
  src/target_localizer.cpp
  src/obstacle_model.cpp
  src/motion_controller.cpp
  src/system_state_machine.cpp
  src/velocity_guard.cpp
)

if(ONI_NAV_WITH_ACADOS)
  list(APPEND ONI_NAV_CORE_SOURCES src/nmpc_solver.cpp)
endif()

add_library(oni_nav_core ${ONI_NAV_CORE_SOURCES})

target_include_directories(oni_nav_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(oni_nav_core PUBLIC Eigen3::Eigen)

if(ONI_NAV_WITH_ACADOS)
  target_include_directories(oni_nav_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/c_generated_code
    ${ACADOS_INCLUDE_DIR}
    ${ACADOS_INCLUDE_DIR}/acados
    ${ACADOS_INCLUDE_DIR}/blasfeo/include
    ${ACADOS_INCLUDE_DIR}/hpipm/include
  )
  target_link_libraries(oni_nav_core PUBLIC oni_nmpc_acados)
  target_compile_definitions(oni_nav_core PUBLIC ONI_NAV_WITH_ACADOS=1)
endif()

add_executable(nav_controller_node src/nav_controller_node.cpp)

target_include_directories(nav_controller_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(nav_controller_node
  rcl_interfaces
  rclcpp
  geometry_msgs
  sensor_msgs
  nav_msgs
  std_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  oni_msgs
)

target_link_libraries(nav_controller_node oni_nav_core)

set_target_properties(nav_controller_node PROPERTIES
  BUILD_RPATH "${ACADOS_LIB_DIR}"
  INSTALL_RPATH "${ACADOS_LIB_DIR}"
)

add_executable(cmd_vel_odom_node src/cmd_vel_odom_node.cpp)
ament_target_dependencies(cmd_vel_odom_node rclcpp geometry_msgs nav_msgs)

install(TARGETS oni_nav_core nav_controller_node cmd_vel_odom_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(PROGRAMS
  scripts/mock_nav_inputs.py
  scripts/generate_nmpc_solver.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(ONI_NAV_WITH_ACADOS)
  # libacados.so has no RPATH for its own dependencies (hpipm, blasfeo,
  # qpOASES_e), so sourcing install/setup.bash must put them on LD_LIBRARY_PATH.
  set(AMENT_CMAKE_ENVIRONMENT_HOOKS_DESC_oni_nav_controller_acados
    "prepend-non-duplicate;LD_LIBRARY_PATH;${ACADOS_LIB_DIR}")
  ament_environment_hooks(env-hooks/oni_nav_controller_acados.sh.in)
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_cmd_vel_odom.py
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    ENV ROS_LOCALHOST_ONLY=1
    TARGET test_cmd_vel_odom
    ARGS "executable:=$<TARGET_FILE:cmd_vel_odom_node>"
  )
  add_launch_test(test/test_lidar_obstacles.py
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    ENV ROS_LOCALHOST_ONLY=1
    TARGET test_lidar_obstacles
    ARGS "executable:=$<TARGET_FILE:nav_controller_node>"
  )
  add_launch_test(test/test_reacquire.py
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    ENV ROS_LOCALHOST_ONLY=1
    TARGET test_reacquire
    ARGS "executable:=$<TARGET_FILE:nav_controller_node>"
  )

  ament_add_gtest(test_state_estimator test/test_state_estimator.cpp)
  target_link_libraries(test_state_estimator oni_nav_core)

  ament_add_gtest(test_phase_fsm test/test_phase_fsm.cpp)
  target_link_libraries(test_phase_fsm oni_nav_core)

  ament_add_gtest(test_target_localizer test/test_target_localizer.cpp)
  target_link_libraries(test_target_localizer oni_nav_core)

  ament_add_gtest(test_obstacle_model test/test_obstacle_model.cpp)
  target_link_libraries(test_obstacle_model oni_nav_core)

  ament_add_gtest(test_lidar_point_filter test/test_lidar_point_filter.cpp)
  target_link_libraries(test_lidar_point_filter oni_nav_core)

  ament_add_gtest(test_motion_controller test/test_motion_controller.cpp)
  target_link_libraries(test_motion_controller oni_nav_core)

  ament_add_gtest(test_system_state_machine test/test_system_state_machine.cpp)
  target_link_libraries(test_system_state_machine oni_nav_core)

  ament_add_gtest(test_velocity_guard test/test_velocity_guard.cpp)
  target_link_libraries(test_velocity_guard oni_nav_core)

  if(ONI_NAV_WITH_ACADOS)
    ament_add_gtest(test_nmpc_solver test/test_nmpc_solver.cpp
      APPEND_LIBRARY_DIRS "${ACADOS_LIB_DIR}")
    target_link_libraries(test_nmpc_solver oni_nav_core)
    set_target_properties(test_nmpc_solver PROPERTIES
      BUILD_RPATH "${ACADOS_LIB_DIR}"
    )
  endif()
endif()

ament_package()
