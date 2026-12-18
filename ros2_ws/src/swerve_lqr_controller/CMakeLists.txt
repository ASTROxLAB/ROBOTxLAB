cmake_minimum_required(VERSION 3.16)
project(swerve_lqr_controller)

# Default to Release so Eigen3 matrix ops run vectorized on Raspberry Pi, Jetson, and Intel NUC.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Build type (Release, RelWithDebInfo, Debug)" FORCE)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ==================== MULTI-DEVICE & MULTI-ARCH CONFIGURATION ====================
# SWERVE_TARGET_DEVICE: AUTO | GENERIC | INTEL_NUC | RASPBERRY_PI | JETSON
set(SWERVE_TARGET_DEVICE "AUTO" CACHE STRING
  "Target hardware profile: AUTO | GENERIC | INTEL_NUC | RASPBERRY_PI | JETSON")
set_property(CACHE SWERVE_TARGET_DEVICE PROPERTY STRINGS
  AUTO GENERIC INTEL_NUC RASPBERRY_PI JETSON)

option(BUILD_SIMULATION "Build the swerve_sim_node 4WIS/4WID simulator" ON)
option(BUILD_WEB_APP "Build the standalone swerve_web_node HTTP/SSE web control server" ON)

string(TOUPPER "${SWERVE_TARGET_DEVICE}" _SWERVE_DEV_UPPER)
set(_RESOLVED_DEVICE "${_SWERVE_DEV_UPPER}")
set(_DT_MODEL_TEXT "")

if(EXISTS "/proc/device-tree/model" AND NOT CMAKE_CROSSCOMPILING)
  file(READ "/proc/device-tree/model" _DT_RAW LIMIT 256 HEX)
  execute_process(
    COMMAND tr -d "\\000"
    INPUT_FILE "/proc/device-tree/model"
    OUTPUT_VARIABLE _DT_MODEL_TEXT
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
  )
endif()

if(_RESOLVED_DEVICE STREQUAL "AUTO")
  if(CMAKE_CROSSCOMPILING)
    set(_RESOLVED_DEVICE "GENERIC")
  elseif(_DT_MODEL_TEXT MATCHES "Raspberry Pi")
    set(_RESOLVED_DEVICE "RASPBERRY_PI")
  elseif(_DT_MODEL_TEXT MATCHES "Jetson|Orin|Xavier|NVIDIA" OR EXISTS "/etc/nv_tegra_release")
    set(_RESOLVED_DEVICE "JETSON")
  elseif(EXISTS "/sys/devices/virtual/dmi/id/product_name")
    file(READ "/sys/devices/virtual/dmi/id/product_name" _DMI_PROD)
    if(_DMI_PROD MATCHES "NUC")
      set(_RESOLVED_DEVICE "INTEL_NUC")
    else()
      set(_RESOLVED_DEVICE "GENERIC")
    endif()
  else()
    set(_RESOLVED_DEVICE "GENERIC")
  endif()
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)

  # Apply architecture-appropriate SIMD flags when targeting Intel NUC, Raspberry Pi, or Jetson
  if(_RESOLVED_DEVICE STREQUAL "INTEL_NUC" AND CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
    add_compile_options(-march=x86-64-v3 -mfma)
  elseif(_RESOLVED_DEVICE STREQUAL "RASPBERRY_PI" AND CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
    if(_DT_MODEL_TEXT MATCHES "Raspberry Pi 5")
      add_compile_options(-mcpu=cortex-a76)
    else()
      add_compile_options(-mcpu=cortex-a72)
    endif()
  elseif(_RESOLVED_DEVICE STREQUAL "JETSON" AND CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
    if(_DT_MODEL_TEXT MATCHES "Orin")
      add_compile_options(-mcpu=cortex-a78ae)
    else()
      add_compile_options(-march=armv8.2-a+fp16+simd)
    endif()
  endif()
endif()

message(STATUS
  "swerve_lqr_controller: arch=${CMAKE_SYSTEM_PROCESSOR}, target=${_RESOLVED_DEVICE}, build_type=${CMAKE_BUILD_TYPE}")

# ==================== ROS 2 PACKAGES (Humble / Jazzy / Kilted / Lyrical) ====================
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)

# Helper supporting modern <pkg>_TARGETS (Jazzy/Lyrical) and Humble ament_target_dependencies
function(swerve_link_ros_deps target_name)
  set(_legacy_pkgs "")
  foreach(_pkg IN LISTS ARGN)
    if(DEFINED ${_pkg}_TARGETS)
      target_link_libraries(${target_name} PRIVATE ${${_pkg}_TARGETS})
    elseif(TARGET ${_pkg}::${_pkg})
      target_link_libraries(${target_name} PRIVATE ${_pkg}::${_pkg})
    else()
      list(APPEND _legacy_pkgs ${_pkg})
    endif()
  endforeach()
  if(_legacy_pkgs)
    ament_target_dependencies(${target_name} ${_legacy_pkgs})
  endif()
endfunction()

# ==================== 1. PURE C++20 + EIGEN CORE LIBRARY ====================
add_library(swerve_lqr_core SHARED
  src/core/dare_solver.cpp
  src/core/device_profile.cpp
  src/core/host_health.cpp
  src/core/path_spline.cpp
  src/core/arc_geometry.cpp
  src/core/vel_profile.cpp
  src/core/traj_lookup.cpp
  src/core/heading_ref.cpp
  src/core/track_preset.cpp
  src/core/kinematics.cpp
  src/core/se2_lie_ops.cpp
  src/core/module_step.cpp
  src/core/lqr_tracker.cpp
  src/core/lqr_command.cpp
  src/core/lqr_shaping.cpp
)
target_compile_definitions(swerve_lqr_core PRIVATE SWERVE_BUILD_TARGET="${_RESOLVED_DEVICE}")
target_include_directories(swerve_lqr_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(swerve_lqr_core PUBLIC Eigen3::Eigen)

set(_EXPORT_LIBS swerve_lqr_core)
set(_EXEC_TARGETS swerve_lqr_controller_node)

# ==================== 2. ROS 2 LQR CONTROLLER NODE ====================
add_executable(swerve_lqr_controller_node
  src/ctrl/swerve_ctrl.cpp
  src/ctrl/ctrl_params.cpp
  src/ctrl/ctrl_apply.cpp
  src/ctrl/ctrl_inputs.cpp
  src/ctrl/ctrl_output.cpp
)
target_link_libraries(swerve_lqr_controller_node PRIVATE
  swerve_lqr_core
  rclcpp::rclcpp
  tf2::tf2
)
swerve_link_ros_deps(swerve_lqr_controller_node
  nav_msgs geometry_msgs sensor_msgs std_msgs
)

# ==================== 3. BUILT-IN 4WIS/4WID SWERVE SIMULATOR NODE ====================
if(BUILD_SIMULATION)
  add_executable(swerve_sim_node
    src/sim/swerve_sim.cpp
    src/sim/sim_params.cpp
    src/sim/sim_services.cpp
    src/sim/sim_command.cpp
    src/sim/sim_metrics.cpp
    src/sim/sim_outputs.cpp
    src/sim/sim_markers_track.cpp
    src/sim/sim_markers_chassis.cpp
  )
  target_link_libraries(swerve_sim_node PRIVATE
    swerve_lqr_core
    rclcpp::rclcpp
    tf2::tf2
    tf2_ros::tf2_ros
  )
  swerve_link_ros_deps(swerve_sim_node
    rcl_interfaces nav_msgs geometry_msgs sensor_msgs std_msgs std_srvs visualization_msgs
  )
  list(APPEND _EXEC_TARGETS swerve_sim_node)
endif()

# ==================== 4. STANDALONE ROS 2 WEB MISSION CONTROL SERVER ====================
if(BUILD_WEB_APP)
  add_executable(swerve_web_node
    src/web/swerve_web.cpp
    src/web/web_json.cpp
    src/web/web_ros_sync.cpp
    src/web/web_state_json.cpp
    src/web/web_http_server.cpp
    src/web/web_http_client.cpp
    src/web/web_actions.cpp
    src/web/web_urdf_loader.cpp
    src/web/web_yaml_io.cpp
  )
  target_link_libraries(swerve_web_node PRIVATE
    swerve_lqr_core
    ament_index_cpp::ament_index_cpp
    rclcpp::rclcpp
    tf2::tf2
    Threads::Threads
  )
  swerve_link_ros_deps(swerve_web_node
    rcl_interfaces nav_msgs geometry_msgs sensor_msgs std_msgs std_srvs visualization_msgs
  )
  list(APPEND _EXEC_TARGETS swerve_web_node)
endif()

# ==================== INSTALL & TESTS ====================
install(TARGETS ${_EXPORT_LIBS}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS ${_EXEC_TARGETS}
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch rviz urdf web
  DESTINATION share/${PROJECT_NAME}
)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/scripts")
  install(DIRECTORY scripts/
    DESTINATION share/${PROJECT_NAME}/scripts
    USE_SOURCE_PERMISSIONS
  )
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  foreach(test_name
      test_riccati test_gains
      test_inverse test_forward test_se2maps test_stepper
      test_spline test_profile test_lookup test_heading
      test_tracker test_modes test_looping test_device_profile)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/${test_name}.cpp")
      ament_add_gtest(${test_name} test/${test_name}.cpp)
      target_link_libraries(${test_name} swerve_lqr_core)
    endif()
  endforeach()
endif()

ament_export_include_directories(include)
ament_export_libraries(swerve_lqr_core)
ament_export_dependencies(Eigen3)
ament_package()
