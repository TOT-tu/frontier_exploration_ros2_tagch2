cmake_minimum_required(VERSION 3.8)
project(frontier_exploration_ros2)

if(POLICY CMP0069)
  cmake_policy(SET CMP0069 NEW)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TagCh2FrontierCandidate.msg"
  "msg/TagCh2FrontierExportParameters.msg"
  "msg/TagCh2FrontierBatch.msg"
  "msg/TagCh2DecisionRequest.msg"
  "msg/TagCh2DecisionResult.msg"
  "msg/TagCh2DecisionCancel.msg"
  "srv/ControlExploration.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_library(${PROJECT_NAME}_core
  src/frontier_candidate_export.cpp
  src/decision_map.cpp
  src/frontier_suppression.cpp
  src/frontier_policy.cpp
  src/frontier_search.cpp
  src/frontier_explorer_core_endgame.cpp
  src/frontier_explorer_core_init.cpp
  src/frontier_explorer_core_candidate_export.cpp
  src/frontier_explorer_core_maps.cpp
  src/frontier_explorer_core_frontiers.cpp
  src/frontier_explorer_core_suppression.cpp
  src/frontier_explorer_core_dispatch.cpp
  src/mrtsp_ordering.cpp
  src/mrtsp_solver.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME}_core
  ${cpp_typesupport_target}
)
ament_target_dependencies(${PROJECT_NAME}_core
  action_msgs
  geometry_msgs
  nav_msgs
)

add_library(${PROJECT_NAME}_node
  src/frontier_candidate_export_ros.cpp
  src/frontier_explorer_node.cpp
)
target_include_directories(${PROJECT_NAME}_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(${PROJECT_NAME}_node PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME}_node
  ${PROJECT_NAME}_core
  ${cpp_typesupport_target}
)
target_link_options(${PROJECT_NAME}_node PRIVATE -Wl,--no-as-needed)
set(FRONTIER_EXPLORATION_SOURCE_REVISION_OVERRIDE "" CACHE STRING
  "Explicit Git revision embedded in the Explorer deployment identity")
if(FRONTIER_EXPLORATION_SOURCE_REVISION_OVERRIDE)
  set(FRONTIER_EXPLORATION_SOURCE_REVISION "${FRONTIER_EXPLORATION_SOURCE_REVISION_OVERRIDE}")
else()
  execute_process(
    COMMAND git -c safe.directory=${CMAKE_CURRENT_SOURCE_DIR}
      -C ${CMAKE_CURRENT_SOURCE_DIR} rev-parse --show-toplevel
    OUTPUT_VARIABLE FRONTIER_EXPLORATION_SOURCE_ROOT
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
  )
  execute_process(
    COMMAND git -c safe.directory=${FRONTIER_EXPLORATION_SOURCE_ROOT}
      -C ${FRONTIER_EXPLORATION_SOURCE_ROOT} rev-parse --verify HEAD
    OUTPUT_VARIABLE FRONTIER_EXPLORATION_SOURCE_REVISION
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
  )
endif()
if(NOT FRONTIER_EXPLORATION_SOURCE_REVISION)
  set(FRONTIER_EXPLORATION_SOURCE_REVISION "UNKNOWN")
endif()
target_compile_definitions(${PROJECT_NAME}_node PRIVATE
  FRONTIER_EXPLORATION_SOURCE_REVISION="${FRONTIER_EXPLORATION_SOURCE_REVISION}")
ament_target_dependencies(${PROJECT_NAME}_node
  action_msgs
  builtin_interfaces
  geometry_msgs
  nav2_msgs
  nav_msgs
  rclcpp
  rclcpp_action
  std_msgs
  tf2
  tf2_ros
  visualization_msgs
)

add_executable(frontier_explorer
  src/main.cpp
)
target_compile_features(frontier_explorer PUBLIC cxx_std_17)
target_link_libraries(frontier_explorer
  ${PROJECT_NAME}_core
  ${PROJECT_NAME}_node
)
ament_target_dependencies(frontier_explorer
  rclcpp
)

add_executable(frontier_exploration_ctl
  src/frontier_exploration_ctl.cpp
)
target_compile_features(frontier_exploration_ctl PUBLIC cxx_std_17)
target_link_libraries(frontier_exploration_ctl
  ${cpp_typesupport_target}
)
ament_target_dependencies(frontier_exploration_ctl
  rclcpp
)

# Passive RViz debug observer. It links against the core library to reuse the
# same frontier extraction and scoring code, but it is installed as a separate
# executable so visualization never becomes part of the navigation control path.
add_executable(frontier_debug_observer
  src/debug/debug_observer_node.cpp
  src/debug/debug_analyzer.cpp
  src/debug/debug_markers.cpp
)
target_compile_features(frontier_debug_observer PUBLIC cxx_std_17)
target_link_libraries(frontier_debug_observer
  ${PROJECT_NAME}_core
)
ament_target_dependencies(frontier_debug_observer
  geometry_msgs
  nav_msgs
  rclcpp
  std_msgs
  tf2
  tf2_ros
  visualization_msgs
)

if(CMAKE_BUILD_TYPE STREQUAL "Release" OR CMAKE_BUILD_TYPE STREQUAL "RelWithDebInfo")
  include(CheckIPOSupported)
  check_ipo_supported(RESULT ipo_supported OUTPUT ipo_error)
  if(ipo_supported)
    set_property(TARGET ${PROJECT_NAME}_core PROPERTY INTERPROCEDURAL_OPTIMIZATION TRUE)
    set_property(TARGET ${PROJECT_NAME}_node PROPERTY INTERPROCEDURAL_OPTIMIZATION TRUE)
    set_property(TARGET frontier_explorer PROPERTY INTERPROCEDURAL_OPTIMIZATION TRUE)
    set_property(TARGET frontier_exploration_ctl PROPERTY INTERPROCEDURAL_OPTIMIZATION TRUE)
    set_property(TARGET frontier_debug_observer PROPERTY INTERPROCEDURAL_OPTIMIZATION TRUE)
  endif()
endif()

install(
  TARGETS
    ${PROJECT_NAME}_core
    ${PROJECT_NAME}_node
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/tag_ch2_candidate_export_recorder.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS
    frontier_explorer
    frontier_exploration_ctl
    frontier_debug_observer
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY
    launch
    config
    srv
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_pytest_test(test_frontier_explorer_launch_parameter_types
    test/test_frontier_explorer_launch_parameter_types.py
  )

  ament_add_gtest(test_frontier_snapshot_and_search
    test/test_frontier_snapshot_and_search.cpp
  )
  target_link_libraries(test_frontier_snapshot_and_search
    ${PROJECT_NAME}_core
  )
  target_include_directories(test_frontier_snapshot_and_search PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  ament_target_dependencies(test_frontier_snapshot_and_search
    action_msgs
    geometry_msgs
    nav_msgs
  )

  ament_add_gtest(test_ours_endgame test/test_ours_endgame.cpp)
  target_link_libraries(test_ours_endgame ${PROJECT_NAME}_core)
  ament_target_dependencies(test_ours_endgame action_msgs geometry_msgs nav_msgs)

  ament_add_gtest(test_unified_navigation_dispatch
    test/test_unified_navigation_dispatch.cpp
  )
  target_link_libraries(test_unified_navigation_dispatch
    ${PROJECT_NAME}_core
  )
  target_include_directories(test_unified_navigation_dispatch PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  ament_target_dependencies(test_unified_navigation_dispatch
    action_msgs
    geometry_msgs
    nav_msgs
  )

  ament_add_gtest(test_preemption_flow
    test/test_preemption_flow.cpp
  )
  target_link_libraries(test_preemption_flow
    ${PROJECT_NAME}_core
  )
  target_include_directories(test_preemption_flow PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  ament_target_dependencies(test_preemption_flow
    action_msgs
    geometry_msgs
    nav_msgs
  )

  ament_add_gtest(test_qos_utils
    test/test_qos_utils.cpp
  )
  target_link_libraries(test_qos_utils
    ${cpp_typesupport_target}
  )
  target_include_directories(test_qos_utils PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  ament_target_dependencies(test_qos_utils
    action_msgs
    geometry_msgs
    nav_msgs
    rclcpp
  )

  ament_add_gtest(test_frontier_suppression
    test/test_frontier_suppression.cpp
  )
  target_link_libraries(test_frontier_suppression
    ${PROJECT_NAME}_core
  )
  target_include_directories(test_frontier_suppression PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  ament_target_dependencies(test_frontier_suppression
    action_msgs
    geometry_msgs
    nav_msgs
  )

  ament_add_gtest(test_decision_map_and_mrtsp
    test/test_decision_map_and_mrtsp.cpp
  )
  target_link_libraries(test_decision_map_and_mrtsp
    ${PROJECT_NAME}_core
  )
  target_include_directories(test_decision_map_and_mrtsp PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  ament_target_dependencies(test_decision_map_and_mrtsp
    action_msgs
    geometry_msgs
    nav_msgs
  )

  ament_add_gtest(test_mrtsp_solver
    test/test_mrtsp_solver.cpp
  )
  target_link_libraries(test_mrtsp_solver
    ${PROJECT_NAME}_core
  )
  target_include_directories(test_mrtsp_solver PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  ament_target_dependencies(test_mrtsp_solver
    action_msgs
    geometry_msgs
    nav_msgs
  )

  ament_add_gtest(test_control_service_and_idle
    test/test_control_service_and_idle.cpp
  )
  target_link_libraries(test_control_service_and_idle
    ${PROJECT_NAME}_core
    ${PROJECT_NAME}_node
    ${cpp_typesupport_target}
  )
  target_include_directories(test_control_service_and_idle PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/src
  )
  ament_target_dependencies(test_control_service_and_idle
    action_msgs
    geometry_msgs
    nav2_msgs
    nav_msgs
    rclcpp
    rclcpp_action
    std_msgs
    tf2
    tf2_ros
    visualization_msgs
  )

  ament_add_gtest(test_candidate_export
    test/test_candidate_export.cpp
  )
  target_link_libraries(test_candidate_export
    ${PROJECT_NAME}_core
    ${PROJECT_NAME}_node
    ${cpp_typesupport_target}
  )
  target_include_directories(test_candidate_export PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  ament_target_dependencies(test_candidate_export
    action_msgs
    builtin_interfaces
    geometry_msgs
    nav_msgs
    rclcpp
    std_msgs
  )

  ament_add_gtest(test_frontier_selection_policy
    test/test_frontier_selection_policy.cpp
  )
  target_link_libraries(test_frontier_selection_policy
    ${PROJECT_NAME}_core
  )
  target_include_directories(test_frontier_selection_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  ament_target_dependencies(test_frontier_selection_policy
    geometry_msgs
    nav_msgs
  )

  ament_add_gtest(test_tag_ch2_v6_1_explorer_acceptance
    test/test_tag_ch2_v6_1_explorer_acceptance.cpp
  )
  target_link_libraries(test_tag_ch2_v6_1_explorer_acceptance
    ${PROJECT_NAME}_core
  )
  target_include_directories(test_tag_ch2_v6_1_explorer_acceptance PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  target_compile_definitions(test_tag_ch2_v6_1_explorer_acceptance PRIVATE
    TAG_CH2_V6_1_EXPLORER_YAML_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/tag_ch2_full_plancost_da_direction_explorer.yaml"
  )
  ament_target_dependencies(test_tag_ch2_v6_1_explorer_acceptance
    action_msgs
    geometry_msgs
    nav_msgs
  )
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  action_msgs
  builtin_interfaces
  geometry_msgs
  nav2_msgs
  nav_msgs
  rclcpp
  rclcpp_action
  rosidl_default_runtime
  std_msgs
  tf2
  tf2_ros
  visualization_msgs
)

ament_package()
