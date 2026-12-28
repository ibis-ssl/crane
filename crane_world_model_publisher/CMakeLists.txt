cmake_minimum_required(VERSION 3.12)
project(crane_world_model_publisher)

# 既定を Release にする。CMAKE_BUILD_TYPE 未指定だと GCC は最適化なし（-O0）になり、
# 経路計画のような毎周期の計算が桁違いに遅くなる。CI と docker は明示的に Release を
# 指定しているので、これはローカルビルドを同じ条件に揃えるためのもの。
# デバッグ時は -DCMAKE_BUILD_TYPE=Debug または RelWithDebInfo を明示する。
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

# Default to C++20
if (NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif ()

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
  if(NOT CMAKE_BUILD_TYPE STREQUAL "Release")
    add_compile_options(-g)
  endif()
endif ()

add_definitions("-DBOOST_ALLOW_DEPRECATED_HEADERS")

find_package(ament_cmake_auto REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(yaml-cpp REQUIRED)
ament_auto_find_build_dependencies()

include_directories(${robocup_ssl_msgs_INCLUDE_DIRS})

set(WORLD_MODEL_PUBLISHER_SRCS
  src/world_model_publisher.cpp
  src/world_model_data_provider.cpp
  src/visualization_manager.cpp
)

ament_auto_add_library(${PROJECT_NAME}_component SHARED ${WORLD_MODEL_PUBLISHER_SRCS})

# Enable Unity Build for faster compilation
option(CRANE_UNITY_BUILD "Enable unity build" ON)
if(CRANE_UNITY_BUILD)
  set_target_properties(${PROJECT_NAME}_component PROPERTIES UNITY_BUILD ON)
  set_target_properties(${PROJECT_NAME}_component PROPERTIES UNITY_BUILD_BATCH_SIZE 4)
endif()

target_link_libraries(${PROJECT_NAME}_component
        ${robocup_ssl_msgs_LIBRARIES}
        robocup_ssl_msgs::robocup_ssl_msgs_proto
        ${Boost_LIBRARIES}
        yaml-cpp
)

rclcpp_components_register_nodes(${PROJECT_NAME}_component "crane::WorldModelPublisherComponent")

ament_auto_add_executable(${PROJECT_NAME}_node src/world_model_publisher_node.cpp)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME}_component glog)

ament_auto_add_executable(yaw_response_lag_estimator_node
  src/yaw_response_lag_estimator.cpp
  src/yaw_response_lag_estimator_node.cpp
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  ament_auto_add_gtest(test_vision_ball_velocity_estimator test/test_vision_ball_velocity_estimator.cpp)
  ament_auto_add_gtest(test_tracker_source test/test_tracker_source.cpp)
  target_link_libraries(test_tracker_source ${PROJECT_NAME}_component)
  set_tests_properties(test_tracker_source PROPERTIES ENVIRONMENT "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
  ament_auto_add_gtest(test_tracker_source_recorder test/test_tracker_source_recorder.cpp)
  target_link_libraries(test_tracker_source_recorder ${PROJECT_NAME}_component)
  ament_auto_add_gtest(test_robot_observation_freshness test/test_robot_observation_freshness.cpp)
  target_link_libraries(test_robot_observation_freshness ${PROJECT_NAME}_component)
  set_tests_properties(test_robot_observation_freshness PROPERTIES ENVIRONMENT "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
  ament_auto_add_gtest(test_virtual_ball test/test_virtual_ball.cpp)
  target_link_libraries(test_virtual_ball ${PROJECT_NAME}_component)
  set_tests_properties(test_virtual_ball PROPERTIES ENVIRONMENT "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
  ament_auto_add_gtest(test_robot_odom_fallback test/test_robot_odom_fallback.cpp)
  ament_auto_add_gtest(test_tracker_stale_detector test/test_tracker_stale_detector.cpp)
  ament_auto_add_gtest(test_tracker_frame_gate test/test_tracker_frame_gate.cpp)
  ament_auto_add_gtest(test_yaw_response_lag_estimator
    test/test_yaw_response_lag_estimator.cpp
    src/yaw_response_lag_estimator.cpp
  )
endif()

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR INSTALL_TO_SHARE config)
