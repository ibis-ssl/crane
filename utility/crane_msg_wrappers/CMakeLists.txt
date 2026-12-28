cmake_minimum_required(VERSION 3.12)
project(crane_msg_wrappers)

# 既定を Release にする。CMAKE_BUILD_TYPE 未指定だと GCC は最適化なし（-O0）になり、
# 経路計画のような毎周期の計算が桁違いに遅くなる。CI と docker は明示的に Release を
# 指定しているので、これはローカルビルドを同じ条件に揃えるためのもの。
# デバッグ時は -DCMAKE_BUILD_TYPE=Debug または RelWithDebInfo を明示する。
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

# Default to C++20
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
  if(NOT CMAKE_BUILD_TYPE STREQUAL "Release")
    add_compile_options(-g)
  endif()
endif()

add_definitions("-DBOOST_ALLOW_DEPRECATED_HEADERS")

# find dependencies
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED DIRECTORY src)

ament_target_dependencies(${PROJECT_NAME} ${requirement_dependencies})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_auto_add_gtest(test_world_model_wrapper_robot_id
    test/test_world_model_wrapper_robot_id.cpp
  )
  ament_auto_add_gtest(test_slack_time
    test/test_slack_time.cpp
  )
  ament_auto_add_gtest(test_ball_side_hysteresis
    test/test_ball_side_hysteresis.cpp
  )
  ament_auto_add_gtest(test_goal_angle_range
    test/test_goal_angle_range.cpp
  )
  ament_auto_add_gtest(test_robot_command_lookahead
    test/test_robot_command_lookahead.cpp
  )
  ament_auto_add_gtest(test_pass_rating
    test/test_pass_rating.cpp
  )
  ament_auto_add_gtest(test_pass_planner
    test/test_pass_planner.cpp
  )
  ament_auto_add_gtest(test_pass_line
    test/test_pass_line.cpp
  )
  ament_auto_add_gtest(test_world_model_physics_config
    test/test_world_model_physics_config.cpp
  )
  ament_auto_add_gtest(test_penalty_area_margin
    test/test_penalty_area_margin.cpp
  )
  ament_auto_add_gtest(test_slack_utils
    test/test_slack_utils.cpp
  )
endif()

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
