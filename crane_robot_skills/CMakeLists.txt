cmake_minimum_required(VERSION 3.12)
project(crane_robot_skills)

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
find_package(magic_enum REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME}_component SHARED
  DIRECTORY src include
)

target_link_libraries(${PROJECT_NAME}_component magic_enum::magic_enum)

# Enable Unity Build for faster compilation
option(CRANE_UNITY_BUILD "Enable unity build" ON)
if(CRANE_UNITY_BUILD)
  set_target_properties(${PROJECT_NAME}_component PROPERTIES UNITY_BUILD ON)
  set_target_properties(${PROJECT_NAME}_component PROPERTIES UNITY_BUILD_BATCH_SIZE 8)
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_auto_add_gtest(test_center_stop_kick test/test_center_stop_kick.cpp)
  ament_auto_add_gtest(test_line_kick_path test/test_line_kick_path.cpp)
  ament_auto_add_gtest(test_goal_kick_angle test/test_goal_kick_angle.cpp)
  ament_auto_add_gtest(test_line_kick test/test_line_kick.cpp)
  ament_auto_add_gtest(test_free_kicker test/test_free_kicker.cpp)
  ament_auto_add_gtest(test_kick_old test/test_kick_old.cpp)
  ament_auto_add_gtest(test_ball_orbit test/test_ball_orbit.cpp)
  ament_auto_add_gtest(test_ball_approach test/test_ball_approach.cpp)
  ament_auto_add_gtest(test_receive_approach test/test_receive_approach.cpp)
  ament_auto_add_gtest(test_sub_attacker test/test_sub_attacker.cpp)
  ament_auto_add_gtest(test_command_cycle test/test_command_cycle.cpp)
  ament_auto_add_gtest(test_penalty_area_targets test/test_penalty_area_targets.cpp)
endif()

ament_export_dependencies(magic_enum)
ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
