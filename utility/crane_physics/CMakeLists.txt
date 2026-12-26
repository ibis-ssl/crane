cmake_minimum_required(VERSION 3.12)
project(crane_physics)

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
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/ball_physics_model.cpp
  src/ball_info.cpp
  src/kicker_model.cpp
)

target_link_libraries(${PROJECT_NAME}
  Eigen3::Eigen
  yaml-cpp
)

ament_export_include_directories(
  include
)
ament_export_libraries(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # Physics tests
  ament_auto_add_gtest(test_travel_time test/test_travel_time.cpp)
  target_include_directories(test_travel_time PUBLIC include)
  target_link_libraries(test_travel_time Eigen3::Eigen)

  ament_auto_add_gtest(test_intercept test/test_intercept.cpp)
  target_include_directories(test_intercept PUBLIC include)
  target_link_libraries(test_intercept Eigen3::Eigen)

  ament_auto_add_gtest(test_pass_kick test/test_pass_kick.cpp)
  target_include_directories(test_pass_kick PUBLIC include)
  target_link_libraries(test_pass_kick Eigen3::Eigen)

  ament_auto_add_gtest(test_pass_feasibility test/test_pass_feasibility.cpp)
  target_include_directories(test_pass_feasibility PUBLIC include)
  target_link_libraries(test_pass_feasibility Eigen3::Eigen)

  ament_auto_add_gtest(test_pass_rating_math test/test_pass_rating_math.cpp)
  ament_auto_add_gtest(test_pass_interception test/test_pass_interception.cpp)
  target_include_directories(test_pass_rating_math PUBLIC include)

  ament_auto_add_gtest(test_robot_info test/test_robot_info.cpp)
  target_include_directories(test_robot_info PUBLIC include)
  target_link_libraries(test_robot_info Eigen3::Eigen)

  ament_auto_add_gtest(test_ball_info test/test_ball_info.cpp)
  target_include_directories(test_ball_info PUBLIC include)
  target_link_libraries(test_ball_info Eigen3::Eigen)

  ament_auto_add_gtest(test_ball_rolling_prediction test/test_ball_rolling_prediction.cpp)
  target_include_directories(test_ball_rolling_prediction PUBLIC include)
  target_link_libraries(test_ball_rolling_prediction Eigen3::Eigen)

  ament_auto_add_gtest(test_ball_model test/test_ball_model.cpp)
  target_include_directories(test_ball_model PUBLIC include)
  target_link_libraries(test_ball_model Eigen3::Eigen)

  ament_auto_add_gtest(test_ball_msg_conversion test/test_ball_msg_conversion.cpp)
  target_include_directories(test_ball_msg_conversion PUBLIC include)
  target_link_libraries(test_ball_msg_conversion Eigen3::Eigen)

  ament_auto_add_gtest(test_kicker_model test/test_kicker_model.cpp src/kicker_model.cpp)
  target_include_directories(test_kicker_model PUBLIC include)
  target_link_libraries(test_kicker_model Eigen3::Eigen)

  ament_auto_add_gtest(test_position_assignments test/test_position_assignments.cpp)
  target_include_directories(test_position_assignments PUBLIC include)
  target_link_libraries(test_position_assignments Eigen3::Eigen)

  ament_auto_add_gtest(test_bang_bang_trajectory test/test_bang_bang_trajectory.cpp)
  target_include_directories(test_bang_bang_trajectory PUBLIC include)
  target_link_libraries(test_bang_bang_trajectory Eigen3::Eigen)

  ament_auto_add_gtest(test_penalty_aware_distance test/test_penalty_aware_distance.cpp)
  target_include_directories(test_penalty_aware_distance PUBLIC include)
  target_link_libraries(test_penalty_aware_distance Eigen3::Eigen)
endif()

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
