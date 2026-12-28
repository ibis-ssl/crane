cmake_minimum_required(VERSION 3.12)
project(crane_session_coordinator)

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
ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME}_component SHARED
  src/crane_session_coordinator.cpp
  src/configuration_manager.cpp
  src/session_registry.cpp
  src/robot_allocator.cpp
  include/crane_session_coordinator/session_coordinator.hpp
  include/crane_session_coordinator/configuration_manager.hpp
  include/crane_session_coordinator/session_registry.hpp
  include/crane_session_coordinator/robot_allocator.hpp)
target_link_libraries(${PROJECT_NAME}_component ${YAML_CPP_LIBRARIES})

rclcpp_components_register_nodes(${PROJECT_NAME}_component "crane::SessionCoordinatorComponent")

ament_auto_add_executable(${PROJECT_NAME}_node src/crane_session_coordinator_node.cpp)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME}_component glog)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_auto_add_gtest(test_initial_session test/test_initial_session.cpp)
  ament_auto_add_gtest(test_attack_allocation test/test_attack_allocation.cpp)
  ament_auto_add_gtest(test_robot_allocator test/test_robot_allocator.cpp)
  ament_auto_add_gtest(test_sub_attacker_allocation test/test_sub_attacker_allocation.cpp)
  ament_auto_add_gtest(test_marker_allocation test/test_marker_allocation.cpp)
endif()

ament_auto_package(INSTALL_TO_SHARE config USE_SCOPED_HEADER_INSTALL_DIR)
