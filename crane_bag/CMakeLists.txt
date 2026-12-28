cmake_minimum_required(VERSION 3.12)
project(crane_bag)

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

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
find_package(zstd REQUIRED)

# Bag Analysis CLI Tool
ament_auto_add_executable(crane_bag
  src/bag/crane_bag_main.cpp
  src/bag/bag_reader.cpp
  src/bag/bag_survey.cpp
  src/bag/bag_events.cpp
  src/bag/bag_tracking.cpp
  src/bag/bag_control.cpp
  src/bag/bag_referee.cpp
  src/bag/bag_pass.cpp
  src/bag/bag_kick_stats.cpp
  src/bag/msg_extractors.cpp
)
target_include_directories(crane_bag PRIVATE src/bag)
# rosx_introspectionライブラリはnonstd::span_lite::spanでコンパイルされているため、
# C++20のstd::spanが選択されるとABIミスマッチが発生する。
# span_CONFIG_SELECT_SPAN=1 でnonstd実装を強制する。
target_compile_definitions(crane_bag PRIVATE span_CONFIG_SELECT_SPAN=1)
target_link_libraries(crane_bag
  rosx_introspection::rosx_introspection
  mcap_vendor::mcap
  magic_enum::magic_enum
  zstd::zstd
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # パスイベント検出器の単体テスト（bag_pass は rosx_introspection 非依存の純関数）
  ament_auto_add_gtest(test_bag_pass test/test_bag_pass.cpp src/bag/bag_pass.cpp)
  target_include_directories(test_bag_pass PRIVATE src/bag)

  ament_auto_add_gtest(test_bag_events test/test_bag_events.cpp
    src/bag/bag_events.cpp src/bag/bag_pass.cpp)
  target_include_directories(test_bag_events PRIVATE src/bag)
  target_link_libraries(test_bag_events magic_enum::magic_enum)

  ament_auto_add_gtest(test_bag_tracking test/test_bag_tracking.cpp src/bag/bag_tracking.cpp)
  target_include_directories(test_bag_tracking PRIVATE src/bag)

  ament_auto_add_gtest(test_bag_survey test/test_bag_survey.cpp src/bag/bag_survey.cpp)
  target_include_directories(test_bag_survey PRIVATE src/bag)

  ament_auto_add_gtest(test_bag_reader test/test_bag_reader.cpp
    src/bag/bag_reader.cpp src/bag/msg_extractors.cpp)
  target_include_directories(test_bag_reader PRIVATE src/bag)
  target_compile_definitions(test_bag_reader PRIVATE span_CONFIG_SELECT_SPAN=1)
  target_link_libraries(test_bag_reader
    rosx_introspection::rosx_introspection
    mcap_vendor::mcap
    zstd::zstd
  )

  ament_auto_add_gtest(test_kick_stats test/test_kick_stats.cpp src/bag/bag_kick_stats.cpp)
  target_include_directories(test_kick_stats PRIVATE src/bag)
endif()

ament_auto_package()
