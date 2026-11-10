cmake_minimum_required(VERSION 3.16)
project(outpost_merge_regression LANGUAGES CXX)

# Configure this directory directly to avoid camera SDKs and inference backends:
# cmake -S tests/outpost_merge -B build/outpost_merge -DCMAKE_BUILD_TYPE=Release
# cmake --build build/outpost_merge -j2
# ctest --test-dir build/outpost_merge --output-on-failure
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)

get_filename_component(VISION_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
enable_testing()

add_library(outpost_merge_core STATIC
  "${VISION_ROOT}/tasks/auto_aim/armor/armor.cpp"
  "${VISION_ROOT}/tasks/auto_aim/target/target.cpp"
  "${VISION_ROOT}/tasks/auto_aim/target/outpost_height.cpp"
  "${VISION_ROOT}/tools/extended_kalman_filter/extended_kalman_filter.cpp"
  "${VISION_ROOT}/tools/math_tools/math_tools.cpp"
  "${VISION_ROOT}/tools/logger/logger.cpp"
)
target_include_directories(outpost_merge_core PUBLIC "${VISION_ROOT}" ${OpenCV_INCLUDE_DIRS})
target_link_libraries(outpost_merge_core PUBLIC Eigen3::Eigen ${OpenCV_LIBS} fmt::fmt spdlog::spdlog yaml-cpp)
# Keep std::vector bounds checks enabled even in Release (notably the two-plate regression).
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_definitions(outpost_merge_core PUBLIC _GLIBCXX_ASSERTIONS)
endif()

add_executable(outpost_merge_test "${VISION_ROOT}/tests/outpost_merge_test.cpp")
target_link_libraries(outpost_merge_test PRIVATE outpost_merge_core)
add_test(NAME outpost_merge_regression COMMAND outpost_merge_test)

# Reuse the production TinyMPC sources while keeping the test build independent of hardware.
add_subdirectory("${VISION_ROOT}/tasks/auto_aim/planner/tinympc" "${CMAKE_CURRENT_BINARY_DIR}/tinympc")
target_link_libraries(tinympcstatic PUBLIC Eigen3::Eigen)
add_executable(outpost_aim_merge_test
  "${VISION_ROOT}/tests/outpost_aim_merge_test.cpp"
  "${VISION_ROOT}/tasks/auto_aim/aimer/aimer.cpp"
  "${VISION_ROOT}/tasks/auto_aim/planner/planner.cpp"
  "${VISION_ROOT}/tasks/auto_aim/planner/quintic_polynomial/quintic_polynomial.cpp"
  "${VISION_ROOT}/tools/trajectory/trajectory.cpp"
)
target_link_libraries(outpost_aim_merge_test PRIVATE outpost_merge_core tinympcstatic)
add_test(NAME outpost_aim_merge_regression COMMAND outpost_aim_merge_test)
set_tests_properties(outpost_merge_regression outpost_aim_merge_regression PROPERTIES TIMEOUT 30)
