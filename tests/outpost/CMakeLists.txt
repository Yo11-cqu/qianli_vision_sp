cmake_minimum_required(VERSION 3.16)
project(outpost_fixed_mode_regression LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
option(OUTPOST_SANITIZE "Enable undefined-behavior sanitizer" OFF)
get_filename_component(VISION_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
enable_testing()

# Compile actual production sources without the top-level hardware/inference dependencies.
add_library(outpost_subject STATIC
  ${VISION_ROOT}/tasks/auto_aim/armor.cpp
  ${VISION_ROOT}/tasks/auto_aim/target.cpp
  ${VISION_ROOT}/tasks/auto_aim/outpost_height.cpp
  ${VISION_ROOT}/tasks/auto_aim/aimer.cpp
  ${VISION_ROOT}/tasks/auto_aim/planner/planner.cpp
  ${VISION_ROOT}/tasks/auto_aim/planner/quintic_polynomial.cpp
  ${VISION_ROOT}/tasks/auto_aim/planner/tinympc/admm.cpp
  ${VISION_ROOT}/tasks/auto_aim/planner/tinympc/tiny_api.cpp
  ${VISION_ROOT}/tasks/auto_aim/planner/tinympc/codegen.cpp
  ${VISION_ROOT}/tasks/auto_aim/planner/tinympc/rho_benchmark.cpp
  ${VISION_ROOT}/tools/extended_kalman_filter.cpp
  ${VISION_ROOT}/tools/math_tools.cpp
  ${VISION_ROOT}/tools/trajectory.cpp
  ${VISION_ROOT}/tools/logger.cpp)
target_include_directories(outpost_subject PUBLIC ${VISION_ROOT} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(outpost_subject PUBLIC Eigen3::Eigen ${OpenCV_LIBS} fmt::fmt spdlog::spdlog yaml-cpp)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_definitions(outpost_subject PUBLIC _GLIBCXX_ASSERTIONS)
  if(OUTPOST_SANITIZE)
    target_compile_options(outpost_subject PUBLIC -fsanitize=undefined -fno-sanitize-recover=all)
    target_link_options(outpost_subject PUBLIC -fsanitize=undefined)
  endif()
endif()
foreach(test height mode ballistic_aim)
  add_executable(${test}_test ${test}_test.cpp)
  target_link_libraries(${test}_test PRIVATE outpost_subject)
  add_test(NAME outpost_${test} COMMAND ${test}_test ${CMAKE_CURRENT_LIST_DIR}/fixture.yaml)
  set_tests_properties(outpost_${test} PROPERTIES TIMEOUT 90)
endforeach()



# Compile the constructor/configuration integration without linking detector or solver implementations.
add_library(outpost_tracker_compile OBJECT ${VISION_ROOT}/tasks/auto_aim/tracker.cpp)
target_link_libraries(outpost_tracker_compile PRIVATE outpost_subject)
target_include_directories(outpost_tracker_compile PRIVATE ${VISION_ROOT}/backend)

add_executable(ordinary_probe ordinary_probe.cpp)
target_link_libraries(ordinary_probe PRIVATE outpost_subject)
add_test(NAME ordinary_smoke COMMAND ordinary_probe ${CMAKE_CURRENT_LIST_DIR}/fixture.yaml)
set(OUTPOST_BASELINE_ROOT "" CACHE PATH "Optional exported original checkout for ordinary-target comparison")
if(OUTPOST_BASELINE_ROOT)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  get_target_property(subject_sources outpost_subject SOURCES)
  set(baseline_sources)
  foreach(source IN LISTS subject_sources)
    string(REPLACE "${VISION_ROOT}/" "${OUTPOST_BASELINE_ROOT}/" baseline_source "${source}")
    list(APPEND baseline_sources "${baseline_source}")
  endforeach()
  add_library(ordinary_baseline_subject STATIC ${baseline_sources})
  target_include_directories(ordinary_baseline_subject PUBLIC ${OUTPOST_BASELINE_ROOT} ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(ordinary_baseline_subject PUBLIC Eigen3::Eigen ${OpenCV_LIBS} fmt::fmt spdlog::spdlog yaml-cpp)
  add_executable(ordinary_baseline_probe ordinary_probe.cpp)
  target_link_libraries(ordinary_baseline_probe PRIVATE ordinary_baseline_subject)
  add_test(NAME ordinary_baseline_equivalence COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_LIST_DIR}/compare_ordinary.py $<TARGET_FILE:ordinary_baseline_probe>
    $<TARGET_FILE:ordinary_probe> ${CMAKE_CURRENT_LIST_DIR}/fixture.yaml)
endif()
