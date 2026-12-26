cmake_minimum_required(VERSION 3.16)
project(rm_vision_cpp VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(RMV_BUILD_TESTS "Build the offline C++ test executable" ON)
option(RMV_BUILD_BENCHMARK "Build the synthetic benchmark executable" ON)
option(RMV_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)

if(WIN32)
  add_compile_definitions(NOMINMAX WIN32_LEAN_AND_MEAN)
endif()

find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio highgui calib3d)

add_library(rmv_core STATIC
  src/config.cpp
  src/protocol.cpp
  src/detector.cpp
  src/tracker.cpp
  src/pipeline.cpp
  src/synthetic.cpp
  src/overlay.cpp
  src/camera.cpp
  src/serial_port.cpp
  src/cli.cpp
  src/calibration.cpp
  src/exposure.cpp
)
target_include_directories(rmv_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(rmv_core PUBLIC ${OpenCV_LIBS})
if(MSVC)
  target_compile_options(rmv_core PUBLIC /W4 /permissive-)
else()
  target_compile_options(rmv_core PUBLIC -Wall -Wextra -Wpedantic)
endif()
if(RMV_WARNINGS_AS_ERRORS)
  if(MSVC)
    target_compile_options(rmv_core PUBLIC /WX)
  else()
    target_compile_options(rmv_core PUBLIC -Werror)
  endif()
endif()

add_executable(rm-vision-cpp src/main.cpp)
target_link_libraries(rm-vision-cpp PRIVATE rmv_core)

add_executable(calib tools/calib.cpp)
target_link_libraries(calib PRIVATE rmv_core)

configure_file(${CMAKE_CURRENT_SOURCE_DIR}/config.toml
               ${CMAKE_CURRENT_BINARY_DIR}/config.toml COPYONLY)

if(RMV_BUILD_BENCHMARK)
  add_executable(rmv_benchmark tools/benchmark.cpp)
  target_link_libraries(rmv_benchmark PRIVATE rmv_core)
endif()

if(RMV_BUILD_TESTS)
  include(CTest)
  add_executable(rmv_tests
    tests/test_main.cpp
    tests/test_config_protocol.cpp
    tests/test_detector_tracker.cpp
    tests/test_pipeline_camera.cpp
    tests/test_cli.cpp
    tests/test_calibration.cpp
    tests/test_exposure.cpp
  )
  target_link_libraries(rmv_tests PRIVATE rmv_core)
  target_include_directories(rmv_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
  add_test(NAME rmv_tests COMMAND rmv_tests)
  set_tests_properties(rmv_tests PROPERTIES
    WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
    ENVIRONMENT "RMV_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}"
  )
endif()
