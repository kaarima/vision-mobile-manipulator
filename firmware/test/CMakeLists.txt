# PC tests, no robot needed:
#   cmake -S test -B build && cmake --build build && ./build/tests
cmake_minimum_required(VERSION 3.10)
project(robot_tests CXX)
set(CMAKE_CXX_STANDARD 17)
add_executable(tests tests.cpp ../lib/core/mission.cpp)
target_include_directories(tests PRIVATE ../lib/core)
target_compile_options(tests PRIVATE -Wall -Wextra)
enable_testing()
add_test(NAME tests COMMAND tests)
