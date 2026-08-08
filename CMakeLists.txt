cmake_minimum_required(VERSION 3.16)
project(body_systems_controller LANGUAGES CXX)

# C++17 — a common, well-supported standard for embedded C++ toolchains.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -O2)

enable_testing()
add_executable(test_bodyctrl tests/test_bodyctrl.cpp)
target_include_directories(test_bodyctrl PRIVATE include)
add_test(NAME bodyctrl COMMAND test_bodyctrl)
