cmake_minimum_required(VERSION 3.16)

project(main C CXX)

set(CMAKE_C_STANDARD 99)
set(CMAKE_CXX_STANDARD 17)

# -------------------------
# Firmware build
# -------------------------
add_executable(main
    main.c
)

# -------------------------
# GoogleTest
# -------------------------
include(FetchContent)

FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.zip
)

set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)

FetchContent_MakeAvailable(googletest)

# -------------------------
# TESTS (IMPORTANT FIX HERE)
# -------------------------
add_executable(tests
    tests.cpp
    firmware.c
)

target_link_libraries(tests
    GTest::gtest
    GTest::gtest_main
)

enable_testing()

include(GoogleTest)
gtest_discover_tests(tests)