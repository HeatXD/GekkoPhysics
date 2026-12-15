cmake_minimum_required(VERSION 3.20)
project(GekkoPhysics LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)

option(GEKKOPHYSICS_BUILD_TESTS "Build the tests" ${PROJECT_IS_TOP_LEVEL})
option(GEKKOPHYSICS_BUILD_BENCHMARKS "Build the benchmark" ${PROJECT_IS_TOP_LEVEL})
option(GEKKOPHYSICS_BUILD_EXAMPLES "Build the raylib test scene" OFF)

include(cmake/PatchFpm.cmake)

add_library(GekkoPhysics STATIC
    src/gekko_algo.cpp
    src/gekko_physics.cpp
)
target_include_directories(GekkoPhysics PUBLIC include ${FPM_PATCHED})
target_include_directories(GekkoPhysics PRIVATE thirdparty/xxhash)

if(GEKKOPHYSICS_BUILD_TESTS)
    enable_testing()
    add_executable(GekkoPhysicsTests
        tests/main.cpp
        tests/gekko_algo_tests.cpp
        tests/gekko_determinism_tests.cpp
        tests/gekko_ds_tests.cpp
        tests/gekko_fixed_point_tests.cpp
        tests/gekko_save_tests.cpp
        tests/gekko_world_tests.cpp
    )
    target_include_directories(GekkoPhysicsTests PRIVATE thirdparty/doctest)
    target_link_libraries(GekkoPhysicsTests PRIVATE GekkoPhysics)
    add_test(NAME GekkoPhysicsTests COMMAND GekkoPhysicsTests)
endif()

if(GEKKOPHYSICS_BUILD_BENCHMARKS)
    add_executable(GekkoPhysicsBenchmark benchmarks/benchmark.cpp)
    target_include_directories(GekkoPhysicsBenchmark PRIVATE tests)
    target_link_libraries(GekkoPhysicsBenchmark PRIVATE GekkoPhysics)
endif()

if(GEKKOPHYSICS_BUILD_EXAMPLES)
    include(FetchContent)
    FetchContent_Declare(raylib
        GIT_REPOSITORY https://github.com/raysan5/raylib.git
        GIT_TAG 5.5
        GIT_SHALLOW TRUE
    )
    FetchContent_Declare(raylib_cpp
        GIT_REPOSITORY https://github.com/RobLoach/raylib-cpp.git
        GIT_TAG v5.5.0
        GIT_SHALLOW TRUE
    )
    set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(BUILD_RAYLIB_CPP_EXAMPLES OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(raylib raylib_cpp)

    add_executable(TestScene examples/test_scene.cpp)
    target_link_libraries(TestScene PRIVATE GekkoPhysics raylib raylib_cpp)
endif()
