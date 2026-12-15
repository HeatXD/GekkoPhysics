cmake_minimum_required(VERSION 3.20)
project(GekkoPhysics LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)

option(GEKKOPHYSICS_BUILD_TESTS "Build the tests" ${PROJECT_IS_TOP_LEVEL})
option(GEKKOPHYSICS_BUILD_BENCHMARKS "Build the benchmark" ${PROJECT_IS_TOP_LEVEL})
option(GEKKOPHYSICS_BUILD_EXAMPLES "Build the examples" OFF)

include(cmake/PatchFpm.cmake)

find_package(Threads REQUIRED)

add_library(GekkoPhysics STATIC
    src/gekko_algo.cpp
    src/gekko_algo_casts.cpp
    src/gekko_broadphase.cpp
    src/gekko_character.cpp
    src/gekko_contacts.cpp
    src/gekko_debug_draw.cpp
    src/gekko_queries.cpp
    src/gekko_save.cpp
    src/gekko_solver.cpp
    src/gekko_step.cpp
    src/gekko_workers.cpp
    src/gekko_world.cpp
)
target_include_directories(GekkoPhysics PUBLIC include ${FPM_PATCHED})
target_include_directories(GekkoPhysics PRIVATE thirdparty/xxhash)
target_link_libraries(GekkoPhysics PUBLIC Threads::Threads)

if(GEKKOPHYSICS_BUILD_TESTS)
    enable_testing()
    add_executable(GekkoPhysicsTests
        tests/main.cpp
        tests/gekko_algo_aabb_tests.cpp
        tests/gekko_algo_obb_pair_tests.cpp
        tests/gekko_algo_obb_tests.cpp
        tests/gekko_algo_tests.cpp
        tests/gekko_api_tests.cpp
        tests/gekko_character_tests.cpp
        tests/gekko_determinism_tests.cpp
        tests/gekko_ds_tests.cpp
        tests/gekko_dynamics_tests.cpp
        tests/gekko_event_tests.cpp
        tests/gekko_fixed_point_tests.cpp
        tests/gekko_group_tests.cpp
        tests/gekko_limit_tests.cpp
        tests/gekko_query_tests.cpp
        tests/gekko_save_tests.cpp
        tests/gekko_sleep_tests.cpp
        tests/gekko_world_save_tests.cpp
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
    add_subdirectory(examples)
endif()
