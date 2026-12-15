cmake_minimum_required(VERSION 3.20)
project(GekkoPhysics LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)

option(GEKKOPHYSICS_BUILD_TESTS "Build the tests" ${PROJECT_IS_TOP_LEVEL})
option(GEKKOPHYSICS_BUILD_BENCHMARKS "Build the benchmark" ${PROJECT_IS_TOP_LEVEL})
option(GEKKOPHYSICS_BUILD_EXAMPLES "Build the examples" OFF)

include(cmake/PatchFpm.cmake)

add_library(GekkoPhysics
    src/gekko_algo.cpp
    src/gekko_physics.cpp
    src/gekkophysics.cpp
)
target_include_directories(GekkoPhysics PUBLIC include)
target_include_directories(GekkoPhysics PRIVATE include/private ${FPM_PATCHED} thirdparty/xxhash)
if(BUILD_SHARED_LIBS)
    target_compile_definitions(GekkoPhysics PRIVATE GEKKOPHYSICS_DLL_EXPORT)
else()
    target_compile_definitions(GekkoPhysics PUBLIC GEKKOPHYSICS_STATIC)
endif()

if(GEKKOPHYSICS_BUILD_TESTS)
    enable_testing()
    add_executable(GekkoPhysicsTests
        tests/main.cpp
        tests/gekko_algo_tests.cpp
        tests/gekko_character_tests.cpp
        tests/gekko_determinism_tests.cpp
        tests/gekko_ds_tests.cpp
        tests/gekko_fixed_point_tests.cpp
        tests/gekko_save_tests.cpp
        tests/gekko_world_tests.cpp
        tests/gekkophysics_tests.cpp
        tests/gekko_query_tests.cpp
    )
    target_include_directories(GekkoPhysicsTests PRIVATE thirdparty/doctest include/private ${FPM_PATCHED})
    target_link_libraries(GekkoPhysicsTests PRIVATE GekkoPhysics)
    add_test(NAME GekkoPhysicsTests COMMAND GekkoPhysicsTests)
endif()

if(GEKKOPHYSICS_BUILD_BENCHMARKS)
    add_executable(GekkoPhysicsBenchmark benchmarks/benchmark.cpp)
    target_include_directories(GekkoPhysicsBenchmark PRIVATE tests include/private ${FPM_PATCHED})
    target_link_libraries(GekkoPhysicsBenchmark PRIVATE GekkoPhysics)
endif()

if(GEKKOPHYSICS_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()
