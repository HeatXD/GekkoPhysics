add_executable(example_hello_world hello_world.cpp)
target_link_libraries(example_hello_world PRIVATE GekkoPhysics)

include(FetchContent)
FetchContent_Declare(raylib
    GIT_REPOSITORY https://github.com/raysan5/raylib.git
    GIT_TAG 5.5
    GIT_SHALLOW TRUE
)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(raylib)

add_library(example_common STATIC
    common/example_app.cpp
    common/raylib_debug_draw.cpp
)
target_include_directories(example_common PUBLIC common)
target_link_libraries(example_common PUBLIC GekkoPhysics raylib)

foreach(name test_scene pyramid_2d pile_3d triggers rollback stress)
    add_executable(example_${name} ${name}.cpp)
    target_link_libraries(example_${name} PRIVATE example_common)
endforeach()
target_include_directories(example_stress PRIVATE ${PROJECT_SOURCE_DIR}/tests)
