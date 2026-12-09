cmake_minimum_required(VERSION 3.25)

project(swarm
    VERSION 0.1.0
    DESCRIPTION "Data-oriented C++20 multi-UAV tactical mission planning and swarm simulation engine"
    LANGUAGES CXX
)

option(SWARM_BUILD_TESTS "Build unit and deterministic simulation tests" ON)
option(SWARM_BUILD_VIZ "Build optional native C++20 ImGui/SDL2 live C2 viewer (Phase 5)" OFF)
option(SWARM_ENABLE_ASAN "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
option(SWARM_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" ON)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

add_library(swarm_options INTERFACE)
target_compile_features(swarm_options INTERFACE cxx_std_20)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(swarm_options INTERFACE
        -Wall
        -Wextra
        -Wpedantic
        -Wconversion
        -Wsign-conversion
        -Wshadow
        -Wnon-virtual-dtor
    )
    if(SWARM_WARNINGS_AS_ERRORS)
        target_compile_options(swarm_options INTERFACE -Werror)
    endif()
    if(SWARM_ENABLE_ASAN)
        target_compile_options(swarm_options INTERFACE -fsanitize=address,undefined -fno-omit-frame-pointer)
        target_link_options(swarm_options INTERFACE -fsanitize=address,undefined)
    endif()
endif()

add_library(swarm_core STATIC
    src/env/tactical_map.cpp
    src/plan/planner.cpp
    src/coord/allocator.cpp
    src/coord/spatial_grid.cpp
    src/sim/swarm_engine.cpp
)
target_include_directories(swarm_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(swarm_core PUBLIC swarm_options)

add_executable(swarm-sim src/apps/sim_main.cpp)
target_link_libraries(swarm-sim PRIVATE swarm_core)

add_executable(swarm-mc src/apps/mc_main.cpp)
target_link_libraries(swarm-mc PRIVATE swarm_core)

if(SWARM_BUILD_VIZ)
    add_executable(swarm-viz src/apps/viz_main.cpp)
    target_link_libraries(swarm-viz PRIVATE swarm_core)
endif()

if(SWARM_BUILD_TESTS)
    enable_testing()

    add_executable(test_planner tests/test_planner.cpp)
    target_link_libraries(test_planner PRIVATE swarm_core)
    add_test(NAME swarm.planner COMMAND test_planner)

    add_executable(test_allocator tests/test_allocator.cpp)
    target_link_libraries(test_allocator PRIVATE swarm_core)
    add_test(NAME swarm.allocator COMMAND test_allocator)

    add_executable(test_spatial_grid tests/test_spatial_grid.cpp)
    target_link_libraries(test_spatial_grid PRIVATE swarm_core)
    add_test(NAME swarm.spatial_grid COMMAND test_spatial_grid)
endif()
