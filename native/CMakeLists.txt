# Dirt Sandbox native engine (Phase 2: foundation). See docs/NATIVE_PHASE2.md.
#
# Targets:
#   dirt_engine      C++ library: the boundary with the Rust libraries (src/ffi), and engine code
#   dirt_ffi_tests   tests of that boundary and of browser parity (any platform)
#   dirt_world       the app's diagnostic world, driving Rapier and dirt_core (any platform; + tests)
#   dirt_native      the application: SDL3 window and input, Direct3D 12, HLSL, Dear ImGui (Windows)
#   dirt_gpu_tests   Direct3D 12 compute tests, run on WARP in CI (Windows)
cmake_minimum_required(VERSION 3.25)
# Windows: the C/C++ runtime linked in (/MT), so dirt_native.exe runs without the Visual C++
# redistributable. The Rust library is built to match (+crt-static below).
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
project(dirt_native VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(DIRT_BUILD_APP "Build the SDL3 + Direct3D 12 application and GPU tests" ${WIN32})
option(DIRT_TRACY "Instrument with the Tracy profiler (on demand: no cost until a viewer connects)" ON)

include(FetchContent)
set(FETCHCONTENT_QUIET ON)

# ---- Rust: engine/dirt_ffi (Rapier + dirt_core), built by Cargo with the `native` profile
# (release optimisations; panics unwind, so the C ABI catches them).
FetchContent_Declare(Corrosion GIT_REPOSITORY https://github.com/corrosion-rs/corrosion.git GIT_TAG v0.6.1 GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(Corrosion)
corrosion_import_crate(MANIFEST_PATH ${CMAKE_CURRENT_SOURCE_DIR}/../engine/Cargo.toml
                       CRATES dirt_ffi PROFILE native CRATE_TYPES staticlib)
if(MSVC)
  corrosion_add_target_rustflags(dirt_ffi "-Ctarget-feature=+crt-static")
endif()

add_library(dirt_engine STATIC src/ffi/dirt.cpp)
target_include_directories(dirt_engine PUBLIC src ${CMAKE_CURRENT_SOURCE_DIR}/../engine/dirt_ffi/include)
target_link_libraries(dirt_engine PUBLIC dirt_ffi)
if(MSVC)
  target_compile_options(dirt_engine PUBLIC /W4 /permissive- /utf-8 /Zc:__cplusplus)
else()
  target_compile_options(dirt_engine PUBLIC -Wall -Wextra)
endif()

enable_testing()
add_executable(dirt_ffi_tests tests/ffi_tests.cpp)
target_link_libraries(dirt_ffi_tests PRIVATE dirt_engine)
add_test(NAME ffi COMMAND dirt_ffi_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data)

# Terrain: ground slumping (the browser's reference port; the flux versions), portable.
add_library(dirt_terrain STATIC src/terrain/slump_reference.cpp src/terrain/slump_flux.cpp src/core/jobs.cpp
  src/water/water_mirror.cpp src/water/water_init.cpp src/terrain/mapgen.cpp src/core/metrics.cpp)
target_include_directories(dirt_terrain PUBLIC src)
target_compile_features(dirt_terrain PUBLIC cxx_std_23)
# The reference port must round exactly as JavaScript does: no fused multiply-adds.
if(MSVC)
  target_compile_options(dirt_terrain PRIVATE /W4 /permissive- /utf-8 /fp:precise)
else()
  target_compile_options(dirt_terrain PRIVATE -Wall -Wextra -ffp-contract=off)
endif()
add_executable(dirt_slump_tests tests/slump_tests.cpp)
target_include_directories(dirt_slump_tests PRIVATE tests)
target_link_libraries(dirt_slump_tests PRIVATE dirt_terrain)
add_test(NAME slump COMMAND dirt_slump_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data)
add_executable(dirt_water_tests tests/water_tests.cpp)
target_include_directories(dirt_water_tests PRIVATE tests)
target_link_libraries(dirt_water_tests PRIVATE dirt_terrain)
add_test(NAME water COMMAND dirt_water_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data)
add_executable(dirt_terrain_tests tests/terrain_tests.cpp)
target_link_libraries(dirt_terrain_tests PRIVATE dirt_terrain)
if(MSVC)
  target_compile_options(dirt_terrain_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_terrain_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME terrain COMMAND dirt_terrain_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data)
add_executable(dirt_mapgen_tests tests/mapgen_tests.cpp)
target_link_libraries(dirt_mapgen_tests PRIVATE dirt_terrain)
if(MSVC)
  target_compile_options(dirt_mapgen_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_mapgen_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME mapgen COMMAND dirt_mapgen_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data)
# The starting water (river and lake) against the browser's WaterSim constructor.
add_executable(dirt_water_init_tests tests/water_init_tests.cpp)
target_link_libraries(dirt_water_init_tests PRIVATE dirt_terrain)
add_test(NAME water_init COMMAND dirt_water_init_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data)
# The ground's per-vertex colours against the browser's Terrain.colorFor (Phase 6).
add_executable(dirt_ground_colour_tests tests/ground_colour_tests.cpp)
target_link_libraries(dirt_ground_colour_tests PRIVATE dirt_terrain)
if(MSVC)
  target_compile_options(dirt_ground_colour_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_ground_colour_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME ground_colour COMMAND dirt_ground_colour_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data)
# The 3D view's CPU side: half floats, packed ground colours, camera, chunks (Phase 6).
add_executable(dirt_render_tests tests/render_tests.cpp)
target_link_libraries(dirt_render_tests PRIVATE dirt_terrain)
if(MSVC)
  target_compile_options(dirt_render_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_render_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME render COMMAND dirt_render_tests)
# Run measurements (frame-time summaries, process CPU and RAM).
add_executable(dirt_metrics_tests tests/metrics_tests.cpp)
target_link_libraries(dirt_metrics_tests PRIVATE dirt_terrain)
add_test(NAME metrics COMMAND dirt_metrics_tests)
# The ground's physics collider: native terrain -> Rapier through the FFI, against the browser.
add_executable(dirt_colliders_tests tests/colliders_tests.cpp)
target_link_libraries(dirt_colliders_tests PRIVATE dirt_engine dirt_terrain)
if(MSVC)
  target_compile_options(dirt_colliders_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_colliders_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME colliders COMMAND dirt_colliders_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data)

# Soil grains: the game side (granular) and the CPU solver on the job pool (dirt_core through the FFI).
add_library(dirt_sim STATIC src/sim/granular.cpp src/sim/thread_grains.cpp src/sim/grains_mirror.cpp src/sim/world.cpp)
target_link_libraries(dirt_sim PUBLIC dirt_engine dirt_terrain)
if(MSVC)
  target_compile_options(dirt_sim PRIVATE /fp:precise)
else()
  target_compile_options(dirt_sim PRIVATE -ffp-contract=off)
endif()
add_executable(dirt_grains_tests tests/grains_tests.cpp)
target_link_libraries(dirt_grains_tests PRIVATE dirt_sim)
if(MSVC)
  target_compile_options(dirt_grains_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_grains_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME grains COMMAND dirt_grains_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data)
# The GPU grain solver's C++ mirror against the browser's WebGPU solver (the Direct3D 12 run is in cmake/App.cmake).
add_executable(dirt_grains_mirror_tests tests/gpu_grains_tests.cpp)
target_link_libraries(dirt_grains_mirror_tests PRIVATE dirt_sim)
if(MSVC)
  target_compile_options(dirt_grains_mirror_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_grains_mirror_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME grains_mirror COMMAND dirt_grains_mirror_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data)

# The game loop (sim::World): terrain, Rapier, grains and slumping in the browser's order, against the browser.
add_executable(dirt_sim_world_tests tests/sim_world_tests.cpp)
target_link_libraries(dirt_sim_world_tests PRIVATE dirt_sim)
add_test(NAME sim_world COMMAND dirt_sim_world_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data)

# The application's diagnostic world (portable: no window or GPU), and its tests.
add_library(dirt_world STATIC src/app/diag_world.cpp)
target_link_libraries(dirt_world PUBLIC dirt_engine)
add_executable(dirt_world_tests tests/world_tests.cpp)
target_link_libraries(dirt_world_tests PRIVATE dirt_world)
add_test(NAME world COMMAND dirt_world_tests)

if(DIRT_BUILD_APP)
  include(cmake/App.cmake)
endif()
