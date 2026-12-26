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
project(dirt_native VERSION 0.7.0 LANGUAGES C CXX)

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
# The game's map: the highland lake above the river, held in its basin until a canal is cut (docs/NATIVE_MISSION.md).
add_executable(dirt_highland_tests tests/highland_tests.cpp)
target_link_libraries(dirt_highland_tests PRIVATE dirt_terrain)
add_test(NAME highland COMMAND dirt_highland_tests)
add_executable(dirt_lake_level_tests tests/lake_level_tests.cpp)
target_link_libraries(dirt_lake_level_tests PRIVATE dirt_terrain)
add_test(NAME lake_level COMMAND dirt_lake_level_tests)
# The map view's picture (src/app/map_image.hpp): plain CPU, so it builds on every platform.
add_executable(dirt_map_image_tests tests/map_image_tests.cpp)
target_include_directories(dirt_map_image_tests PRIVATE src)
target_link_libraries(dirt_map_image_tests PRIVATE dirt_terrain)
add_test(NAME map_image COMMAND dirt_map_image_tests)
# The game's connection to the multiplayer relay (src/net, docs/NATIVE_MULTIPLAYER.md): WinHTTP on Windows.
add_library(dirt_net STATIC src/net/link.cpp)
target_include_directories(dirt_net PUBLIC src)
target_compile_features(dirt_net PUBLIC cxx_std_23)
find_package(Threads REQUIRED)
target_link_libraries(dirt_net PUBLIC Threads::Threads)
if(WIN32)
  target_link_libraries(dirt_net PUBLIC winhttp)
endif()
add_executable(dirt_net_tests tests/net_tests.cpp)
target_link_libraries(dirt_net_tests PRIVATE dirt_net)
add_test(NAME net COMMAND dirt_net_tests ${CMAKE_CURRENT_SOURCE_DIR}/../relay)
add_executable(dirt_sync_tests tests/sync_tests.cpp)
target_include_directories(dirt_sync_tests PRIVATE src)
target_link_libraries(dirt_sync_tests PRIVATE dirt_terrain)
add_test(NAME sync COMMAND dirt_sync_tests)
set_tests_properties(net PROPERTIES SKIP_RETURN_CODE 77)
# The first mission's rules (src/app/mission.hpp): plain CPU, on every platform.
add_executable(dirt_mission_tests tests/mission_tests.cpp)
target_include_directories(dirt_mission_tests PRIVATE src)
target_link_libraries(dirt_mission_tests PRIVATE dirt_terrain)
add_test(NAME mission COMMAND dirt_mission_tests)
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
# Models: glTF model packs (cgltf), and the trees' placement (Phase 6.3).
FetchContent_Declare(cgltf GIT_REPOSITORY https://github.com/jkuhlmann/cgltf.git GIT_TAG v1.15 GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(cgltf)
add_library(dirt_models STATIC src/render/model_pack.cpp)
target_include_directories(dirt_models PUBLIC src ${cgltf_SOURCE_DIR})
target_compile_features(dirt_models PUBLIC cxx_std_23)
if(MSVC)
  target_compile_options(dirt_models PRIVATE /fp:precise)
else()
  target_compile_options(dirt_models PRIVATE -ffp-contract=off)
endif()
add_executable(dirt_forest_tests tests/forest_tests.cpp)
target_link_libraries(dirt_forest_tests PRIVATE dirt_terrain dirt_models)
if(MSVC)
  target_compile_options(dirt_forest_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_forest_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME forest COMMAND dirt_forest_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data ${CMAKE_CURRENT_SOURCE_DIR}/../public/models)
add_executable(dirt_js_pow_tests tests/js_pow_tests.cpp)
target_include_directories(dirt_js_pow_tests PRIVATE src)
if(MSVC)
  target_compile_options(dirt_js_pow_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_js_pow_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME js_pow COMMAND dirt_js_pow_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data)
add_executable(dirt_js_math_tests tests/js_math_tests.cpp)
target_include_directories(dirt_js_math_tests PRIVATE src)
if(MSVC)
  target_compile_options(dirt_js_math_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_js_math_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME js_math COMMAND dirt_js_math_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data)
add_executable(dirt_machines_tests tests/machines_tests.cpp)
target_link_libraries(dirt_machines_tests PRIVATE dirt_models dirt_terrain)
target_include_directories(dirt_machines_tests PRIVATE src)
if(MSVC)
  target_compile_options(dirt_machines_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_machines_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME machines COMMAND dirt_machines_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data ${CMAKE_CURRENT_SOURCE_DIR}/../public/models)
add_executable(dirt_rocks_tests tests/rocks_tests.cpp)
target_link_libraries(dirt_rocks_tests PRIVATE dirt_terrain dirt_models)
if(MSVC)
  target_compile_options(dirt_rocks_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_rocks_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME rocks COMMAND dirt_rocks_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data ${CMAKE_CURRENT_SOURCE_DIR}/../public/models)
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

# Sound: the recordings decoded (dr_mp3, pinned) and the browser's sound graph as a software mixer (no audio API).
FetchContent_Declare(dr_libs GIT_REPOSITORY https://github.com/mackron/dr_libs.git GIT_TAG dfbebc36e7a17a0f9511798c1bd77d96f0e74413
                      SOURCE_SUBDIR no-cmake)  # headers only: its own CMakeLists (tests) is not built
FetchContent_MakeAvailable(dr_libs)
add_library(dirt_audio STATIC src/audio/sound_bank.cpp src/audio/sound_system.cpp)
target_include_directories(dirt_audio PUBLIC src PRIVATE ${dr_libs_SOURCE_DIR})
target_compile_features(dirt_audio PUBLIC cxx_std_23)
add_executable(dirt_audio_tests tests/audio_tests.cpp)
target_link_libraries(dirt_audio_tests PRIVATE dirt_audio)
add_test(NAME audio COMMAND dirt_audio_tests ${CMAKE_CURRENT_SOURCE_DIR}/../public/sounds)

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
# The wheeled machines driven in the native loop, against the browser's own classes (driving_ref.f64).
# Three players through every machine: the drawing slots and the guest's poses hold (the crane's outriggers froze them).
add_executable(dirt_session_tests tests/session_tests.cpp)
target_include_directories(dirt_session_tests PRIVATE src)
target_link_libraries(dirt_session_tests PRIVATE dirt_sim dirt_models)
add_test(NAME session COMMAND dirt_session_tests ${CMAKE_CURRENT_SOURCE_DIR}/../public/models ${CMAKE_CURRENT_SOURCE_DIR}/assets/models)
# Saved games: the whole world saved, put back into a world just made, compared, and both going on.
add_executable(dirt_save_tests tests/save_tests.cpp)
target_include_directories(dirt_save_tests PRIVATE src)
target_link_libraries(dirt_save_tests PRIVATE dirt_sim dirt_models)
add_test(NAME save COMMAND dirt_save_tests ${CMAKE_CURRENT_SOURCE_DIR}/../public/models ${CMAKE_CURRENT_SOURCE_DIR}/assets/models)
add_executable(dirt_scene_tests tests/scene_tests.cpp)
target_include_directories(dirt_scene_tests PRIVATE src)
target_link_libraries(dirt_scene_tests PRIVATE dirt_sim dirt_models)
foreach(_part scene copies full)
  add_test(NAME multi_${_part} COMMAND dirt_scene_tests ${_part} ${CMAKE_CURRENT_SOURCE_DIR}/../public/models ${CMAKE_CURRENT_SOURCE_DIR}/assets/models)
endforeach()
# Rooms, played by a host and guests with the game's own session through the local relay.
add_executable(dirt_room_tests tests/room_tests.cpp src/app/net_session.cpp src/app/machine_info.cpp)
target_include_directories(dirt_room_tests PRIVATE src)
target_link_libraries(dirt_room_tests PRIVATE dirt_sim dirt_models dirt_net)
add_test(NAME multi_room COMMAND dirt_room_tests ${CMAKE_CURRENT_SOURCE_DIR}/../relay ${CMAKE_CURRENT_SOURCE_DIR}/../public/models ${CMAKE_CURRENT_SOURCE_DIR}/assets/models)
set_tests_properties(multi_room PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 600)
add_executable(dirt_driving_tests tests/driving_tests.cpp)
target_link_libraries(dirt_driving_tests PRIVATE dirt_sim dirt_models)
if(MSVC)
  target_compile_options(dirt_driving_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_driving_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME driving COMMAND dirt_driving_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data ${CMAKE_CURRENT_SOURCE_DIR}/../public/models)

# The excavator driven, digging and loading a truck in the native loop, against the browser's own (excavator_ref.f64).
add_executable(dirt_excavator_tests tests/excavator_tests.cpp)
target_link_libraries(dirt_excavator_tests PRIVATE dirt_sim dirt_models)
if(MSVC)
  target_compile_options(dirt_excavator_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_excavator_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME excavator COMMAND dirt_excavator_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data ${CMAKE_CURRENT_SOURCE_DIR}/../public/models)
# The boulders and rocks as bodies, pushed by a dozer and dug among by an excavator, against the browser's own (boulders_ref.f64).
add_executable(dirt_boulders_tests tests/boulders_tests.cpp)
target_link_libraries(dirt_boulders_tests PRIVATE dirt_sim dirt_models)
if(MSVC)
  target_compile_options(dirt_boulders_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_boulders_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME boulders COMMAND dirt_boulders_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data ${CMAKE_CURRENT_SOURCE_DIR}/../public/models)
# The trees as bodies, driven through, leant on, swung into, their logs broken, against the browser's own (trees_ref.f64).
add_executable(dirt_trees_tests tests/trees_tests.cpp)
target_link_libraries(dirt_trees_tests PRIVATE dirt_sim dirt_models)
if(MSVC)
  target_compile_options(dirt_trees_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_trees_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME trees COMMAND dirt_trees_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data ${CMAKE_CURRENT_SOURCE_DIR}/../public/models)
# The props as bodies (the yard, the farm, the fences, the power line, the bridge), shoved and broken by machines,
# against the browser's own (props_ref.f64).
add_executable(dirt_props_tests tests/props_tests.cpp)
target_link_libraries(dirt_props_tests PRIVATE dirt_sim dirt_models)
if(MSVC)
  target_compile_options(dirt_props_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_props_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME props COMMAND dirt_props_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data ${CMAKE_CURRENT_SOURCE_DIR}/../public/models)
# The dozers cutting, pushing heaps and a truck in the native loop, against the browser's own (dozer_ref.f64).
add_executable(dirt_dozer_tests tests/dozer_tests.cpp)
target_link_libraries(dirt_dozer_tests PRIVATE dirt_sim dirt_models)
if(MSVC)
  target_compile_options(dirt_dozer_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_dozer_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME dozer COMMAND dirt_dozer_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data ${CMAKE_CURRENT_SOURCE_DIR}/../public/models)

# The game's dozers making passes in a trench: the body must stay steady (no parity: the game's own tunings).
add_executable(dirt_dozer_ride_tests tests/dozer_ride_tests.cpp)
target_link_libraries(dirt_dozer_ride_tests PRIVATE dirt_sim dirt_models)
foreach(plan trench work pit)  # one test each, so they run side by side
  add_test(NAME dozer_ride_${plan} COMMAND dirt_dozer_ride_tests ${CMAKE_CURRENT_SOURCE_DIR}/../public/models --own ${CMAKE_CURRENT_SOURCE_DIR}/assets/models --plan ${plan})
endforeach()

# The chain trencher (the native game's own) digging a trench: its depth, the earth kept, the machine steady.
add_executable(dirt_trencher_tests tests/trencher_tests.cpp)
target_link_libraries(dirt_trencher_tests PRIVATE dirt_sim dirt_models)
add_test(NAME trencher COMMAND dirt_trencher_tests ${CMAKE_CURRENT_SOURCE_DIR}/assets/models ${CMAKE_CURRENT_SOURCE_DIR}/../public/models)

# The heavy excavator (the native game's own) digging, dumping and driving: its rig, its load, the earth kept, the machine steady.
add_executable(dirt_arm_tests tests/arm_tests.cpp)
target_link_libraries(dirt_arm_tests PRIVATE dirt_sim dirt_models)
add_test(NAME arms_ex22 COMMAND dirt_arm_tests ${CMAKE_CURRENT_SOURCE_DIR}/assets/models ${CMAKE_CURRENT_SOURCE_DIR}/../public/models --only excavator)
add_test(NAME arms_ex90 COMMAND dirt_arm_tests ${CMAKE_CURRENT_SOURCE_DIR}/assets/models ${CMAKE_CURRENT_SOURCE_DIR}/../public/models --only excavator90)
# Loose things left alone lie still.
add_executable(dirt_rest_tests tests/rest_tests.cpp)
target_link_libraries(dirt_rest_tests PRIVATE dirt_sim dirt_models)
add_test(NAME rest COMMAND dirt_rest_tests)
# How every machine of the game rides: driven, turned, let go, across a hillside, parked there.
add_executable(dirt_ride_tests tests/ride_tests.cpp)
target_link_libraries(dirt_ride_tests PRIVATE dirt_sim dirt_models)
foreach(part 0 1 2)
  add_test(NAME ride_${part} COMMAND dirt_ride_tests ${CMAKE_CURRENT_SOURCE_DIR}/assets/models ${CMAKE_CURRENT_SOURCE_DIR}/../public/models --part ${part}/3)
endforeach()
# How fast the heavy tracked machines go, and what the ground, slopes, water and the trencher's boom make of it.
add_executable(dirt_travel_tests tests/travel_tests.cpp)
target_link_libraries(dirt_travel_tests PRIVATE dirt_sim dirt_models)
foreach(machine walker trencher excavator90 breaker "rock handler")
  string(REPLACE " " "_" _name "${machine}")
  add_test(NAME travel_${_name} COMMAND dirt_travel_tests ${CMAKE_CURRENT_SOURCE_DIR}/assets/models ${CMAKE_CURRENT_SOURCE_DIR}/../public/models --machine ${machine})
endforeach()
# The walker over bad ground: heaps, slopes, boulders, trenches, drops, its arm out and loaded.
add_executable(dirt_walker_ground_tests tests/walker_ground_tests.cpp)
target_link_libraries(dirt_walker_ground_tests PRIVATE dirt_sim dirt_models)
foreach(part flat rough slope rocks trench ledge arm digs springs wild wild2 wild3 drive drive2)  # one test each, so they run side by side
  add_test(NAME walker_${part} COMMAND dirt_walker_ground_tests ${CMAKE_CURRENT_SOURCE_DIR}/assets/models ${CMAKE_CURRENT_SOURCE_DIR}/../public/models --only ${part})
endforeach()
# Hard rock: broken by the rock breaker, scooped up, carried and tipped; and the machines' way back to the hangar.
add_executable(dirt_rock_tests tests/rock_tests.cpp)
target_link_libraries(dirt_rock_tests PRIVATE dirt_sim dirt_models)
foreach(part breaker chisel chunks ridge scoop slew haul hangar grapple sorting)  # one test each, so they run side by side
  add_test(NAME rock_${part} COMMAND dirt_rock_tests ${CMAKE_CURRENT_SOURCE_DIR}/assets/models ${CMAKE_CURRENT_SOURCE_DIR}/../public/models --only ${part})
endforeach()
add_executable(dirt_excavator90_tests tests/excavator90_tests.cpp)
target_link_libraries(dirt_excavator90_tests PRIVATE dirt_sim dirt_models)
add_test(NAME excavator90 COMMAND dirt_excavator90_tests ${CMAKE_CURRENT_SOURCE_DIR}/assets/models ${CMAKE_CURRENT_SOURCE_DIR}/../public/models --highland)

# The heavy bulldozer (the native game's own) pushing and ripping: its rig, its load, the earth kept, the machine steady.
add_executable(dirt_dozer72_tests tests/dozer72_tests.cpp)
target_link_libraries(dirt_dozer72_tests PRIVATE dirt_sim dirt_models)
add_test(NAME dozer72 COMMAND dirt_dozer72_tests ${CMAKE_CURRENT_SOURCE_DIR}/assets/models ${CMAKE_CURRENT_SOURCE_DIR}/../public/models --highland)

# The wheel loader digging, loading and pushing a truck in the native loop, against the browser's own (loader_ref.f64).
add_executable(dirt_loader_tests tests/loader_tests.cpp)
target_link_libraries(dirt_loader_tests PRIVATE dirt_sim dirt_models)
if(MSVC)
  target_compile_options(dirt_loader_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_loader_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME loader COMMAND dirt_loader_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data ${CMAKE_CURRENT_SOURCE_DIR}/../public/models)

# The motor grader grading, ripping and pushing a truck in the native loop, against the browser's own (grader_ref.f64).
add_executable(dirt_grader_tests tests/grader_tests.cpp)
target_link_libraries(dirt_grader_tests PRIVATE dirt_sim dirt_models)
if(MSVC)
  target_compile_options(dirt_grader_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_grader_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME grader COMMAND dirt_grader_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data ${CMAKE_CURRENT_SOURCE_DIR}/../public/models)

# The backhoe loader digging with both ends on its stabilisers in the native loop, against the browser's own (backhoe_ref.f64).
add_executable(dirt_backhoe_tests tests/backhoe_tests.cpp)
target_link_libraries(dirt_backhoe_tests PRIVATE dirt_sim dirt_models)
if(MSVC)
  target_compile_options(dirt_backhoe_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_backhoe_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME backhoe COMMAND dirt_backhoe_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data ${CMAKE_CURRENT_SOURCE_DIR}/../public/models)

# The two wheeled cranes setting up, slewing, hoisting and lifting a car in the native loop, against the browser's own (crane_ref.f64).
add_executable(dirt_crane_tests tests/crane_tests.cpp)
target_link_libraries(dirt_crane_tests PRIVATE dirt_sim dirt_models)
if(MSVC)
  target_compile_options(dirt_crane_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_crane_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME crane COMMAND dirt_crane_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data ${CMAKE_CURRENT_SOURCE_DIR}/../public/models)

# The recovery crane lifting a car on both hooks in the native loop, against the browser's own (recovery_ref.f64).
add_executable(dirt_recovery_tests tests/recovery_tests.cpp)
target_link_libraries(dirt_recovery_tests PRIVATE dirt_sim dirt_models)
if(MSVC)
  target_compile_options(dirt_recovery_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_recovery_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME recovery COMMAND dirt_recovery_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data ${CMAKE_CURRENT_SOURCE_DIR}/../public/models)

# The transporter driving and folding its ramps in the native loop, against the browser's own (transporter_ref.f64).
add_executable(dirt_transporter_tests tests/transporter_tests.cpp)
target_link_libraries(dirt_transporter_tests PRIVATE dirt_sim dirt_models)
if(MSVC)
  target_compile_options(dirt_transporter_tests PRIVATE /fp:precise)
else()
  target_compile_options(dirt_transporter_tests PRIVATE -ffp-contract=off)
endif()
add_test(NAME transporter COMMAND dirt_transporter_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data ${CMAKE_CURRENT_SOURCE_DIR}/../public/models)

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

# What the game needs of a graphics card, and what it says when one falls short (src/gpu/requirements.hpp).
add_executable(dirt_gpu_requirements_tests tests/gpu_requirements_tests.cpp)
target_include_directories(dirt_gpu_requirements_tests PRIVATE src)
add_test(NAME gpu_requirements COMMAND dirt_gpu_requirements_tests)
add_executable(dirt_quality_tests tests/quality_tests.cpp)
target_include_directories(dirt_quality_tests PRIVATE src)
add_test(NAME quality COMMAND dirt_quality_tests)
# The loading screen's progress (app/loading.hpp).
find_package(Threads REQUIRED)
add_executable(dirt_loading_tests tests/loading_tests.cpp)
target_include_directories(dirt_loading_tests PRIVATE src)
target_link_libraries(dirt_loading_tests PRIVATE Threads::Threads)
add_test(NAME loading COMMAND dirt_loading_tests)

# The benchmark's scenarios (src/app/bench.hpp, the browser's bench.ts) played headless at a tenth of their length.
add_executable(dirt_bench_tests tests/bench_tests.cpp)
target_link_libraries(dirt_bench_tests PRIVATE dirt_sim dirt_models)
add_test(NAME bench_scenarios COMMAND dirt_bench_tests ${CMAKE_CURRENT_SOURCE_DIR}/../public/models 0.1)

# The correctness suite (docs/NATIVE_PHASE7.md), by label: `ctest -L <label>`. A test may carry several.
#   parity      the browser's own results, recorded from its code, matched bit for bit or to a stated tolerance
#   invariants  physics that must hold whatever the reference says: volume kept, angles of repose, no grain
#               lost or made twice, no directional bias, the same result on any thread count
#   gpu         Direct3D 12 (WARP in CI; `--hardware` on a real GPU, check_this_pc.bat in the download)
#   unit        the engine's own pieces (renderer helpers, measurements, audio, the diagnostic world)
#   app         the game itself, run headless for a few hundred frames
#   bench       timings (meaningful only on real hardware)
set(_dirt_labels
  "ffi:parity" "slump:parity|invariants" "water:parity|invariants" "terrain:parity" "mapgen:parity" "highland:invariants" "lake_level:invariants" "map_image:unit" "mission:unit" "net:unit" "sync:unit" "session:invariants" "multi_scene:invariants" "multi_copies:invariants" "multi_full:invariants" "multi_room:invariants" "save:invariants"
  "water_init:parity" "ground_colour:parity" "forest:parity" "js_pow:parity" "js_math:parity" "machines:parity"
  "rocks:parity" "render:unit" "metrics:unit" "colliders:parity" "audio:unit" "grains:parity|invariants"
  "grains_mirror:parity|invariants" "driving:parity" "excavator:parity" "boulders:parity" "trees:parity" "props:parity"
  "travel_walker:invariants" "travel_trencher:invariants" "travel_excavator90:invariants" "travel_breaker:invariants" "travel_rock_handler:invariants" "walker_flat:invariants" "walker_rough:invariants" "walker_slope:invariants" "walker_rocks:invariants" "walker_trench:invariants" "walker_ledge:invariants" "walker_arm:invariants" "walker_digs:invariants" "walker_springs:invariants" "walker_wild:invariants" "walker_wild2:invariants" "walker_wild3:invariants" "walker_drive:invariants" "walker_drive2:invariants" "dozer:parity" "dozer_ride_trench:invariants" "dozer_ride_work:invariants" "dozer_ride_pit:invariants" "trencher:invariants" "excavator90:invariants" "arms_ex22:invariants" "arms_ex90:invariants" "rock_breaker:invariants" "rock_ridge:invariants" "rock_scoop:invariants" "rock_haul:invariants" "rock_hangar:invariants" "rock_grapple:invariants" "rock_sorting:invariants" "dozer72:invariants" "loader:parity|invariants" "grader:parity" "backhoe:parity" "crane:parity"
  "recovery:parity" "transporter:parity" "sim_world:parity|invariants" "world:unit" "bench_scenarios:bench|unit" "gpu_requirements:unit" "quality:unit" "loading:unit"
  "gpu:gpu|unit" "gpu_slump:gpu|invariants" "gpu_water:gpu|parity|invariants" "gpu_grains:gpu|parity|invariants"
  "gpu_world:gpu|invariants" "water_bench:bench|gpu" "slump_bench:bench|gpu" "app_smoke:app" "app_smoke_machines:app"
  "app_smoke_drive:app" "app_smoke_trencher:app" "app_smoke_excavator90:app" "app_smoke_breaker:app" "app_smoke_handler:app" "app_smoke_sorting:app" "app_smoke_walker:app" "app_smoke_dozer72:app" "app_smoke_garage:app" "app_smoke_room:app" "app_smoke_ui_scale:app" "app_smoke_fullscreen:app" "app_smoke_low:app|gpu" "app_smoke_lake:app|gpu" "app_smoke_fall:app" "app_smoke_ridge:app" "app_smoke_cliffs:app" "app_smoke_map:app" "app_smoke_save:app" "app_smoke_mission:app" "app_smoke_net:app|net" "app_smoke_diag:app" "app_bench:app|bench")
foreach(_entry IN LISTS _dirt_labels)
  string(REPLACE ":" ";" _parts "${_entry}")
  list(GET _parts 0 _name)
  list(GET _parts 1 _labels)
  string(REPLACE "|" ";" _labels "${_labels}")
  if(TEST ${_name})
    set_tests_properties(${_name} PROPERTIES LABELS "${_labels}")
  endif()
endforeach()
