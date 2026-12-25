# The Windows application and GPU tests: SDL3 (window, input), Direct3D 12 (src/gpu), HLSL compiled
# by DXC at build time, Dear ImGui (overlay) and Tracy (profiling, on demand).
if(NOT WIN32)
  message(FATAL_ERROR "DIRT_BUILD_APP needs Windows (Direct3D 12)")
endif()

# ---- SDL3, static
set(SDL_SHARED OFF CACHE BOOL "" FORCE)
set(SDL_STATIC ON CACHE BOOL "" FORCE)
set(SDL_TEST_LIBRARY OFF CACHE BOOL "" FORCE)
set(SDL_TESTS OFF CACHE BOOL "" FORCE)
set(SDL_EXAMPLES OFF CACHE BOOL "" FORCE)
FetchContent_Declare(SDL3 GIT_REPOSITORY https://github.com/libsdl-org/SDL.git GIT_TAG release-3.4.22 GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(SDL3)

# ---- Dear ImGui (core, SDL3 platform backend, Direct3D 12 renderer backend)
FetchContent_Declare(imgui GIT_REPOSITORY https://github.com/ocornut/imgui.git GIT_TAG v1.93.1 GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(imgui)
add_library(dirt_imgui STATIC
  ${imgui_SOURCE_DIR}/imgui.cpp ${imgui_SOURCE_DIR}/imgui_draw.cpp ${imgui_SOURCE_DIR}/imgui_tables.cpp
  ${imgui_SOURCE_DIR}/imgui_widgets.cpp ${imgui_SOURCE_DIR}/imgui_demo.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_sdl3.cpp ${imgui_SOURCE_DIR}/backends/imgui_impl_dx12.cpp)
target_include_directories(dirt_imgui PUBLIC ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends)
target_link_libraries(dirt_imgui PUBLIC SDL3::SDL3-static d3d12 dxgi)

# ---- Tracy client: compiled in, but costs nothing until a viewer connects (on demand)
set(TRACY_ENABLE ${DIRT_TRACY} CACHE BOOL "" FORCE)
set(TRACY_ON_DEMAND ON CACHE BOOL "" FORCE)
FetchContent_Declare(tracy GIT_REPOSITORY https://github.com/wolfpld/tracy.git GIT_TAG v0.15.0 GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(tracy)

# ---- HLSL -> DXIL with DXC from the Windows SDK (signed by the SDK's dxil.dll), embedded as headers
set(_kits "$ENV{WindowsSdkDir}")
if(NOT _kits)
  set(_kits "C:/Program Files (x86)/Windows Kits/10")
endif()
file(GLOB _dxc_dirs LIST_DIRECTORIES true "${_kits}/bin/10.*")
list(SORT _dxc_dirs COMPARE NATURAL ORDER DESCENDING)
set(_hints "")
foreach(d IN LISTS _dxc_dirs)
  list(APPEND _hints "${d}/x64")
endforeach()
find_program(DIRT_DXC dxc HINTS ${_hints} REQUIRED)
message(STATUS "DXC: ${DIRT_DXC}")

set(DIRT_SHADER_OUT ${CMAKE_CURRENT_BINARY_DIR}/shaders)
file(MAKE_DIRECTORY ${DIRT_SHADER_OUT})
set(DIRT_SHADER_HEADERS "")
# dirt_shader(<file.hlsl> <entry> <profile> <C name>)
# Extra dxc options may follow the name (e.g. -Gis).
function(dirt_shader file entry profile name)
  set(src ${CMAKE_CURRENT_SOURCE_DIR}/shaders/${file})
  set(out ${DIRT_SHADER_OUT}/${name}.h)
  add_custom_command(OUTPUT ${out}
    COMMAND ${DIRT_DXC} -nologo -T ${profile} -E ${entry} -HV 2021 -O3 -WX -Zpr -Qstrip_debug -Qstrip_reflect
            ${ARGN} -Fh ${out} -Vn ${name} ${src}
    DEPENDS ${src} ${CMAKE_CURRENT_SOURCE_DIR}/shaders/common.hlsli
    COMMENT "HLSL ${file}:${entry} (${profile})" VERBATIM)
  set(DIRT_SHADER_HEADERS ${DIRT_SHADER_HEADERS} ${out} PARENT_SCOPE)
endfunction()
dirt_shader(diagnostic.hlsl main cs_6_0 g_diagnostic_cs)
dirt_shader(diagnostic.hlsl grains_main cs_6_0 g_diagnostic_grains_cs)
foreach(e sky ground water grains trees rocks machines prints)
  dirt_shader(scene.hlsl ${e}_vs vs_6_0 g_scene_${e}_vs)
  dirt_shader(scene.hlsl ${e}_ps ps_6_0 g_scene_${e}_ps)
endforeach()
dirt_shader(scene.hlsl far_vs vs_6_0 g_scene_far_vs)
dirt_shader(scene.hlsl fall_ps ps_6_0 g_scene_fall_ps)
dirt_shader(composite.hlsl main cs_6_0 g_composite_cs)
foreach(e ao glow fxaa)
  dirt_shader(post.hlsl ${e}_cs cs_6_0 g_post_${e}_cs)
endforeach()
dirt_shader(blit.hlsl vs_main vs_6_0 g_blit_vs)
dirt_shader(blit.hlsl ps_main ps_6_0 g_blit_ps)
dirt_shader(fill_test.hlsl main cs_6_0 g_fill_test_cs)
foreach(e build_list write_args sends gather commit)
  dirt_shader(slump.hlsl ${e} cs_6_0 g_slump_${e}_cs)
endforeach()
foreach(e init bed flux depth flux_inplace depth_inplace summary wet build args flux_tiles depth_tiles summary_tiles)
  dirt_shader(water.hlsl ${e}_main cs_6_0 g_water_${e}_cs -Gis)
endforeach()
foreach(e edits clear_counts predict scan scatter contacts boundary finish)
  dirt_shader(grains.hlsl ${e} cs_6_0 g_grains_${e}_cs -Gis)
endforeach()
add_custom_target(dirt_shaders DEPENDS ${DIRT_SHADER_HEADERS})

# ---- GPU layer (Direct3D 12)
add_library(dirt_gpu STATIC src/gpu/d3d12.cpp src/gpu/pipelines.cpp src/gpu/slump_gpu.cpp src/gpu/water_gpu.cpp src/gpu/grains_gpu.cpp)
add_dependencies(dirt_gpu dirt_shaders)
target_include_directories(dirt_gpu PUBLIC src ${DIRT_SHADER_OUT})
target_compile_definitions(dirt_gpu PUBLIC WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE)
target_compile_definitions(dirt_gpu PUBLIC DIRT_HAS_TRACY)
target_link_libraries(dirt_gpu PUBLIC dirt_terrain d3d12 dxgi dxguid Tracy::TracyClient)
if(MSVC)
  target_compile_options(dirt_gpu PUBLIC /W4 /permissive- /utf-8 /Zc:__cplusplus)
endif()

# The game loop's GPU half (sim::World with the ground mirror and the GPU water).
add_library(dirt_gpu_world STATIC src/gpu/world_gpu.cpp)
target_link_libraries(dirt_gpu_world PUBLIC dirt_gpu dirt_sim)

# ---- The application
target_compile_definitions(dirt_world PUBLIC DIRT_HAS_TRACY)
target_link_libraries(dirt_world PUBLIC Tracy::TracyClient)
# The icon and version resource (installer/dirt_native.rc.in).
set(DIRT_ICON ${CMAKE_CURRENT_SOURCE_DIR}/../desktop/build/icon.ico)
configure_file(installer/dirt_native.rc.in ${CMAKE_CURRENT_BINARY_DIR}/dirt_native.rc @ONLY)
add_executable(dirt_native WIN32 src/app/main.cpp src/app/app.cpp src/app/hud.cpp src/app/machine_info.cpp src/app/screens.cpp src/app/splash.cpp src/app/image_file.cpp src/app/game_sound.cpp src/app/options.cpp src/app/gpu_usage.cpp src/app/renderer.cpp src/app/map_view.cpp src/app/mission_ui.cpp src/app/net_session.cpp
  ${CMAKE_CURRENT_BINARY_DIR}/dirt_native.rc)
target_link_libraries(dirt_native PRIVATE dirt_world dirt_gpu_world dirt_models dirt_audio dirt_imgui dirt_net SDL3::SDL3-static Tracy::TracyClient pdh ole32 windowscodecs)
# The model packs and machine models the 3D view draws (and their credits), beside the program: models/.
set(DIRT_MODEL_FILES vegetation.glb rocks.glb excavator.glb loader.glb grader.glb truck.glb truck2.glb car.glb wagon.glb crane.glb
    crane2.glb backhoe.glb dozer.glb crawler.glb recovery.glb transporter.glb CREDITS.txt)
list(TRANSFORM DIRT_MODEL_FILES PREPEND ${CMAKE_CURRENT_SOURCE_DIR}/../public/models/)
# The native game's own machines (made in art/trencher, art/HeavyExcavator_90T, art/HeavyBulldozer and
# art/HydraulicBreakerExcavator, art/HeavyRockHandler50T, art/Walker_MkII).
list(APPEND DIRT_MODEL_FILES ${CMAKE_CURRENT_SOURCE_DIR}/assets/models/trencher.glb ${CMAKE_CURRENT_SOURCE_DIR}/assets/models/excavator90.glb
     ${CMAKE_CURRENT_SOURCE_DIR}/assets/models/dozer72.glb ${CMAKE_CURRENT_SOURCE_DIR}/assets/models/breaker.glb
     ${CMAKE_CURRENT_SOURCE_DIR}/assets/models/rockhandler.glb ${CMAKE_CURRENT_SOURCE_DIR}/assets/models/walker2.glb)
add_custom_command(TARGET dirt_native POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E make_directory $<TARGET_FILE_DIR:dirt_native>/models
  COMMAND ${CMAKE_COMMAND} -E copy_if_different ${DIRT_MODEL_FILES} $<TARGET_FILE_DIR:dirt_native>/models)
# The loading screen's artwork, beside the program: splash/.
file(GLOB DIRT_SPLASH_FILES ${CMAKE_CURRENT_SOURCE_DIR}/assets/splash/*)
add_custom_command(TARGET dirt_native POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E make_directory $<TARGET_FILE_DIR:dirt_native>/splash
  COMMAND ${CMAKE_COMMAND} -E copy_if_different ${DIRT_SPLASH_FILES} $<TARGET_FILE_DIR:dirt_native>/splash)
# The sound recordings (and their credits), beside the program: sounds/.
file(GLOB DIRT_SOUND_FILES ${CMAKE_CURRENT_SOURCE_DIR}/../public/sounds/*.mp3)
list(APPEND DIRT_SOUND_FILES ${CMAKE_CURRENT_SOURCE_DIR}/../public/sounds/sounds.json ${CMAKE_CURRENT_SOURCE_DIR}/../public/sounds/CREDITS.txt)
add_custom_command(TARGET dirt_native POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E make_directory $<TARGET_FILE_DIR:dirt_native>/sounds
  COMMAND ${CMAKE_COMMAND} -E copy_if_different ${DIRT_SOUND_FILES} $<TARGET_FILE_DIR:dirt_native>/sounds)
set_target_properties(dirt_native PROPERTIES VS_DEBUGGER_WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})

# ---- GPU tests: on WARP, the software GPU (CI), or on this PC's graphics card (DIRT_TEST_HARDWARE, tools/build_on_pc.ps1)
option(DIRT_TEST_HARDWARE "Run the GPU tests and the app's smoke runs on the graphics card, not on WARP" OFF)
if(DIRT_TEST_HARDWARE)
  set(DIRT_TEST_GPU --hardware)  # the GPU tests, relay/duo.js
  set(DIRT_APP_GPU "")           # the app and the benchmarks: the card they pick by themselves
else()
  set(DIRT_TEST_GPU --warp)
  set(DIRT_APP_GPU --warp)
endif()
add_executable(dirt_gpu_tests tests/gpu_tests.cpp)
target_link_libraries(dirt_gpu_tests PRIVATE dirt_gpu)
add_test(NAME gpu COMMAND dirt_gpu_tests ${DIRT_TEST_GPU})
add_executable(dirt_gpu_slump_tests tests/gpu_slump_tests.cpp)
target_include_directories(dirt_gpu_slump_tests PRIVATE tests)
target_link_libraries(dirt_gpu_slump_tests PRIVATE dirt_gpu)
add_test(NAME gpu_slump COMMAND dirt_gpu_slump_tests ${DIRT_TEST_GPU})
add_executable(dirt_gpu_water_tests tests/gpu_water_tests.cpp)
target_include_directories(dirt_gpu_water_tests PRIVATE tests)
target_link_libraries(dirt_gpu_water_tests PRIVATE dirt_gpu)
add_test(NAME gpu_water COMMAND dirt_gpu_water_tests ${DIRT_TEST_GPU} ${CMAKE_CURRENT_SOURCE_DIR}/tests/data)
add_executable(dirt_gpu_grains_tests tests/gpu_grains_tests.cpp)
target_compile_definitions(dirt_gpu_grains_tests PRIVATE DIRT_GPU_GRAINS)
target_compile_options(dirt_gpu_grains_tests PRIVATE /fp:precise)
target_link_libraries(dirt_gpu_grains_tests PRIVATE dirt_gpu dirt_sim)
add_test(NAME gpu_grains COMMAND dirt_gpu_grains_tests ${DIRT_TEST_GPU} ${CMAKE_CURRENT_SOURCE_DIR}/tests/data)
# The game loop with its GPU half: sim::World with GPU grains, the ground mirror and the GPU water.
add_executable(dirt_gpu_world_tests tests/gpu_world_tests.cpp)
target_link_libraries(dirt_gpu_world_tests PRIVATE dirt_gpu_world)
add_test(NAME gpu_world COMMAND dirt_gpu_world_tests ${DIRT_TEST_GPU} ${CMAKE_CURRENT_SOURCE_DIR}/tests/data)
# The slumping benchmark (CPU reference, flux 1 thread / all threads, GPU). CI runs it once on WARP
# to see that it works; its numbers only mean something on real hardware.
add_executable(dirt_slump_bench tools/slump_bench.cpp)
target_include_directories(dirt_slump_bench PRIVATE tests)
target_link_libraries(dirt_slump_bench PRIVATE dirt_gpu)
add_executable(dirt_water_bench tools/water_bench.cpp)
target_include_directories(dirt_water_bench PRIVATE tests)
target_link_libraries(dirt_water_bench PRIVATE dirt_gpu)
add_test(NAME water_bench COMMAND dirt_water_bench ${DIRT_APP_GPU} --ticks 30 --json ${CMAKE_CURRENT_BINARY_DIR}/water_bench.json)
add_test(NAME slump_bench COMMAND dirt_slump_bench ${DIRT_APP_GPU} --repeat 1 --json ${CMAKE_CURRENT_BINARY_DIR}/slump_bench.json)
# The application, headless-ish: a few hundred frames on WARP, writing a JSON report (the game's world by
# default; the Phase 2 scene with --diag).
add_test(NAME app_smoke COMMAND dirt_native --smoke 300 ${DIRT_APP_GPU} --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_report.json
  --trace ${CMAKE_CURRENT_BINARY_DIR}/smoke_trace.csv)
# The hangar's apron with the machines in their line, from farther away: the machines drawn, cast shadows, show up in the picture.
add_test(NAME app_smoke_machines COMMAND dirt_native --smoke 120 ${DIRT_APP_GPU} --look 56 26 --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_machines.json)
# Phase 6.5b/c: the active machine (the excavator, as in the browser) drives itself (--drive), the camera on it;
# it must get somewhere, the others stay put.
add_test(NAME app_smoke_drive COMMAND dirt_native --smoke 300 ${DIRT_APP_GPU} --drive --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_drive.json)
# The chain trencher digging by itself: the boom down, then backing away from it, the trench in the picture.
add_test(NAME app_smoke_trencher COMMAND dirt_native --smoke 600 ${DIRT_APP_GPU} --size 800 450 --drive --machine trencher --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_trencher.json)
# The heavy excavator filling its bucket by itself, lifted out full in the picture.
add_test(NAME app_smoke_excavator90 COMMAND dirt_native --smoke 660 ${DIRT_APP_GPU} --size 800 450 --drive --machine excavator90 --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_excavator90.json)
# The rock breaker at work on bare rock by itself, the broken pieces in the picture.
add_test(NAME app_smoke_breaker COMMAND dirt_native --smoke 420 ${DIRT_APP_GPU} --size 800 450 --drive --machine breaker --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_breaker.json)
# The rock handler taking a boulder with its rock grapple, and rubble with its sorting grapple, lifted in the picture.
add_test(NAME app_smoke_handler COMMAND dirt_native --smoke 620 ${DIRT_APP_GPU} --size 800 450 --drive --machine "rock handler" --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_handler.json)
add_test(NAME app_smoke_sorting COMMAND dirt_native --smoke 620 ${DIRT_APP_GPU} --size 800 450 --drive --machine "rock handler" --sorting --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_sorting.json)
# The Walker Mk II over heaps by itself, its four track modules each at its own height in the picture.
add_test(NAME app_smoke_walker COMMAND dirt_native --smoke 330 ${DIRT_APP_GPU} --size 800 450 --drive --machine walker --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_walker.json)
# The heavy bulldozer ripping by itself, then pushing what it broke loose, its blade full in the picture.
add_test(NAME app_smoke_dozer72 COMMAND dirt_native --smoke 660 ${DIRT_APP_GPU} --size 800 450 --drive --machine "dozer BZ-72" --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_dozer72.json)
# Phase 6.8b: a normal start: the machines' pictures taken behind the loading screen, then the garage.
add_test(NAME app_smoke_garage COMMAND dirt_native --smoke 120 ${DIRT_APP_GPU} --garage --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_garage.json)
# CREATE A ROOM (docs/NATIVE_MULTIPLAYER.md): its vehicles with their pictures, some left out and some several times.
add_test(NAME app_smoke_room COMMAND dirt_native --smoke 60 ${DIRT_APP_GPU} --garage --room --fleet "excavator=2,loader,dozer BZ-72=3,truck=2,hauler,car,breaker,rock handler,walker=2" --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_room.json)
# INTERFACE SIZE: the garage laid out at 150% (as on a 1440p screen at AUTO), drawn up to the window.
add_test(NAME app_smoke_ui_scale COMMAND dirt_native --smoke 120 ${DIRT_APP_GPU} --garage --ui-scale 1.5 --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_ui_scale.json)
# FULL SCREEN: the window over the whole desktop, drawn at its size.
add_test(NAME app_smoke_fullscreen COMMAND dirt_native --smoke 90 ${DIRT_APP_GPU} --garage --fullscreen --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_fullscreen.json)
# Phase 7.3b: the same at GRAPHICS LOW: the scene drawn at 80% and filtered up, a 1024 shadow map, no outlines,
# fewer tufts, shorter shadow distances; the capture checks must still see every kind of thing.
add_test(NAME app_smoke_low COMMAND dirt_native --smoke 120 ${DIRT_APP_GPU} --look 56 26 --graphics low --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_low.json)
# The first mission (docs/NATIVE_MISSION.md, M3): its briefing over the game.
add_test(NAME app_smoke_mission COMMAND dirt_native --smoke 120 ${DIRT_APP_GPU} --mission --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_mission.json)
# Multiplayer (docs/NATIVE_MULTIPLAYER.md): a host and a guest on this machine through the local relay; the guest's
# game takes the host's machines and ground, and its machine drives on the host.
find_program(DIRT_NODE node)
if(DIRT_NODE)
  add_test(NAME app_smoke_net COMMAND ${DIRT_NODE} ${CMAKE_CURRENT_SOURCE_DIR}/../relay/duo.js $<TARGET_FILE:dirt_native> ${CMAKE_CURRENT_BINARY_DIR} ${DIRT_TEST_GPU})
  set_tests_properties(app_smoke_net PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 1500 RUN_SERIAL TRUE)  # two games already share the machine
endif()
# Saved games (docs/NATIVE_SAVES.md): the excavator drives off, the game is saved, taken down and loaded in the same
# process, as LOAD GAME does; the report and the picture are the loaded game's.
add_test(NAME app_smoke_save COMMAND dirt_native --smoke 300 ${DIRT_APP_GPU} --size 800 450 --drive --save-load ${CMAKE_CURRENT_BINARY_DIR}/smoke_save.dirtsave
  --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_save.json)
# The map view (docs/NATIVE_MISSION.md, M2): the full map open over the game, with the machines on it.
add_test(NAME app_smoke_map COMMAND dirt_native --smoke 120 ${DIRT_APP_GPU} --map --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_map.json)
# The highland lake (docs/NATIVE_MISSION.md) from afar: its water held up in the basin, the ridge and the slope to
# the river, drawn.
add_test(NAME app_smoke_fall COMMAND dirt_native --smoke 150 ${DIRT_APP_GPU} --look -185 -207 --look-dist 38 --look-from 8 14 --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_fall.json)
# The ridge of rock across the canal's way, some of the trees by it felled and half faded out.
add_test(NAME app_smoke_ridge COMMAND dirt_native --smoke 150 ${DIRT_APP_GPU} --look -104 -100 --look-dist 34 --look-from 20 26 --fell 26 --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_ridge.json)
add_test(NAME app_smoke_cliffs COMMAND dirt_native --smoke 150 ${DIRT_APP_GPU} --look -190 -225 --look-dist 120 --look-from 35 16 --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_cliffs.json)
add_test(NAME app_smoke_lake COMMAND dirt_native --smoke 150 ${DIRT_APP_GPU} --look -150 -95 --look-dist 140 --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_lake.json)
# Phase 7.2: the benchmark's nine scenarios, shortened (their scripts run and the report is written; WARP timings
# mean nothing).
add_test(NAME app_bench COMMAND dirt_native --bench all --bench-scale 0.03 ${DIRT_APP_GPU} --size 640 360
  --bench-out ${CMAKE_CURRENT_BINARY_DIR}/bench_native_ci.json)
add_test(NAME app_smoke_diag COMMAND dirt_native --diag --smoke 300 ${DIRT_APP_GPU} --report ${CMAKE_CURRENT_BINARY_DIR}/smoke_report_diag.json)
