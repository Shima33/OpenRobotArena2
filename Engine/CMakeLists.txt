cmake_minimum_required(VERSION 3.24)
project(ra2_engine LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
# Static CRT so the exe runs on machines without the Visual C++ redistributable.
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded")

# Core library: file formats + scene assembly. No graphics/physics dependencies.
add_library(ra2core STATIC
    src/formats/gmf.cpp
    src/formats/bot.cpp
    src/formats/cfz.cpp
    src/formats/cfz_sinfl.c
    src/formats/gib.cpp
    src/game/ai_data.cpp
    src/game/chassis_builder.cpp
    src/game/combat.cpp
    src/game/component_placer.cpp
    src/game/input_router.cpp
    src/game/paint_shop.cpp
    src/game/team_hq.cpp
    src/game/wiring_editor.cpp
    src/scene/bot_assembly.cpp)

add_library(ra2py STATIC
    third_party/pocketpy/pocketpy.c)
target_include_directories(ra2py PUBLIC third_party/pocketpy)
target_compile_definitions(ra2py PUBLIC PK_ENABLE_OS=0)
set_target_properties(ra2py PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON)
if(MSVC)
    target_compile_options(ra2py PRIVATE /W0 /utf-8 /Zi /experimental:c11atomics $<$<NOT:$<CONFIG:Debug>>:/Gy /Gw>)
endif()
target_include_directories(ra2core PUBLIC src)
if(MSVC)
    target_compile_options(ra2core PRIVATE /W3 /utf-8 /Zi $<$<NOT:$<CONFIG:Debug>>:/Gy /Gw>)
endif()

# Headless loader check: ra2_inspect <bot> [assets-root]
add_executable(ra2_inspect apps/inspect/main.cpp)
target_link_libraries(ra2_inspect PRIVATE ra2core)
if(MSVC)
    target_compile_options(ra2_inspect PRIVATE $<$<NOT:$<CONFIG:Debug>>:/Gy /Gw>)
    target_link_options(ra2_inspect PRIVATE $<$<NOT:$<CONFIG:Debug>>:/OPT:REF /OPT:ICF>)
endif()

# Viewer (raylib): orbits a camera around an assembled .bot.
include(FetchContent)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
FetchContent_Declare(raylib
    URL https://github.com/raysan5/raylib/archive/refs/tags/5.5.zip)
FetchContent_MakeAvailable(raylib)
target_include_directories(ra2core PRIVATE "${raylib_SOURCE_DIR}/src/external")

# Physics: Jolt (pinned). Simulation lives in ra2sim; apps only see sim/physics_world.hpp.
set(TARGET_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(TARGET_HELLO_WORLD OFF CACHE BOOL "" FORCE)
set(TARGET_PERFORMANCE_TEST OFF CACHE BOOL "" FORCE)
set(TARGET_SAMPLES OFF CACHE BOOL "" FORCE)
set(TARGET_VIEWER OFF CACHE BOOL "" FORCE)
set(ENABLE_ALL_WARNINGS OFF CACHE BOOL "" FORCE)  # Jolt's /Wall /WX trips on newer Windows SDK headers
set(USE_STATIC_MSVC_RUNTIME_LIBRARY ON CACHE BOOL "" FORCE)
set(FLOATING_POINT_EXCEPTIONS_ENABLED OFF CACHE BOOL "" FORCE)
# Keep x86/x64 ISA at baseline SSE2 so builds run on Windows 7 SP1+ and Core 2 / Nehalem / Sandy Bridge / Ivy Bridge CPUs.
set(USE_SSE4_1 OFF CACHE BOOL "" FORCE)
set(USE_SSE4_2 OFF CACHE BOOL "" FORCE)
set(USE_AVX OFF CACHE BOOL "" FORCE)
set(USE_AVX2 OFF CACHE BOOL "" FORCE)
set(USE_AVX512 OFF CACHE BOOL "" FORCE)
set(USE_LZCNT OFF CACHE BOOL "" FORCE)
set(USE_TZCNT OFF CACHE BOOL "" FORCE)
set(USE_F16C OFF CACHE BOOL "" FORCE)
set(USE_FMADD OFF CACHE BOOL "" FORCE)
FetchContent_Declare(JoltPhysics
    URL https://github.com/jrouwe/JoltPhysics/archive/refs/tags/v5.3.0.zip
    SOURCE_SUBDIR Build)
FetchContent_MakeAvailable(JoltPhysics)

add_library(ra2sim STATIC src/sim/physics_world.cpp)
target_include_directories(ra2sim PUBLIC src)
target_link_libraries(ra2sim PUBLIC Jolt)
if(MSVC)
    target_compile_options(ra2sim PRIVATE /utf-8 /Zi $<$<NOT:$<CONFIG:Debug>>:/Gy /Gw>)
endif()

add_executable(ra2_jolt_smoke
    simtest/jolt_smoke.cpp
    simtest/tests/test_physics.cpp
    simtest/tests/test_combat.cpp
    simtest/tests/test_ai_nav.cpp
    simtest/tests/test_audio_cfg.cpp
    simtest/tests/test_arenas.cpp
    simtest/tests/test_input.cpp
    simtest/tests/test_workshop.cpp
    src/game/arena_script.cpp)
target_include_directories(ra2_jolt_smoke PRIVATE src simtest)
target_link_libraries(ra2_jolt_smoke PRIVATE ra2core ra2sim ra2py)
if(MSVC)
    target_compile_options(ra2_jolt_smoke PRIVATE /utf-8 /Zi $<$<NOT:$<CONFIG:Debug>>:/Gy /Gw>)
    target_link_options(ra2_jolt_smoke PRIVATE $<$<NOT:$<CONFIG:Debug>>:/OPT:REF /OPT:ICF>)
endif()

add_executable(ra2_viewer apps/viewer/main.cpp)
target_link_libraries(ra2_viewer PRIVATE ra2core raylib)
if(MSVC)
    target_compile_options(ra2_viewer PRIVATE $<$<NOT:$<CONFIG:Debug>>:/Gy /Gw>)
    target_link_options(ra2_viewer PRIVATE $<$<NOT:$<CONFIG:Debug>>:/OPT:REF /OPT:ICF>)
endif()

# Standalone physics sandbox: its own copy of the viewer front end (simtest/main.cpp) and its own data (simtest/data).
add_executable(ra2_simtest
    simtest/main.cpp
    simtest/scene_loader.cpp
    simtest/ui_widgets.cpp
    simtest/match_audio.cpp
    simtest/opaque_batcher.cpp
    simtest/sim_script_host.cpp
    simtest/crash_dump.cpp
    src/audio/audio_engine.cpp
    src/game/arena_script.cpp)
target_include_directories(ra2_simtest PRIVATE src)
target_link_libraries(ra2_simtest PRIVATE ra2core ra2sim ra2py raylib)
set_target_properties(ra2_simtest PROPERTIES OUTPUT_NAME "OpenRobotArena2")
if(MSVC)
    target_compile_options(ra2_simtest PRIVATE /Zi $<$<NOT:$<CONFIG:Debug>>:/Gy /Gw>)
    target_link_options(ra2_simtest PRIVATE /DEBUG /SUBSYSTEM:WINDOWS /ENTRY:mainCRTStartup $<$<NOT:$<CONFIG:Debug>>:/OPT:REF /OPT:ICF>)
endif()
if(WIN32)
    target_link_libraries(ra2_simtest PRIVATE dbghelp)
endif()
add_custom_command(TARGET ra2_simtest POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_CURRENT_SOURCE_DIR}/simtest/data $<TARGET_FILE_DIR:ra2_simtest>/OpenRobotArena2_data)

# Distribution: `cmake --install build --component viewer --prefix dist\RA2_Viewer` gives ra2_viewer.exe + ra2_viewer_data\ ready to drop into a
# Robot Arena 2 folder (or a sub-folder of it). Paths are discovered at run time; nothing is baked in.
install(TARGETS ra2_viewer RUNTIME DESTINATION . COMPONENT viewer)
install(DIRECTORY data/ DESTINATION ra2_viewer_data COMPONENT viewer)
install(FILES package/README.txt DESTINATION . COMPONENT viewer)
