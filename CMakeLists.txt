cmake_minimum_required(VERSION 3.18)
project(TurtleWorldModel VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ── Output dirs ───────────────────────────────────────────────────────────────
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

# ── Dependencies ──────────────────────────────────────────────────────────────
include(cmake/FetchDependencies.cmake)

# ── Platform-specific sokol backend ──────────────────────────────────────────
if(APPLE)
    set(SOKOL_BACKEND SOKOL_METAL)
    set(SOKOL_PLATFORM_LIBS
        "-framework Metal"
        "-framework MetalKit"
        "-framework Cocoa"
        "-framework QuartzCore"
        "-framework AudioToolbox")
elseif(WIN32)
    set(SOKOL_BACKEND SOKOL_D3D11)
    set(SOKOL_PLATFORM_LIBS d3d11 dxgi)
else()
    set(SOKOL_BACKEND SOKOL_GLCORE)
    find_package(OpenGL REQUIRED)
    find_package(X11 REQUIRED)
    set(SOKOL_PLATFORM_LIBS OpenGL::GL X11::X11 ${X11_Xrandr_LIB} pthread dl m)
endif()

# ── Core library ─────────────────────────────────────────────────────────────
add_library(turtle_core STATIC
    src/bvh/bvh_loader.cpp
    src/trajectory/root_trajectory.cpp
    src/motion/motion_library.cpp
    src/ik/two_bone_ik.cpp
    src/ik/fabrik.cpp
    src/transition/gru_model.cpp
    src/transition/motion_transition.cpp
    src/pipeline/world_model_pipeline.cpp
)

target_include_directories(turtle_core PUBLIC
    ${CMAKE_SOURCE_DIR}/include
    ${glm_SOURCE_DIR}
)

target_compile_options(turtle_core PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -O2>
    $<$<CXX_COMPILER_ID:MSVC>:/W4 /O2>
)

if(TURTLE_USE_GGML)
    target_include_directories(turtle_core PUBLIC ${GGML_SOURCE_DIR})
    target_compile_definitions(turtle_core PUBLIC TURTLE_USE_GGML)
    target_link_libraries(turtle_core PUBLIC ggml)
endif()

# ── Renderer library (sokol) ──────────────────────────────────────────────────
add_library(turtle_render STATIC
    src/render/sokol_renderer.cpp
)

target_include_directories(turtle_render PUBLIC
    ${CMAKE_SOURCE_DIR}/include
    ${SOKOL_SOURCE_DIR}
    ${glm_SOURCE_DIR}
)

target_compile_definitions(turtle_render PUBLIC ${SOKOL_BACKEND})
target_link_libraries(turtle_render PUBLIC ${SOKOL_PLATFORM_LIBS})

# ── Main demo ─────────────────────────────────────────────────────────────────
add_executable(main_demo apps/main_demo.cpp)
target_link_libraries(main_demo PRIVATE turtle_core turtle_render)

# ── Tools ─────────────────────────────────────────────────────────────────────
add_executable(bvh_inspector tools/bvh_inspector.cpp)
target_link_libraries(bvh_inspector PRIVATE turtle_core)

add_executable(clip_extractor tools/clip_extractor.cpp)
target_link_libraries(clip_extractor PRIVATE turtle_core)

# ── Tests ─────────────────────────────────────────────────────────────────────
enable_testing()

add_executable(test_bvh_loader tests/test_bvh_loader.cpp)
target_link_libraries(test_bvh_loader PRIVATE turtle_core)
add_test(NAME test_bvh_loader COMMAND test_bvh_loader)

add_executable(test_ik tests/test_ik.cpp)
target_link_libraries(test_ik PRIVATE turtle_core)
add_test(NAME test_ik COMMAND test_ik)

add_executable(test_trajectory tests/test_trajectory.cpp)
target_link_libraries(test_trajectory PRIVATE turtle_core)
add_test(NAME test_trajectory COMMAND test_trajectory)
