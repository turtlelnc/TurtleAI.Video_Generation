include(FetchContent)

# ── GLM ──────────────────────────────────────────────────────────────────────
FetchContent_Declare(
    glm
    GIT_REPOSITORY https://github.com/g-truc/glm.git
    GIT_TAG        0.9.9.8
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(glm)

# ── GGML (optional, only when TURTLE_USE_GGML=ON) ────────────────────────────
# Currently the transition model uses a hand-written GRU (gru_model.h).
# Enable this only when migrating to GGUF-based inference.
option(TURTLE_USE_GGML "Build with GGML for neural network inference" OFF)
if(TURTLE_USE_GGML)
    FetchContent_Declare(
        ggml
        GIT_REPOSITORY https://github.com/ggerganov/ggml.git
        GIT_TAG        master
        GIT_SHALLOW    TRUE
    )
    set(GGML_BUILD_TESTS    OFF CACHE BOOL "" FORCE)
    set(GGML_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(ggml)
    set(GGML_SOURCE_DIR ${ggml_SOURCE_DIR} CACHE INTERNAL "")
endif()

# ── sokol ─────────────────────────────────────────────────────────────────────
FetchContent_Declare(
    sokol
    GIT_REPOSITORY https://github.com/floooh/sokol.git
    GIT_TAG        master
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(sokol)

# Export source dirs so CMakeLists.txt can reference them
set(SOKOL_SOURCE_DIR  ${sokol_SOURCE_DIR}  CACHE INTERNAL "")
