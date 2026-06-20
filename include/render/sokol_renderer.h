#pragma once

#include "pipeline/world_model_pipeline.h"
#include <vector>
#include <string>
#include <functional>

// Forward-declare sokol types without including the full impl headers here.
// The implementation file will define SOKOL_IMPL.
struct sg_pass_action;

namespace turtle {
namespace render {

// ─────────────────────────────────────────────────────────────────────────────
// Renderer State
// ─────────────────────────────────────────────────────────────────────────────
struct RendererConfig {
    int   windowWidth{ 1280 };
    int   windowHeight{ 720 };
    std::string windowTitle{ "TurtleWorldModel" };
    float cameraDistance{ 5.0f };
    float cameraHeight{ 2.0f };
    bool  drawTrajectory{ true };
    bool  drawBones{ true };
    bool  drawGrid{ true };
};

struct RendererState {
    // Animation playback
    std::vector<pipeline::SkeletonFrame> frames;
    std::vector<int>                     parents;
    std::vector<glm::vec3>               boneOffsets;

    int   currentFrame{ 0 };
    bool  playing{ true };
    float playbackFPS{ 30.0f };
    float frameAccum{ 0.0f };

    // Camera
    float camYaw{ 0.0f };
    float camPitch{ 20.0f };
    float camDistance{ 5.0f };
    float camHeight{ 1.5f };
    glm::vec3 camTarget{ 0, 0, 0 };

    // Input state
    bool  mouseLeft{ false };
    float mouseLastX{ 0 }, mouseLastY{ 0 };
};

// ─────────────────────────────────────────────────────────────────────────────
// C-compatible callbacks for sokol_app
// (sokol_app uses C function pointers, so we use a global singleton)
// ─────────────────────────────────────────────────────────────────────────────

/// Set the global animation data before calling sokol_main/sapp_run
void setAnimationData(std::vector<pipeline::SkeletonFrame> frames,
                       std::vector<int>                     parents,
                       std::vector<glm::vec3>               offsets,
                       RendererConfig                        cfg = {}) noexcept;

/// sokol_app description — call this and pass result to sapp_run()
/// Defined in sokol_renderer.cpp where SOKOL_IMPL is set.
struct SokolAppDesc; // opaque, defined in cpp

/// Launch the sokol rendering loop. Does not return until window is closed.
int runRenderer() noexcept;

} // namespace render
} // namespace turtle
