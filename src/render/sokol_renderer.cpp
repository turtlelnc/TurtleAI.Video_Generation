// sokol implementation — must be defined exactly once per application.
// Backend is selected via compile-time define (SOKOL_GLCORE / SOKOL_METAL / SOKOL_D3D11).
#define SOKOL_IMPL
#include "sokol_app.h"
#include "sokol_gfx.h"
#include "sokol_gl.h"
#include "sokol_glue.h"

#include "render/sokol_renderer.h"
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtx/quaternion.hpp>
#include <cmath>
#include <cstdio>
#include <memory>

namespace turtle {
namespace render {

// ─────────────────────────────────────────────────────────────────────────────
// Global singleton (required because sokol uses C callbacks)
// ─────────────────────────────────────────────────────────────────────────────
static RendererState  g_state;
static RendererConfig g_cfg;

void setAnimationData(std::vector<pipeline::SkeletonFrame> frames,
                       std::vector<int>                     parents,
                       std::vector<glm::vec3>               offsets,
                       RendererConfig                        cfg) noexcept
{
    g_state.frames       = std::move(frames);
    g_state.parents      = std::move(parents);
    g_state.boneOffsets  = std::move(offsets);
    g_state.currentFrame = 0;
    g_state.playing      = true;
    g_cfg                = cfg;
    g_state.camDistance  = cfg.cameraDistance;
    g_state.camHeight    = cfg.cameraHeight;
}

// ─────────────────────────────────────────────────────────────────────────────
// Math helpers
// ─────────────────────────────────────────────────────────────────────────────
static glm::mat4 buildViewMatrix() {
    float yawRad   = glm::radians(g_state.camYaw);
    float pitchRad = glm::radians(g_state.camPitch);

    float cx = g_state.camTarget.x + g_state.camDistance * std::cos(pitchRad) * std::sin(yawRad);
    float cy = g_state.camTarget.y + g_state.camDistance * std::sin(pitchRad) + g_state.camHeight;
    float cz = g_state.camTarget.z + g_state.camDistance * std::cos(pitchRad) * std::cos(yawRad);

    return glm::lookAt(glm::vec3(cx, cy, cz), g_state.camTarget, glm::vec3(0, 1, 0));
}

// ─────────────────────────────────────────────────────────────────────────────
// sokol-gl draw helpers
// ─────────────────────────────────────────────────────────────────────────────
static void drawLine(float x0, float y0, float z0,
                      float x1, float y1, float z1,
                      float r, float g, float b, float a = 1.0f) {
    sgl_begin_lines();
    sgl_c4f(r, g, b, a);
    sgl_v3f(x0, y0, z0);
    sgl_v3f(x1, y1, z1);
    sgl_end();
}

static void drawGrid(float size, int divisions) {
    float step = size / static_cast<float>(divisions);
    float half = size * 0.5f;

    sgl_begin_lines();
    sgl_c4f(0.3f, 0.3f, 0.3f, 1.0f);
    for (int i = 0; i <= divisions; ++i) {
        float x = -half + i * step;
        sgl_v3f(x, 0.0f, -half); sgl_v3f(x, 0.0f, half);
        sgl_v3f(-half, 0.0f, x); sgl_v3f(half, 0.0f, x);
    }
    sgl_end();
}

static void drawSkeleton(const pipeline::SkeletonFrame& frame,
                           const std::vector<int>& parents) {
    int n = static_cast<int>(frame.globalTransforms.size());
    if (n == 0) return;

    // Extract joint world positions from transform matrices
    std::vector<glm::vec3> pos(n);
    for (int i = 0; i < n; ++i) {
        pos[i] = glm::vec3(frame.globalTransforms[i][3]);
    }

    // Draw bones as lines
    sgl_begin_lines();
    for (int i = 0; i < n; ++i) {
        int p = (i < static_cast<int>(parents.size())) ? parents[i] : -1;
        if (p < 0) continue;

        // Color by bone depth / position
        float t = static_cast<float>(i) / static_cast<float>(n);
        sgl_c4f(0.2f + 0.6f * t, 0.8f - 0.4f * t, 0.9f, 1.0f);
        sgl_v3f(pos[p].x, pos[p].y, pos[p].z);
        sgl_v3f(pos[i].x, pos[i].y, pos[i].z);
    }
    sgl_end();

    // Draw joint dots as small crosses
    float dotSize = 0.015f;
    sgl_begin_lines();
    sgl_c4f(1.0f, 1.0f, 0.2f, 1.0f);
    for (int i = 0; i < n; ++i) {
        glm::vec3 p = pos[i];
        sgl_v3f(p.x - dotSize, p.y, p.z); sgl_v3f(p.x + dotSize, p.y, p.z);
        sgl_v3f(p.x, p.y - dotSize, p.z); sgl_v3f(p.x, p.y + dotSize, p.z);
        sgl_v3f(p.x, p.y, p.z - dotSize); sgl_v3f(p.x, p.y, p.z + dotSize);
    }
    sgl_end();
}

static void drawTrajectoryPath(const std::vector<pipeline::SkeletonFrame>& frames) {
    if (frames.size() < 2) return;
    sgl_begin_line_strip();
    sgl_c4f(0.2f, 1.0f, 0.4f, 0.8f);
    for (const auto& f : frames) {
        sgl_v3f(f.rootPosition.x, f.rootPosition.y + 0.02f, f.rootPosition.z);
    }
    sgl_end();
}

// ─────────────────────────────────────────────────────────────────────────────
// sokol_app callbacks
// ─────────────────────────────────────────────────────────────────────────────
static sgl_pipeline g_pipeline;

static void init_cb() {
    sg_desc desc = {};
    desc.environment = sglue_environment();
    sg_setup(&desc);

    sgl_desc_t sgl_desc = {};
    sgl_desc.max_vertices  = 65536;
    sgl_desc.max_commands  = 4096;
    sgl_setup(&sgl_desc);

    // Create a pipeline with depth test disabled for simplicity
    sg_pipeline_desc pip_desc = {};
    pip_desc.depth.compare     = SG_COMPAREFUNC_LESS_EQUAL;
    pip_desc.depth.write_enabled = true;
    g_pipeline = sgl_make_pipeline(&pip_desc);
}

static void frame_cb() {
    float dt = static_cast<float>(sapp_frame_duration());

    // Advance animation
    if (g_state.playing && !g_state.frames.empty()) {
        g_state.frameAccum += dt * g_state.playbackFPS;
        while (g_state.frameAccum >= 1.0f) {
            g_state.currentFrame = (g_state.currentFrame + 1)
                                   % static_cast<int>(g_state.frames.size());
            g_state.frameAccum -= 1.0f;
        }
    }

    int w = sapp_width();
    int h = sapp_height();
    float aspect = (h > 0) ? static_cast<float>(w) / static_cast<float>(h) : 1.0f;

    glm::mat4 proj = glm::perspective(glm::radians(60.0f), aspect, 0.05f, 200.0f);
    glm::mat4 view = buildViewMatrix();
    glm::mat4 vp   = proj * view;

    // Update camera target to follow current root position
    if (!g_state.frames.empty()) {
        const auto& f = g_state.frames[g_state.currentFrame];
        g_state.camTarget = glm::mix(g_state.camTarget, f.rootPosition, 0.05f);
    }

    // sokol-gl pass
    sgl_defaults();
    sgl_load_pipeline(g_pipeline);

    // Row-major for sokol-gl (it expects row-major)
    glm::mat4 vpT = glm::transpose(vp);
    sgl_matrix_mode_projection();
    sgl_load_matrix(glm::value_ptr(vpT));
    sgl_matrix_mode_modelview();
    sgl_load_identity();

    // Draw grid
    if (g_cfg.drawGrid) drawGrid(20.0f, 20);

    // Draw trajectory path
    if (g_cfg.drawTrajectory && !g_state.frames.empty()) {
        drawTrajectoryPath(g_state.frames);
    }

    // Draw current skeleton
    if (g_cfg.drawBones && !g_state.frames.empty()) {
        drawSkeleton(g_state.frames[g_state.currentFrame], g_state.parents);
    }

    // Draw coordinate axes at origin
    drawLine(0,0,0, 0.5f,0,0, 1,0,0);
    drawLine(0,0,0, 0,0.5f,0, 0,1,0);
    drawLine(0,0,0, 0,0,0.5f, 0,0,1);

    sg_pass pass = {};
    pass.action.colors[0].load_action  = SG_LOADACTION_CLEAR;
    pass.action.colors[0].clear_value  = { 0.12f, 0.12f, 0.15f, 1.0f };
    pass.action.depth.load_action      = SG_LOADACTION_CLEAR;
    pass.action.depth.clear_value      = 1.0f;
    pass.swapchain = sglue_swapchain();

    sg_begin_pass(&pass);
    sgl_draw();
    sg_end_pass();
    sg_commit();
}

static void event_cb(const sapp_event* ev) {
    switch (ev->type) {
    case SAPP_EVENTTYPE_KEY_DOWN:
        if (ev->key_code == SAPP_KEYCODE_SPACE) {
            g_state.playing = !g_state.playing;
        } else if (ev->key_code == SAPP_KEYCODE_RIGHT) {
            if (!g_state.frames.empty())
                g_state.currentFrame = (g_state.currentFrame + 1) % static_cast<int>(g_state.frames.size());
        } else if (ev->key_code == SAPP_KEYCODE_LEFT) {
            if (!g_state.frames.empty()) {
                g_state.currentFrame = g_state.currentFrame - 1;
                if (g_state.currentFrame < 0) g_state.currentFrame = static_cast<int>(g_state.frames.size()) - 1;
            }
        } else if (ev->key_code == SAPP_KEYCODE_ESCAPE) {
            sapp_quit();
        }
        break;

    case SAPP_EVENTTYPE_MOUSE_DOWN:
        if (ev->mouse_button == SAPP_MOUSEBUTTON_LEFT) {
            g_state.mouseLeft = true;
            g_state.mouseLastX = ev->mouse_x;
            g_state.mouseLastY = ev->mouse_y;
        }
        break;

    case SAPP_EVENTTYPE_MOUSE_UP:
        if (ev->mouse_button == SAPP_MOUSEBUTTON_LEFT)
            g_state.mouseLeft = false;
        break;

    case SAPP_EVENTTYPE_MOUSE_MOVE:
        if (g_state.mouseLeft) {
            float dx = ev->mouse_x - g_state.mouseLastX;
            float dy = ev->mouse_y - g_state.mouseLastY;
            g_state.camYaw   -= dx * 0.5f;
            g_state.camPitch  = std::max(-89.0f, std::min(89.0f, g_state.camPitch + dy * 0.3f));
            g_state.mouseLastX = ev->mouse_x;
            g_state.mouseLastY = ev->mouse_y;
        }
        break;

    case SAPP_EVENTTYPE_MOUSE_SCROLL:
        g_state.camDistance = std::max(0.5f, g_state.camDistance - ev->scroll_y * 0.3f);
        break;

    default:
        break;
    }
}

static void cleanup_cb() {
    sgl_shutdown();
    sg_shutdown();
}

// ─────────────────────────────────────────────────────────────────────────────
// runRenderer: fills sapp_desc and calls sapp_run
// ─────────────────────────────────────────────────────────────────────────────
int runRenderer() noexcept {
    sapp_desc desc = {};
    desc.init_cb    = init_cb;
    desc.frame_cb   = frame_cb;
    desc.cleanup_cb = cleanup_cb;
    desc.event_cb   = event_cb;
    desc.width      = g_cfg.windowWidth;
    desc.height     = g_cfg.windowHeight;
    desc.window_title = g_cfg.windowTitle.c_str();
    desc.logger.func  = nullptr; // default
    return sapp_run(&desc);
}

} // namespace render
} // namespace turtle
