#include "pipeline/world_model_pipeline.h"
#include "motion/motion_clip.h"
#include "bvh/bvh_loader.h"
#include <cstdio>
#include <cmath>

// sokol renderer (optional at link time)
#if defined(TURTLE_HAS_SOKOL)
#include "render/sokol_renderer.h"
#endif

using namespace turtle;

// ─────────────────────────────────────────────────────────────────────────────
// Build a simple synthetic skeleton (humanoid, 17 joints)
// ─────────────────────────────────────────────────────────────────────────────
struct SyntheticSkeleton {
    std::vector<std::string> names;
    std::vector<int>         parents;
    std::vector<glm::vec3>   offsets;
};

static SyntheticSkeleton makeSyntheticSkeleton() {
    SyntheticSkeleton sk;
    // Index, Name,       Parent
    struct J { const char* name; int parent; float ox, oy, oz; };
    J joints[] = {
        { "Hips",          -1,  0.00f, 1.00f, 0.00f },
        { "Spine",          0,  0.00f, 0.10f, 0.00f },
        { "Chest",          1,  0.00f, 0.15f, 0.00f },
        { "Neck",           2,  0.00f, 0.20f, 0.00f },
        { "Head",           3,  0.00f, 0.15f, 0.00f },
        { "LeftShoulder",   2, -0.10f, 0.10f, 0.00f },
        { "LeftUpperArm",   5, -0.18f, 0.00f, 0.00f },
        { "LeftLowerArm",   6, -0.20f, 0.00f, 0.00f },
        { "LeftHand",       7, -0.18f, 0.00f, 0.00f },
        { "RightShoulder",  2,  0.10f, 0.10f, 0.00f },
        { "RightUpperArm",  9,  0.18f, 0.00f, 0.00f },
        { "RightLowerArm", 10,  0.20f, 0.00f, 0.00f },
        { "RightHand",     11,  0.18f, 0.00f, 0.00f },
        { "LeftUpperLeg",   0, -0.10f,-0.05f, 0.00f },
        { "LeftLowerLeg",  13,  0.00f,-0.40f, 0.00f },
        { "LeftFoot",      14,  0.00f,-0.40f, 0.05f },
        { "RightUpperLeg",  0,  0.10f,-0.05f, 0.00f },
        { "RightLowerLeg", 16,  0.00f,-0.40f, 0.00f },
        { "RightFoot",     17,  0.00f,-0.40f, 0.05f },
    };
    int n = sizeof(joints) / sizeof(joints[0]);
    for (int i = 0; i < n; ++i) {
        sk.names.push_back(joints[i].name);
        sk.parents.push_back(joints[i].parent);
        sk.offsets.push_back({ joints[i].ox, joints[i].oy, joints[i].oz });
    }
    return sk;
}

// ─────────────────────────────────────────────────────────────────────────────
// Create synthetic motion clips
// ─────────────────────────────────────────────────────────────────────────────
static motion::MotionLibrary buildSyntheticLibrary(const SyntheticSkeleton& sk) {
    int nj = static_cast<int>(sk.names.size());
    motion::MotionLibrary lib;

    // IDLE: breathing animation (slight chest oscillation)
    {
        motion::MotionClip idle = motion::MotionLibrary::makeSyntheticIdle(nj, sk.names);
        idle.fps = 30.0f;
        // Add 30 frames with slight chest rotation
        for (int f = 0; f < 30; ++f) {
            motion::PoseFrame pf;
            pf.localRotations.assign(nj, glm::quat(1, 0, 0, 0));
            float angle = std::sin(static_cast<float>(f) / 30.0f * 2.0f * glm::pi<float>()) * 2.0f;
            // Chest joint (index 2): slight pitch
            pf.localRotations[2] = glm::angleAxis(glm::radians(angle), glm::vec3(1, 0, 0));
            idle.frames[f] = pf;
        }
        lib.addClip(std::move(idle));
    }

    // WALK: simple procedural walk cycle
    {
        motion::MotionClip walk;
        walk.name   = "walk";
        walk.intent = motion::ActionIntent::WALK;
        walk.fps    = 30.0f;
        walk.jointNames = sk.names;

        int walkFrames = 30;
        walk.frames.reserve(walkFrames);
        for (int f = 0; f < walkFrames; ++f) {
            float t = static_cast<float>(f) / static_cast<float>(walkFrames);
            float phase = t * 2.0f * glm::pi<float>();

            motion::PoseFrame pf;
            pf.localRotations.assign(nj, glm::quat(1, 0, 0, 0));

            // Hip sway
            float hipSway = std::sin(phase) * 3.0f;
            pf.localRotations[0] = glm::angleAxis(glm::radians(hipSway), glm::vec3(0, 0, 1));

            // Left leg
            float leftThigh = std::sin(phase) * 25.0f;
            float leftKnee  = std::max(0.0f, -std::sin(phase)) * 40.0f;
            pf.localRotations[13] = glm::angleAxis(glm::radians(leftThigh),  glm::vec3(1, 0, 0));
            pf.localRotations[14] = glm::angleAxis(glm::radians(-leftKnee),  glm::vec3(1, 0, 0));

            // Right leg (opposite phase)
            float rightThigh = std::sin(phase + glm::pi<float>()) * 25.0f;
            float rightKnee  = std::max(0.0f, -std::sin(phase + glm::pi<float>())) * 40.0f;
            pf.localRotations[16] = glm::angleAxis(glm::radians(rightThigh), glm::vec3(1, 0, 0));
            pf.localRotations[17] = glm::angleAxis(glm::radians(-rightKnee), glm::vec3(1, 0, 0));

            // Arm swing (opposite to legs)
            float leftArm  = std::sin(phase + glm::pi<float>()) * 20.0f;
            float rightArm = std::sin(phase) * 20.0f;
            pf.localRotations[6]  = glm::angleAxis(glm::radians(leftArm),  glm::vec3(1, 0, 0));
            pf.localRotations[10] = glm::angleAxis(glm::radians(rightArm), glm::vec3(1, 0, 0));

            pf.rootVelocity = glm::vec3(0, 0, 0.04f); // ~1.2 m/s at 30fps
            walk.frames.push_back(pf);
        }
        lib.addClip(std::move(walk));
    }

    // RUN: faster, bigger amplitude
    {
        motion::MotionClip run;
        run.name   = "run";
        run.intent = motion::ActionIntent::RUN;
        run.fps    = 30.0f;
        run.jointNames = sk.names;

        int runFrames = 20; // shorter cycle
        run.frames.reserve(runFrames);
        for (int f = 0; f < runFrames; ++f) {
            float t = static_cast<float>(f) / static_cast<float>(runFrames);
            float phase = t * 2.0f * glm::pi<float>();

            motion::PoseFrame pf;
            pf.localRotations.assign(nj, glm::quat(1, 0, 0, 0));

            float leftThigh = std::sin(phase) * 40.0f;
            float leftKnee  = std::max(0.0f, -std::sin(phase)) * 70.0f;
            pf.localRotations[13] = glm::angleAxis(glm::radians(leftThigh),  glm::vec3(1, 0, 0));
            pf.localRotations[14] = glm::angleAxis(glm::radians(-leftKnee),  glm::vec3(1, 0, 0));

            float rightThigh = std::sin(phase + glm::pi<float>()) * 40.0f;
            float rightKnee  = std::max(0.0f, -std::sin(phase + glm::pi<float>())) * 70.0f;
            pf.localRotations[16] = glm::angleAxis(glm::radians(rightThigh), glm::vec3(1, 0, 0));
            pf.localRotations[17] = glm::angleAxis(glm::radians(-rightKnee), glm::vec3(1, 0, 0));

            pf.rootVelocity = glm::vec3(0, 0, 0.1f); // ~3 m/s at 30fps
            run.frames.push_back(pf);
        }
        lib.addClip(std::move(run));
    }

    return lib;
}

// ─────────────────────────────────────────────────────────────────────────────
// Main
// ─────────────────────────────────────────────────────────────────────────────
int main(int argc, char* argv[]) {
    std::printf("=== TurtleWorldModel Demo ===\n\n");

    // 1. Build skeleton
    SyntheticSkeleton sk = makeSyntheticSkeleton();
    std::printf("Skeleton: %d joints\n", static_cast<int>(sk.names.size()));

    // 2. Build motion library
    motion::MotionLibrary lib = buildSyntheticLibrary(sk);
    std::printf("Motion library: %d clips\n", lib.count());

    // 3. Define waypoints (a simple figure-eight-ish path)
    std::vector<trajectory::Waypoint> waypoints = {
        { glm::vec3(0,   0, 0),   0.0f,  0.0f },
        { glm::vec3(2,   0, 2),  45.0f,  2.0f },
        { glm::vec3(4,   0, 0),   0.0f,  4.0f },
        { glm::vec3(2,   0,-2), -45.0f,  6.0f },
        { glm::vec3(0,   0, 0), -90.0f,  8.0f },
        { glm::vec3(-2,  0, 2), 135.0f, 10.0f },
        { glm::vec3(0,   0, 4),  90.0f, 12.0f },
    };

    // 4. Define intents
    std::vector<pipeline::PipelineIntent> intents = {
        { 0.0f,  motion::ActionIntent::IDLE  },
        { 1.0f,  motion::ActionIntent::WALK  },
        { 5.0f,  motion::ActionIntent::RUN   },
        { 9.0f,  motion::ActionIntent::WALK  },
        { 11.0f, motion::ActionIntent::IDLE  },
    };

    // 5. Setup pipeline
    pipeline::PipelineConfig cfg;
    cfg.fps              = 30.0f;
    cfg.transitionFrames = 12;
    cfg.enableIK         = false; // No IK targets in this demo
    cfg.enableTransitionModel = true;

    pipeline::WorldModelPipeline pipeline(cfg);
    pipeline.setMotionLibrary(&lib);
    pipeline.setSkeletonParents(sk.parents);
    pipeline.setSkeletonOffsets(sk.offsets);
    pipeline.setJointNames(sk.names);

    // 6. Run pipeline
    std::printf("\nRunning pipeline...\n");
    auto frames = pipeline.run(waypoints, intents);
    std::printf("Generated %d frames (%.2f seconds at 30fps)\n\n",
        static_cast<int>(frames.size()),
        static_cast<float>(frames.size()) / 30.0f);

    // 7. Print first few frames to stdout
    int printN = std::min(5, static_cast<int>(frames.size()));
    std::printf("First %d frames:\n", printN);
    for (int i = 0; i < printN; ++i) {
        const auto& f = frames[i];
        std::printf("  Frame %3d  t=%.3f  root=(%.3f, %.3f, %.3f)  intent=%s  bones=%d\n",
            i, f.time,
            f.rootPosition.x, f.rootPosition.y, f.rootPosition.z,
            motion::actionIntentName(f.intent),
            static_cast<int>(f.globalTransforms.size()));
    }

#if defined(TURTLE_HAS_SOKOL)
    // 8. Launch renderer
    std::printf("\nLaunching renderer (SPACE=play/pause, arrows=step, ESC=quit, drag=orbit)\n");
    render::setAnimationData(frames, sk.parents, sk.offsets,
        render::RendererConfig{ 1280, 720, "TurtleWorldModel Demo" });
    return render::runRenderer();
#else
    std::printf("\n[Renderer not compiled — run with -DTURTLE_HAS_SOKOL to enable]\n");
    return 0;
#endif
}
