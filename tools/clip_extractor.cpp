#include "bvh/bvh_loader.h"
#include "motion/motion_clip.h"
#include <cstdio>
#include <cstring>
#include <fstream>
#include <cstdint>
#include <glm/gtc/quaternion.hpp>

using namespace turtle;

static void printUsage(const char* prog) {
    std::printf(
        "Usage: %s <file.bvh> <output.clip> --intent <IDLE|WALK|RUN|...> [--start <frame>] [--end <frame>]\n"
        "  Extracts a MotionClip from the given frame range and serializes it.\n", prog);
}

static motion::ActionIntent parseIntent(const char* s) {
    if (std::strcmp(s, "IDLE")       == 0) return motion::ActionIntent::IDLE;
    if (std::strcmp(s, "WALK")       == 0) return motion::ActionIntent::WALK;
    if (std::strcmp(s, "RUN")        == 0) return motion::ActionIntent::RUN;
    if (std::strcmp(s, "TURN_LEFT")  == 0) return motion::ActionIntent::TURN_LEFT;
    if (std::strcmp(s, "TURN_RIGHT") == 0) return motion::ActionIntent::TURN_RIGHT;
    if (std::strcmp(s, "JUMP")       == 0) return motion::ActionIntent::JUMP;
    if (std::strcmp(s, "DANCE")      == 0) return motion::ActionIntent::DANCE;
    if (std::strcmp(s, "FIGHT")      == 0) return motion::ActionIntent::FIGHT;
    std::fprintf(stderr, "Unknown intent '%s', using IDLE\n", s);
    return motion::ActionIntent::IDLE;
}

// ─────────────────────────────────────────────────────────────────────────────
// Simple binary serialization format for MotionClip
//
// Header:  "CLIP" (4)
// uint32:  version = 1
// uint32:  numJoints
// uint32:  numFrames
// float:   fps
// uint8:   intent
// per joint: uint16 nameLen, char[] name
// per frame: per joint: float[4] quaternion (w,x,y,z)
//            float[3] rootVelocity
//            float    rootAngularVel
// ─────────────────────────────────────────────────────────────────────────────
static bool saveClip(const motion::MotionClip& clip, const std::string& path) {
    std::ofstream f(path, std::ios::binary);
    if (!f.is_open()) return false;

    f.write("CLIP", 4);
    uint32_t version = 1;
    f.write(reinterpret_cast<const char*>(&version), 4);

    uint32_t nj = static_cast<uint32_t>(clip.numJoints());
    uint32_t nf = static_cast<uint32_t>(clip.numFrames());
    f.write(reinterpret_cast<const char*>(&nj), 4);
    f.write(reinterpret_cast<const char*>(&nf), 4);

    float fps = clip.fps;
    f.write(reinterpret_cast<const char*>(&fps), 4);

    uint8_t intent = static_cast<uint8_t>(clip.intent);
    f.write(reinterpret_cast<const char*>(&intent), 1);

    // Joint names
    for (const auto& name : clip.jointNames) {
        uint16_t len = static_cast<uint16_t>(name.size());
        f.write(reinterpret_cast<const char*>(&len), 2);
        f.write(name.data(), len);
    }

    // Frame data
    for (const auto& frame : clip.frames) {
        for (const auto& q : frame.localRotations) {
            float data[4] = { q.w, q.x, q.y, q.z };
            f.write(reinterpret_cast<const char*>(data), 16);
        }
        float rv[3] = { frame.rootVelocity.x, frame.rootVelocity.y, frame.rootVelocity.z };
        f.write(reinterpret_cast<const char*>(rv), 12);
        f.write(reinterpret_cast<const char*>(&frame.rootAngularVel), 4);
    }

    return true;
}

int main(int argc, char* argv[]) {
    if (argc < 4) { printUsage(argv[0]); return 1; }

    const char* bvhPath   = argv[1];
    const char* clipPath  = argv[2];

    int startFrame = 0;
    int endFrame   = -1;
    motion::ActionIntent intent = motion::ActionIntent::IDLE;

    for (int i = 3; i < argc; ++i) {
        if (std::strcmp(argv[i], "--intent") == 0 && i+1 < argc)
            intent = parseIntent(argv[++i]);
        else if (std::strcmp(argv[i], "--start") == 0 && i+1 < argc)
            startFrame = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "--end") == 0 && i+1 < argc)
            endFrame = std::atoi(argv[++i]);
    }

    std::printf("Loading %s ...\n", bvhPath);
    auto result = bvh::loadBVH(bvhPath);
    if (!result.success) {
        std::fprintf(stderr, "BVH load error: %s\n", result.errorMessage.c_str());
        return 1;
    }

    int totalFrames = static_cast<int>(result.data.frames.size());
    if (endFrame < 0) endFrame = totalFrames - 1;

    std::printf("Extracting frames [%d, %d] as intent=%s\n",
        startFrame, endFrame, motion::actionIntentName(intent));

    std::string clipName = std::string(clipPath);
    auto clip = motion::motionClipFromBVH(result.data, clipName, intent, startFrame, endFrame);

    std::printf("Clip: %d frames, %d joints, %.1f fps\n",
        clip.numFrames(), clip.numJoints(), clip.fps);

    if (!saveClip(clip, clipPath)) {
        std::fprintf(stderr, "Failed to write %s\n", clipPath);
        return 1;
    }

    std::printf("Saved: %s\n", clipPath);
    return 0;
}
