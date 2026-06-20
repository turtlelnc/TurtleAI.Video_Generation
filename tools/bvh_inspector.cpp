#include "bvh/bvh_loader.h"
#include <cstdio>
#include <cstring>
#include <glm/gtc/quaternion.hpp>

using namespace turtle;

static void printUsage(const char* prog) {
    std::printf("Usage: %s <file.bvh> [--frames] [--joint <name>]\n", prog);
    std::printf("  --frames         print per-frame root position\n");
    std::printf("  --joint <name>   print rotation data for a specific joint\n");
}

int main(int argc, char* argv[]) {
    if (argc < 2) {
        printUsage(argv[0]);
        return 1;
    }

    const char* filePath = argv[1];
    bool printFrames  = false;
    const char* queryJoint = nullptr;

    for (int i = 2; i < argc; ++i) {
        if (std::strcmp(argv[i], "--frames") == 0) {
            printFrames = true;
        } else if (std::strcmp(argv[i], "--joint") == 0 && i + 1 < argc) {
            queryJoint = argv[++i];
        }
    }

    std::printf("Loading BVH: %s\n", filePath);
    auto result = bvh::loadBVH(filePath);
    if (!result.success) {
        std::fprintf(stderr, "Error: %s\n", result.errorMessage.c_str());
        return 1;
    }

    const bvh::BVHData& data = result.data;
    std::printf("\n=== Skeleton Hierarchy ===\n");
    bvh::printHierarchy(data);

    std::printf("\n=== Statistics ===\n");
    std::printf("  Joints (incl. end-sites): %d\n", static_cast<int>(data.joints.size()));
    std::printf("  Total channels:            %d\n", data.totalChannels);
    std::printf("  Frames:                    %d\n", static_cast<int>(data.frames.size()));
    std::printf("  Frame time:                %.6f s  (%.2f fps)\n",
        data.frameTime, 1.0 / data.frameTime);
    std::printf("  Duration:                  %.3f s\n",
        data.frameTime * static_cast<double>(data.frames.size()));

    if (printFrames && !data.frames.empty()) {
        std::printf("\n=== Root Positions (first 10 frames) ===\n");
        int n = std::min(10, static_cast<int>(data.frames.size()));
        for (int i = 0; i < n; ++i) {
            const glm::vec3& p = data.frames[i].rootPosition;
            std::printf("  Frame %4d:  (%.4f, %.4f, %.4f)\n", i, p.x, p.y, p.z);
        }
    }

    if (queryJoint) {
        int jIdx = data.jointIndex(queryJoint);
        if (jIdx < 0) {
            std::fprintf(stderr, "Joint '%s' not found.\n", queryJoint);
            return 1;
        }
        std::printf("\n=== Joint '%s' rotations (first 10 frames) ===\n", queryJoint);
        int n = std::min(10, static_cast<int>(data.frames.size()));
        for (int i = 0; i < n; ++i) {
            const glm::quat& q = data.frames[i].jointRotations[jIdx];
            glm::vec3 euler = glm::degrees(glm::eulerAngles(q));
            std::printf("  Frame %4d:  quat=(%.4f, %.4f, %.4f, %.4f)  euler=(%.2f, %.2f, %.2f)\n",
                i, q.w, q.x, q.y, q.z, euler.x, euler.y, euler.z);
        }
    }

    return 0;
}
