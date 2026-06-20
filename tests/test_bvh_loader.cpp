#include "bvh/bvh_loader.h"
#include <cassert>
#include <cstdio>
#include <cmath>
#include <glm/gtc/quaternion.hpp>

using namespace turtle;
using namespace turtle::bvh;

// ─────────────────────────────────────────────────────────────────────────────
// Minimal valid BVH string for testing
// ─────────────────────────────────────────────────────────────────────────────
static const char* MINIMAL_BVH = R"(
HIERARCHY
ROOT Hips
{
    OFFSET 0.00 0.00 0.00
    CHANNELS 6 Xposition Yposition Zposition Zrotation Xrotation Yrotation
    JOINT Spine
    {
        OFFSET 0.00 5.21 0.00
        CHANNELS 3 Zrotation Xrotation Yrotation
        End Site
        {
            OFFSET 0.00 10.00 0.00
        }
    }
}
MOTION
Frames: 3
Frame Time: 0.033333
0.00 90.00 0.00   10.00 20.00 30.00   5.00 10.00 15.00
1.00 91.00 0.00    0.00  0.00  0.00   0.00  0.00  0.00
2.00 92.00 0.00   -10.0 -20.0 -30.0  -5.00-10.00-15.00
)";

static void test_parse_success() {
    auto r = parseBVH(MINIMAL_BVH);
    assert(r.success && "parseBVH should succeed on minimal BVH");
    std::printf("  [PASS] parse success\n");
}

static void test_joint_count() {
    auto r = parseBVH(MINIMAL_BVH);
    assert(r.success);
    // Should have: Hips, Spine, Spine_End
    assert(r.data.joints.size() == 3);
    std::printf("  [PASS] joint count = %d\n", static_cast<int>(r.data.joints.size()));
}

static void test_joint_names() {
    auto r = parseBVH(MINIMAL_BVH);
    assert(r.success);
    assert(r.data.joints[0].name == "Hips");
    assert(r.data.joints[1].name == "Spine");
    assert(r.data.joints[2].name == "Spine_End");
    std::printf("  [PASS] joint names correct\n");
}

static void test_offsets() {
    auto r = parseBVH(MINIMAL_BVH);
    assert(r.success);
    // Hips offset should be (0,0,0)
    assert(std::fabs(r.data.joints[0].offset.x) < 1e-4f);
    assert(std::fabs(r.data.joints[0].offset.y) < 1e-4f);
    // Spine offset Y should be ~5.21
    assert(std::fabs(r.data.joints[1].offset.y - 5.21f) < 1e-3f);
    std::printf("  [PASS] offsets correct\n");
}

static void test_frame_count() {
    auto r = parseBVH(MINIMAL_BVH);
    assert(r.success);
    assert(r.data.frames.size() == 3);
    std::printf("  [PASS] frame count = 3\n");
}

static void test_frame_time() {
    auto r = parseBVH(MINIMAL_BVH);
    assert(r.success);
    assert(std::fabs(r.data.frameTime - 0.033333) < 1e-5);
    std::printf("  [PASS] frame time correct\n");
}

static void test_root_position_frame0() {
    auto r = parseBVH(MINIMAL_BVH);
    assert(r.success);
    const glm::vec3& pos = r.data.frames[0].rootPosition;
    assert(std::fabs(pos.x - 0.0f)  < 1e-4f);
    assert(std::fabs(pos.y - 90.0f) < 1e-4f);
    assert(std::fabs(pos.z - 0.0f)  < 1e-4f);
    std::printf("  [PASS] root position frame 0 = (%.1f, %.1f, %.1f)\n", pos.x, pos.y, pos.z);
}

static void test_rotation_identity() {
    // Frame 1: Spine has 0,0,0 rotation → should be identity quaternion
    auto r = parseBVH(MINIMAL_BVH);
    assert(r.success);
    const glm::quat& q = r.data.frames[1].jointRotations[1]; // Spine
    // Identity quat: w≈1, xyz≈0
    assert(std::fabs(std::fabs(q.w) - 1.0f) < 0.01f);
    assert(std::fabs(q.x) < 0.01f);
    assert(std::fabs(q.y) < 0.01f);
    assert(std::fabs(q.z) < 0.01f);
    std::printf("  [PASS] identity rotation frame 1 Spine: w=%.4f\n", q.w);
}

static void test_parent_relationships() {
    auto r = parseBVH(MINIMAL_BVH);
    assert(r.success);
    assert(r.data.joints[0].parentIndex == -1);  // Hips is root
    assert(r.data.joints[1].parentIndex == 0);   // Spine's parent is Hips
    assert(r.data.joints[2].parentIndex == 1);   // End site's parent is Spine
    std::printf("  [PASS] parent relationships correct\n");
}

static void test_bad_input() {
    auto r = parseBVH("NOT A VALID BVH");
    assert(!r.success);
    std::printf("  [PASS] bad input correctly rejected: %s\n", r.errorMessage.c_str());
}

static void test_end_site_flag() {
    auto r = parseBVH(MINIMAL_BVH);
    assert(r.success);
    assert(!r.data.joints[0].isEndSite);
    assert(!r.data.joints[1].isEndSite);
    assert(r.data.joints[2].isEndSite);
    std::printf("  [PASS] end-site flag set correctly\n");
}

static void test_channel_count() {
    auto r = parseBVH(MINIMAL_BVH);
    assert(r.success);
    // Hips: 6 channels, Spine: 3 channels, End: 0
    assert(r.data.joints[0].channels.size() == 6);
    assert(r.data.joints[1].channels.size() == 3);
    assert(r.data.joints[2].channels.empty());
    assert(r.data.totalChannels == 9);
    std::printf("  [PASS] channel counts: Hips=%d Spine=%d Total=%d\n",
        static_cast<int>(r.data.joints[0].channels.size()),
        static_cast<int>(r.data.joints[1].channels.size()),
        r.data.totalChannels);
}

// ─────────────────────────────────────────────────────────────────────────────
// Main
// ─────────────────────────────────────────────────────────────────────────────
int main() {
    std::printf("=== BVH Loader Tests ===\n");
    test_parse_success();
    test_joint_count();
    test_joint_names();
    test_offsets();
    test_frame_count();
    test_frame_time();
    test_root_position_frame0();
    test_rotation_identity();
    test_parent_relationships();
    test_bad_input();
    test_end_site_flag();
    test_channel_count();
    std::printf("All BVH tests passed.\n");
    return 0;
}
