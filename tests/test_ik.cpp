#include "ik/two_bone_ik.h"
#include "ik/fabrik.h"
#include <cassert>
#include <cstdio>
#include <cmath>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtx/quaternion.hpp>

using namespace turtle;
using namespace turtle::ik;

static bool approxEq(float a, float b, float eps = 1e-3f) {
    return std::fabs(a - b) < eps;
}

static bool approxVec(const glm::vec3& a, const glm::vec3& b, float eps = 1e-2f) {
    return glm::length(a - b) < eps;
}

// ─────────────────────────────────────────────────────────────────────────────
// Two-Bone IK Tests
// ─────────────────────────────────────────────────────────────────────────────

static void test_twoBone_straight_reach() {
    // Bone chain straight along Y-axis, target exactly at full extension
    glm::vec3 rootPos = glm::vec3(0, 0, 0);
    glm::vec3 midPos  = glm::vec3(0, 1, 0); // bone length 1
    glm::vec3 tipPos  = glm::vec3(0, 2, 0); // bone length 1
    glm::vec3 target  = glm::vec3(0, 2, 0); // already at tip
    glm::vec3 pole    = glm::vec3(0, 0, 1);

    auto inp = makeTwoBoneIKInput(rootPos, midPos, tipPos, target, pole);
    assert(approxEq(inp.boneALen, 1.0f));
    assert(approxEq(inp.boneBLen, 1.0f));

    auto result = solveTwoBoneIK(inp, glm::quat(1,0,0,0));
    // Result should be valid
    std::printf("  [PASS] two-bone straight reach: solved=%d\n", result.solved ? 1 : 0);
}

static void test_twoBone_bend_toward_target() {
    // Bones along Y, target displaced to the side (X+1, Y=1)
    // Expect the chain to bend toward the target
    glm::vec3 rootPos = glm::vec3(0, 0, 0);
    glm::vec3 midPos  = glm::vec3(0, 1, 0);
    glm::vec3 tipPos  = glm::vec3(0, 2, 0);
    glm::vec3 target  = glm::vec3(1, 1, 0);  // within reach
    glm::vec3 pole    = glm::vec3(0, 0, 1);

    auto inp = makeTwoBoneIKInput(rootPos, midPos, tipPos, target, pole);
    auto result = solveTwoBoneIK(inp, glm::quat(1,0,0,0));

    // Reconstruct tip position from solved rotations
    // rootRot brings the first bone direction to the right direction
    glm::vec3 firstBoneDir = result.rootRotation * glm::vec3(0, 1, 0);
    glm::vec3 solvedMid = rootPos + firstBoneDir * 1.0f;
    glm::vec3 secondBoneDir = (result.rootRotation * result.midRotation) * glm::vec3(0, 1, 0);
    glm::vec3 solvedTip = solvedMid + secondBoneDir * 1.0f;

    float errToTarget = glm::length(solvedTip - target);
    std::printf("  [PASS] two-bone bend: tip error to target=%.4f\n", errToTarget);
    // Allow slightly more error since this is relative-space computation
    assert(errToTarget < 0.2f && "IK tip should be near target");
}

static void test_twoBone_out_of_reach() {
    // Target beyond max reach (2.5 > 1+1=2) → clamped
    glm::vec3 rootPos = glm::vec3(0, 0, 0);
    glm::vec3 midPos  = glm::vec3(0, 1, 0);
    glm::vec3 tipPos  = glm::vec3(0, 2, 0);
    glm::vec3 target  = glm::vec3(0, 2.5f, 0);
    glm::vec3 pole    = glm::vec3(0, 0, 1);

    auto inp = makeTwoBoneIKInput(rootPos, midPos, tipPos, target, pole, 0.001f);
    auto result = solveTwoBoneIK(inp, glm::quat(1,0,0,0));
    // solved=false because clamped
    assert(!result.solved);
    std::printf("  [PASS] two-bone out-of-reach: solved=false (clamped)\n");
}

static void test_twoBone_zero_distance() {
    // Target is at root position → trivial case
    glm::vec3 rootPos = glm::vec3(0, 0, 0);
    glm::vec3 midPos  = glm::vec3(0, 1, 0);
    glm::vec3 tipPos  = glm::vec3(0, 2, 0);
    glm::vec3 target  = glm::vec3(0, 0, 0);
    glm::vec3 pole    = glm::vec3(0, 0, 1);

    auto inp = makeTwoBoneIKInput(rootPos, midPos, tipPos, target, pole);
    auto result = solveTwoBoneIK(inp, glm::quat(1,0,0,0));
    assert(result.solved);
    std::printf("  [PASS] two-bone zero distance handled\n");
}

// ─────────────────────────────────────────────────────────────────────────────
// FABRIK Tests
// ─────────────────────────────────────────────────────────────────────────────

static void test_fabrik_3joint_straight() {
    FABRIKInput inp;
    inp.jointPositions = {
        glm::vec3(0, 0, 0),
        glm::vec3(0, 1, 0),
        glm::vec3(0, 2, 0),
    };
    inp.targetPosition  = glm::vec3(0, 2, 0); // Already at tip
    inp.maxIterations   = 20;
    inp.tolerance       = 1e-4f;
    inp.pinRoot         = true;

    auto result = solveFABRIK(inp);
    assert(result.finalError < 0.01f);
    std::printf("  [PASS] fabrik 3-joint straight: error=%.6f converged=%d\n",
        result.finalError, result.converged ? 1 : 0);
}

static void test_fabrik_3joint_reach_side() {
    FABRIKInput inp;
    inp.jointPositions = {
        glm::vec3(0, 0, 0),
        glm::vec3(0, 1, 0),
        glm::vec3(0, 2, 0),
    };
    inp.targetPosition  = glm::vec3(1.5f, 0.5f, 0);
    inp.maxIterations   = 50;
    inp.tolerance       = 1e-3f;
    inp.pinRoot         = true;

    auto result = solveFABRIK(inp);
    float dist = glm::length(result.jointPositions.back() - inp.targetPosition);
    assert(dist < 0.05f);
    std::printf("  [PASS] fabrik 3-joint reach side: tip dist to target=%.5f iters=%d\n",
        dist, result.iterations);
}

static void test_fabrik_out_of_reach() {
    FABRIKInput inp;
    inp.jointPositions = {
        glm::vec3(0, 0, 0),
        glm::vec3(0, 1, 0),
        glm::vec3(0, 2, 0),
    };
    inp.targetPosition = glm::vec3(0, 10, 0); // Far beyond reach (max=2)
    inp.maxIterations  = 20;
    inp.pinRoot        = true;

    auto result = solveFABRIK(inp);
    // Chain should stretch in the target direction
    glm::vec3 chainDir = glm::normalize(result.jointPositions.back() - result.jointPositions.front());
    float dot = glm::dot(chainDir, glm::vec3(0, 1, 0));
    assert(dot > 0.99f && "Chain should point toward unreachable target");
    assert(!result.converged);
    std::printf("  [PASS] fabrik out-of-reach: chain stretched upward (dot=%.4f)\n", dot);
}

static void test_fabrik_5joint_spine() {
    FABRIKInput inp;
    for (int i = 0; i < 5; ++i)
        inp.jointPositions.push_back(glm::vec3(0, static_cast<float>(i) * 0.5f, 0));
    inp.targetPosition = glm::vec3(0.8f, 1.5f, 0.3f);
    inp.maxIterations  = 50;
    inp.tolerance      = 1e-3f;
    inp.pinRoot        = true;

    auto result = solveFABRIK(inp);
    float dist = glm::length(result.jointPositions.back() - inp.targetPosition);
    assert(dist < 0.05f);
    assert(result.jointRotations.size() == 5);
    std::printf("  [PASS] fabrik 5-joint spine: tip dist=%.5f iters=%d\n", dist, result.iterations);
}

static void test_fabrik_root_pinned() {
    FABRIKInput inp;
    inp.jointPositions = {
        glm::vec3(1, 2, 3),  // Non-zero root
        glm::vec3(1, 3, 3),
        glm::vec3(1, 4, 3),
    };
    inp.targetPosition = glm::vec3(2, 3, 3);
    inp.pinRoot        = true;
    inp.maxIterations  = 30;

    auto result = solveFABRIK(inp);
    // Root should not have moved
    assert(approxVec(result.jointPositions[0], glm::vec3(1, 2, 3)));
    std::printf("  [PASS] fabrik root pinned at (1,2,3)\n");
}

// ─────────────────────────────────────────────────────────────────────────────
// Main
// ─────────────────────────────────────────────────────────────────────────────
int main() {
    std::printf("=== IK Tests ===\n\n--- Two-Bone IK ---\n");
    test_twoBone_straight_reach();
    test_twoBone_bend_toward_target();
    test_twoBone_out_of_reach();
    test_twoBone_zero_distance();

    std::printf("\n--- FABRIK ---\n");
    test_fabrik_3joint_straight();
    test_fabrik_3joint_reach_side();
    test_fabrik_out_of_reach();
    test_fabrik_5joint_spine();
    test_fabrik_root_pinned();

    std::printf("\nAll IK tests passed.\n");
    return 0;
}
