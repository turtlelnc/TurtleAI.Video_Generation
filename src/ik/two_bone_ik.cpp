#include "ik/two_bone_ik.h"
#include <glm/gtc/quaternion.hpp>
#include <glm/gtx/quaternion.hpp>
#include <cmath>
#include <algorithm>

namespace turtle {
namespace ik {

// ─────────────────────────────────────────────────────────────────────────────
// Helper: shortest-arc rotation quaternion from vector a to vector b
// ─────────────────────────────────────────────────────────────────────────────
static glm::quat rotationFromTo(glm::vec3 a, glm::vec3 b) noexcept {
    a = glm::normalize(a);
    b = glm::normalize(b);
    float d = glm::dot(a, b);
    if (d > 0.9999f) return glm::quat(1, 0, 0, 0);
    if (d < -0.9999f) {
        // 180-degree rotation: pick perpendicular axis
        glm::vec3 perp = glm::abs(a.x) < 0.9f
            ? glm::cross(a, glm::vec3(1, 0, 0))
            : glm::cross(a, glm::vec3(0, 1, 0));
        perp = glm::normalize(perp);
        return glm::angleAxis(glm::pi<float>(), perp);
    }
    glm::vec3 axis = glm::cross(a, b);
    float s = std::sqrt((1.0f + d) * 2.0f);
    float inv = 1.0f / s;
    return glm::normalize(glm::quat(s * 0.5f, axis.x * inv, axis.y * inv, axis.z * inv));
}

// ─────────────────────────────────────────────────────────────────────────────
// Two-Bone IK — Law of Cosines
//
// Given:
//   a = boneALen  (root → mid)
//   b = boneBLen  (mid  → tip)
//   c = distance(rootPos, targetPos)
//
// Law of cosines: c² = a² + b² - 2ab·cos(C)
//   where C is the angle at the mid joint (the "knee" angle).
//
// We compute:
//   cos(C) = (a² + b² - c²) / (2ab)     — angle at mid
//   cos(A) = (a² + c² - b²) / (2ac)     — angle at root
// ─────────────────────────────────────────────────────────────────────────────
TwoBoneIKResult solveTwoBoneIK(const TwoBoneIKInput& input,
                                const glm::quat& rootParentWorldRot) noexcept {
    TwoBoneIKResult result;
    result.solved = false;

    float a = input.boneALen;
    float b = input.boneBLen;

    glm::vec3 toTarget = input.targetPos - input.rootPos;
    float c = glm::length(toTarget);

    // Clamp target within reach
    bool clamped = false;
    if (c < input.tolerance) {
        // Target is basically at the root — keep current pose
        result.rootRotation = glm::quat(1,0,0,0);
        result.midRotation  = glm::quat(1,0,0,0);
        result.solved = true;
        return result;
    }

    float maxReach = a + b;
    if (c > maxReach - 1e-5f) {
        c = maxReach - 1e-5f;
        clamped = true;
    }
    if (c < std::abs(a - b) + 1e-5f) {
        c = std::abs(a - b) + 1e-5f;
        clamped = true;
    }

    // Law of cosines
    float cosA = (a * a + c * c - b * b) / (2.0f * a * c);
    float cosC = (a * a + b * b - c * c) / (2.0f * a * b);
    cosA = std::max(-1.0f, std::min(1.0f, cosA));
    cosC = std::max(-1.0f, std::min(1.0f, cosC));

    float angleA = std::acos(cosA); // root joint rotation angle
    float angleC = std::acos(cosC); // mid  joint rotation angle (in local space, supplement)

    // Direction from root to target
    glm::vec3 dirToTarget = glm::normalize(toTarget);

    // Pole vector: perpendicular component relative to dirToTarget
    glm::vec3 polePerp = input.poleVector
        - glm::dot(input.poleVector, dirToTarget) * dirToTarget;
    if (glm::length(polePerp) < 1e-5f) {
        // Degenerate pole — use world up
        glm::vec3 up = glm::vec3(0, 1, 0);
        polePerp = up - glm::dot(up, dirToTarget) * dirToTarget;
        if (glm::length(polePerp) < 1e-5f)
            polePerp = glm::vec3(0, 0, 1);
    }
    polePerp = glm::normalize(polePerp);

    // Mid joint direction in world space:
    // Rotate dirToTarget by angleA around the polePerp axis
    glm::quat rotA = glm::angleAxis(angleA, polePerp);
    glm::vec3 dirToMid = rotA * dirToTarget;

    // World-space mid position
    glm::vec3 midWorldPos = input.rootPos + dirToMid * a;

    // ── Root joint rotation ───────────────────────────────────────────────
    // Current direction root→mid in world space
    glm::vec3 curDirToMid = glm::normalize(input.midPos - input.rootPos);
    // We want to rotate curDirToMid to dirToMid
    glm::quat worldRootRot = rotationFromTo(curDirToMid, dirToMid);

    // Convert to local space (relative to parent)
    glm::quat invParent = glm::inverse(rootParentWorldRot);
    result.rootRotation = glm::normalize(invParent * worldRootRot);

    // ── Mid joint rotation ────────────────────────────────────────────────
    // After root rotation, mid is at midWorldPos.
    // We want tip to reach target from midWorldPos.
    glm::vec3 newDirMidToTip = glm::normalize(input.targetPos - midWorldPos);
    // Current (after root move) direction mid→tip
    glm::vec3 curMidToTip = glm::normalize(input.tipPos - input.midPos);
    // Apply same root rotation to curMidToTip to get rotated current
    glm::vec3 rotatedCurMidToTip = worldRootRot * curMidToTip;

    glm::quat worldMidRot = rotationFromTo(rotatedCurMidToTip, newDirMidToTip);

    // Mid joint local rotation: expressed in root joint's world frame
    glm::quat rootWorldRot = rootParentWorldRot * result.rootRotation;
    glm::quat invRoot = glm::inverse(rootWorldRot);
    result.midRotation = glm::normalize(invRoot * worldMidRot);

    result.solved = !clamped;
    return result;
}

TwoBoneIKInput makeTwoBoneIKInput(const glm::vec3& rootPos,
                                   const glm::vec3& midPos,
                                   const glm::vec3& tipPos,
                                   const glm::vec3& targetPos,
                                   const glm::vec3& poleVector,
                                   float tolerance) noexcept {
    TwoBoneIKInput input;
    input.rootPos   = rootPos;
    input.midPos    = midPos;
    input.tipPos    = tipPos;
    input.targetPos = targetPos;
    input.poleVector = poleVector;
    input.boneALen  = glm::length(midPos - rootPos);
    input.boneBLen  = glm::length(tipPos - midPos);
    input.tolerance = tolerance;
    return input;
}

} // namespace ik
} // namespace turtle
