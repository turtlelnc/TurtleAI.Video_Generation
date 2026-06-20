#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

namespace turtle {
namespace ik {

// ─────────────────────────────────────────────────────────────────────────────
// Two-Bone IK (Analytic Solution using Law of Cosines)
//
//  Solves a 2-bone chain: root → mid → tip
//  Returns rotations so that the tip reaches the target position.
// ─────────────────────────────────────────────────────────────────────────────

struct TwoBoneIKInput {
    glm::vec3 rootPos;      ///< World-space root joint position
    glm::vec3 midPos;       ///< World-space mid joint position (current)
    glm::vec3 tipPos;       ///< World-space tip joint position (current)
    glm::vec3 targetPos;    ///< Desired tip world-space position
    glm::vec3 poleVector;   ///< Hint direction for the "knee" (normalized preferred)
    float     boneALen;     ///< Length of bone root→mid
    float     boneBLen;     ///< Length of bone mid→tip
    float     tolerance;    ///< Snap-to threshold (target within tolerance → no solve)
};

struct TwoBoneIKResult {
    glm::quat rootRotation; ///< New rotation for root joint (local, relative to its parent)
    glm::quat midRotation;  ///< New rotation for mid  joint (local, relative to root)
    bool      solved;       ///< false if target is unreachable (clamped)
};

/// Solve Two-Bone IK analytically.
/// rootParentRot: world rotation of the root joint's parent (for local-space output).
TwoBoneIKResult solveTwoBoneIK(const TwoBoneIKInput& input,
                                const glm::quat& rootParentWorldRot) noexcept;

/// Convenience: build a TwoBoneIKInput with auto-computed bone lengths from positions.
TwoBoneIKInput makeTwoBoneIKInput(const glm::vec3& rootPos,
                                   const glm::vec3& midPos,
                                   const glm::vec3& tipPos,
                                   const glm::vec3& targetPos,
                                   const glm::vec3& poleVector,
                                   float tolerance = 0.001f) noexcept;

} // namespace ik
} // namespace turtle
