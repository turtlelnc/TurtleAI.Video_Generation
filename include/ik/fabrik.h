#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <vector>
#include <optional>

namespace turtle {
namespace ik {

// ─────────────────────────────────────────────────────────────────────────────
// Optional joint angle constraints (cone constraint)
// ─────────────────────────────────────────────────────────────────────────────
struct JointConstraint {
    bool  enabled{ false };
    float coneAngleDeg{ 180.0f }; ///< Max deviation from rest direction (degrees)
    glm::vec3 restDir{ 0, 1, 0 }; ///< Rest direction in parent space
};

// ─────────────────────────────────────────────────────────────────────────────
// FABRIK Solver
// ─────────────────────────────────────────────────────────────────────────────
struct FABRIKInput {
    std::vector<glm::vec3>       jointPositions;   ///< World-space positions [0..N]
    glm::vec3                    targetPosition;   ///< Desired end-effector position
    std::vector<JointConstraint> constraints;      ///< Per-joint constraints (optional)
    float                        tolerance{ 1e-4f };   ///< Convergence distance
    int                          maxIterations{ 20 };
    bool                         pinRoot{ true };  ///< Keep root joint fixed
};

struct FABRIKResult {
    std::vector<glm::vec3> jointPositions; ///< Solved world-space positions
    std::vector<glm::quat> jointRotations; ///< Approximate joint rotations (world)
    int   iterations{ 0 };
    float finalError{ 0.0f };
    bool  converged{ false };
};

/// Run FABRIK solver. Returns solved positions and approximate world rotations.
FABRIKResult solveFABRIK(FABRIKInput input) noexcept;

/// Convert FABRIK world-space positions to local quaternion rotations.
/// parentWorldRots[i] is the world rotation of joint i's parent.
std::vector<glm::quat> fabrikPositionsToLocalRotations(
    const std::vector<glm::vec3>& positions,
    const std::vector<glm::quat>& parentWorldRotations) noexcept;

} // namespace ik
} // namespace turtle
