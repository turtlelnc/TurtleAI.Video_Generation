#include "ik/fabrik.h"
#include <cmath>
#include <algorithm>
#include <glm/gtx/quaternion.hpp>

namespace turtle {
namespace ik {

// ─────────────────────────────────────────────────────────────────────────────
// Cone constraint helper
// ─────────────────────────────────────────────────────────────────────────────
static glm::vec3 applyConeConstraint(const glm::vec3& dir,
                                      const JointConstraint& c,
                                      const glm::mat3& parentFrame) noexcept {
    if (!c.enabled) return dir;
    // Transform rest direction to world space
    glm::vec3 restWorld = glm::normalize(parentFrame * c.restDir);
    float cosLimit = std::cos(glm::radians(c.coneAngleDeg));
    float d = glm::dot(glm::normalize(dir), restWorld);
    if (d >= cosLimit) return dir; // within cone

    // Project dir onto the cone surface
    glm::vec3 n = glm::normalize(dir);
    // Decompose into along restWorld and perpendicular
    glm::vec3 along = glm::dot(n, restWorld) * restWorld;
    glm::vec3 perp  = n - along;
    float perpLen = glm::length(perp);
    if (perpLen < 1e-8f) {
        // dir is anti-parallel to rest — pick any perpendicular
        return restWorld;
    }
    glm::vec3 perpNorm = perp / perpLen;
    // Cone surface direction
    float sinLimit = std::sqrt(1.0f - cosLimit * cosLimit);
    glm::vec3 clamped = cosLimit * restWorld + sinLimit * perpNorm;
    return glm::normalize(clamped) * glm::length(dir);
}

// ─────────────────────────────────────────────────────────────────────────────
// FABRIK
// ─────────────────────────────────────────────────────────────────────────────
FABRIKResult solveFABRIK(FABRIKInput input) noexcept {
    FABRIKResult result;
    int n = static_cast<int>(input.jointPositions.size());
    if (n < 2) {
        result.jointPositions = input.jointPositions;
        return result;
    }

    // Precompute bone lengths
    std::vector<float> lengths(n - 1);
    float totalLen = 0.0f;
    for (int i = 0; i < n - 1; ++i) {
        lengths[i] = glm::length(input.jointPositions[i + 1] - input.jointPositions[i]);
        totalLen += lengths[i];
    }

    glm::vec3 origin = input.jointPositions[0];
    std::vector<glm::vec3>& pos = input.jointPositions; // work in-place

    float distToTarget = glm::length(input.targetPosition - origin);

    // Check reachability
    if (distToTarget > totalLen) {
        // Stretch chain toward target
        glm::vec3 dir = glm::normalize(input.targetPosition - origin);
        for (int i = 1; i < n; ++i) {
            pos[i] = pos[i - 1] + dir * lengths[i - 1];
        }
        result.jointPositions = pos;
        result.finalError = glm::length(pos[n-1] - input.targetPosition);
        result.converged  = false;
        result.iterations = 1;
        // Approximate rotations
        result.jointRotations.resize(n, glm::quat(1,0,0,0));
        return result;
    }

    // Iterative FABRIK
    for (int iter = 0; iter < input.maxIterations; ++iter) {
        // ── Forward pass (tip → root) ─────────────────────────────────────
        pos[n - 1] = input.targetPosition;
        for (int i = n - 2; i >= 0; --i) {
            glm::vec3 dir = glm::normalize(pos[i] - pos[i + 1]);
            pos[i] = pos[i + 1] + dir * lengths[i];
        }

        // ── Backward pass (root → tip) ────────────────────────────────────
        if (input.pinRoot) pos[0] = origin;
        for (int i = 0; i < n - 1; ++i) {
            glm::vec3 dir = glm::normalize(pos[i + 1] - pos[i]);

            // Apply cone constraint if present
            if (i < static_cast<int>(input.constraints.size())) {
                // Build approximate parent frame from direction of previous bone
                glm::mat3 parentFrame(1.0f);
                if (i > 0) {
                    glm::vec3 prevDir = glm::normalize(pos[i] - pos[i-1]);
                    glm::vec3 side = glm::abs(prevDir.y) < 0.9f
                        ? glm::normalize(glm::cross(prevDir, glm::vec3(0,1,0)))
                        : glm::normalize(glm::cross(prevDir, glm::vec3(1,0,0)));
                    glm::vec3 up = glm::cross(side, prevDir);
                    parentFrame = glm::mat3(side, up, prevDir);
                }
                dir = glm::normalize(applyConeConstraint(dir, input.constraints[i], parentFrame));
            }

            pos[i + 1] = pos[i] + dir * lengths[i];
        }

        float err = glm::length(pos[n - 1] - input.targetPosition);
        ++result.iterations;
        if (err <= input.tolerance) {
            result.converged  = true;
            result.finalError = err;
            break;
        }
        result.finalError = err;
    }

    result.jointPositions = pos;

    // ── Compute approximate world-space rotations ─────────────────────────
    result.jointRotations.resize(n, glm::quat(1,0,0,0));
    for (int i = 0; i < n - 1; ++i) {
        glm::vec3 boneDir = glm::normalize(pos[i + 1] - pos[i]);
        // Rotate from world +Y to boneDir
        glm::vec3 refDir(0, 1, 0);
        float dot = glm::dot(refDir, boneDir);
        if (dot > 0.9999f) {
            result.jointRotations[i] = glm::quat(1, 0, 0, 0);
        } else if (dot < -0.9999f) {
            result.jointRotations[i] = glm::angleAxis(glm::pi<float>(), glm::vec3(1,0,0));
        } else {
            glm::vec3 axis = glm::normalize(glm::cross(refDir, boneDir));
            float angle = std::acos(dot);
            result.jointRotations[i] = glm::angleAxis(angle, axis);
        }
    }

    return result;
}

std::vector<glm::quat> fabrikPositionsToLocalRotations(
    const std::vector<glm::vec3>& positions,
    const std::vector<glm::quat>& parentWorldRotations) noexcept
{
    int n = static_cast<int>(positions.size());
    std::vector<glm::quat> local(n, glm::quat(1,0,0,0));

    for (int i = 0; i < n - 1; ++i) {
        glm::vec3 boneDir = glm::normalize(positions[i + 1] - positions[i]);
        glm::vec3 refDir  = glm::vec3(0, 1, 0); // rest bone direction in local space
        glm::vec3 worldRef = (i < static_cast<int>(parentWorldRotations.size()))
            ? parentWorldRotations[i] * refDir
            : refDir;

        float d = glm::dot(glm::normalize(worldRef), boneDir);
        d = std::max(-1.0f, std::min(1.0f, d));
        if (d > 0.9999f) {
            local[i] = glm::quat(1,0,0,0);
        } else if (d < -0.9999f) {
            glm::vec3 perp = glm::abs(worldRef.x) < 0.9f
                ? glm::cross(worldRef, glm::vec3(1,0,0))
                : glm::cross(worldRef, glm::vec3(0,1,0));
            local[i] = glm::angleAxis(glm::pi<float>(), glm::normalize(perp));
        } else {
            glm::vec3 axis = glm::normalize(glm::cross(worldRef, boneDir));
            float angle = std::acos(d);
            glm::quat worldRot = glm::angleAxis(angle, axis);
            if (i < static_cast<int>(parentWorldRotations.size())) {
                local[i] = glm::inverse(parentWorldRotations[i]) * worldRot;
            } else {
                local[i] = worldRot;
            }
        }
        local[i] = glm::normalize(local[i]);
    }

    return local;
}

} // namespace ik
} // namespace turtle
