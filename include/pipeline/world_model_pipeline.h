#pragma once

#include "trajectory/root_trajectory.h"
#include "motion/motion_library.h"
#include "transition/motion_transition.h"
#include "ik/two_bone_ik.h"
#include "math/rotation.h"
#include <vector>
#include <string>
#include <functional>

namespace turtle {
namespace pipeline {

// ─────────────────────────────────────────────────────────────────────────────
// Per-frame pipeline input (one entry per time step)
// ─────────────────────────────────────────────────────────────────────────────
struct PipelineIntent {
    float                time{ 0.0f };           ///< Timestamp (seconds)
    motion::ActionIntent intent{ motion::ActionIntent::IDLE };
};

// ─────────────────────────────────────────────────────────────────────────────
// Output: complete skeleton pose for one frame
// ─────────────────────────────────────────────────────────────────────────────
struct SkeletonFrame {
    float                        time{ 0.0f };
    glm::vec3                    rootPosition{ 0.0f };
    glm::quat                    rootOrientation{ 1, 0, 0, 0 };
    std::vector<glm::mat4>       globalTransforms; ///< World-space bone matrices
    std::vector<glm::quat>       localRotations;   ///< Local joint rotations
    motion::ActionIntent         intent{ motion::ActionIntent::IDLE };
};

// ─────────────────────────────────────────────────────────────────────────────
// IK Target (e.g., foot plant)
// ─────────────────────────────────────────────────────────────────────────────
struct IKTarget {
    std::string jointName;      ///< End-effector joint name
    glm::vec3   worldTarget;    ///< Desired world position
    bool        enabled{ false };
};

// ─────────────────────────────────────────────────────────────────────────────
// Pipeline Configuration
// ─────────────────────────────────────────────────────────────────────────────
struct PipelineConfig {
    float fps{ 30.0f };
    int   transitionFrames{ 12 };
    bool  enableIK{ true };
    bool  enableTransitionModel{ true };
    std::string gruModelPath;    ///< Optional GRU weights file
};

// ─────────────────────────────────────────────────────────────────────────────
// World Model Pipeline
// ─────────────────────────────────────────────────────────────────────────────
class WorldModelPipeline {
public:
    explicit WorldModelPipeline(PipelineConfig cfg = {}) noexcept;

    // ── Setup ─────────────────────────────────────────────────────────────
    void setConfig(const PipelineConfig& cfg) noexcept { m_cfg = cfg; }
    void setMotionLibrary(motion::MotionLibrary* library) noexcept { m_library = library; }

    /// Set the skeleton joint parent array (index → parent index, -1 for root)
    void setSkeletonParents(const std::vector<int>& parents) noexcept;
    void setSkeletonOffsets(const std::vector<glm::vec3>& offsets) noexcept;
    void setJointNames(const std::vector<std::string>& names) noexcept;

    /// Set IK targets (optional)
    void setIKTargets(const std::vector<IKTarget>& targets) noexcept { m_ikTargets = targets; }

    // ── Main run ──────────────────────────────────────────────────────────
    /// Run the full pipeline.
    /// waypoints: sparse path waypoints
    /// intents:   per-timestamp action intents (sorted by time)
    /// Returns: one SkeletonFrame per output frame
    std::vector<SkeletonFrame> run(
        const std::vector<trajectory::Waypoint>& waypoints,
        const std::vector<PipelineIntent>&        intents) noexcept;

    // ── Per-module access (for debugging) ─────────────────────────────────
    const trajectory::RootTrajectory& trajectoryModel() const noexcept { return m_trajectory; }
    transition::MotionTransition&     transitionModel() noexcept { return m_transition; }

private:
    PipelineConfig                  m_cfg;
    trajectory::RootTrajectory      m_trajectory;
    motion::MotionLibrary*          m_library{ nullptr };
    transition::MotionTransition    m_transition;

    std::vector<int>        m_parents;
    std::vector<glm::vec3>  m_offsets;
    std::vector<std::string> m_jointNames;
    std::vector<IKTarget>   m_ikTargets;

    // ── Internal steps ────────────────────────────────────────────────────

    /// Compute forward kinematics: local rotations → global transforms
    void forwardKinematics(const std::vector<glm::quat>& localRots,
                            const glm::vec3& rootPos,
                            const glm::quat& rootOri,
                            std::vector<glm::mat4>& globalOut) const noexcept;

    /// Apply IK corrections to local rotations
    void applyIK(std::vector<glm::quat>& localRots,
                  const glm::vec3& rootPos,
                  const glm::quat& rootOri) noexcept;

    /// Lookup action intent at a given time
    motion::ActionIntent intentAt(float time,
                                   const std::vector<PipelineIntent>& intents) const noexcept;
};

} // namespace pipeline
} // namespace turtle
