#include "pipeline/world_model_pipeline.h"
#include <algorithm>
#include <cstdio>
#include <glm/gtx/quaternion.hpp>

namespace turtle {
namespace pipeline {

WorldModelPipeline::WorldModelPipeline(PipelineConfig cfg) noexcept
    : m_cfg(std::move(cfg))
{
    m_trajectory.setFPS(m_cfg.fps);
    if (m_cfg.enableTransitionModel && !m_cfg.gruModelPath.empty()) {
        m_transition.loadModel(m_cfg.gruModelPath);
    }
}

void WorldModelPipeline::setSkeletonParents(const std::vector<int>& parents) noexcept {
    m_parents = parents;
}

void WorldModelPipeline::setSkeletonOffsets(const std::vector<glm::vec3>& offsets) noexcept {
    m_offsets = offsets;
}

void WorldModelPipeline::setJointNames(const std::vector<std::string>& names) noexcept {
    m_jointNames = names;
}

// ─────────────────────────────────────────────────────────────────────────────
// Forward Kinematics
// ─────────────────────────────────────────────────────────────────────────────
void WorldModelPipeline::forwardKinematics(
    const std::vector<glm::quat>& localRots,
    const glm::vec3& rootPos,
    const glm::quat& rootOri,
    std::vector<glm::mat4>& globalOut) const noexcept
{
    int n = static_cast<int>(m_parents.size());
    if (n == 0) return;
    globalOut.resize(n, glm::mat4(1.0f));

    for (int i = 0; i < n; ++i) {
        glm::vec3 offset = (i < static_cast<int>(m_offsets.size())) ? m_offsets[i] : glm::vec3(0);
        glm::quat rot    = (i < static_cast<int>(localRots.size())) ? localRots[i] : glm::quat(1,0,0,0);

        glm::mat4 localMat = glm::translate(glm::mat4(1.0f), offset) * glm::mat4_cast(rot);

        if (m_parents[i] < 0) {
            // Root: apply world root transform
            glm::mat4 rootMat = glm::translate(glm::mat4(1.0f), rootPos) * glm::mat4_cast(rootOri);
            globalOut[i] = rootMat * localMat;
        } else {
            globalOut[i] = globalOut[m_parents[i]] * localMat;
        }
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// IK Application
// ─────────────────────────────────────────────────────────────────────────────
void WorldModelPipeline::applyIK(
    std::vector<glm::quat>& localRots,
    const glm::vec3& rootPos,
    const glm::quat& rootOri) noexcept
{
    if (!m_cfg.enableIK || m_ikTargets.empty()) return;
    if (m_parents.empty()) return;

    // Compute current global transforms
    std::vector<glm::mat4> globals;
    forwardKinematics(localRots, rootPos, rootOri, globals);

    for (const IKTarget& target : m_ikTargets) {
        if (!target.enabled) continue;

        // Find joint index by name
        auto it = std::find(m_jointNames.begin(), m_jointNames.end(), target.jointName);
        if (it == m_jointNames.end()) continue;
        int tipIdx = static_cast<int>(it - m_jointNames.begin());
        if (m_parents[tipIdx] < 0) continue;

        int midIdx  = m_parents[tipIdx];
        if (m_parents[midIdx] < 0) continue;
        int rootIdx = m_parents[midIdx];

        // Extract world positions
        glm::vec3 rootJPos = glm::vec3(globals[rootIdx][3]);
        glm::vec3 midJPos  = glm::vec3(globals[midIdx][3]);
        glm::vec3 tipJPos  = glm::vec3(globals[tipIdx][3]);

        // Default pole vector: world up offset slightly forward
        glm::vec3 pole = glm::normalize(glm::vec3(0, 1, 0.1f));

        ik::TwoBoneIKInput ikIn = ik::makeTwoBoneIKInput(
            rootJPos, midJPos, tipJPos, target.worldTarget, pole);

        // Parent world rotation for the IK root
        glm::quat parentWorldRot(1, 0, 0, 0);
        int rootParentIdx = m_parents[rootIdx];
        if (rootParentIdx >= 0 && rootParentIdx < static_cast<int>(globals.size())) {
            parentWorldRot = glm::quat_cast(globals[rootParentIdx]);
        } else {
            parentWorldRot = rootOri;
        }

        ik::TwoBoneIKResult ikOut = ik::solveTwoBoneIK(ikIn, parentWorldRot);

        if (rootIdx < static_cast<int>(localRots.size()))
            localRots[rootIdx] = localRots[rootIdx] * ikOut.rootRotation;
        if (midIdx < static_cast<int>(localRots.size()))
            localRots[midIdx]  = localRots[midIdx]  * ikOut.midRotation;
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// Intent lookup
// ─────────────────────────────────────────────────────────────────────────────
motion::ActionIntent WorldModelPipeline::intentAt(
    float time, const std::vector<PipelineIntent>& intents) const noexcept
{
    motion::ActionIntent result = motion::ActionIntent::IDLE;
    for (const auto& pi : intents) {
        if (pi.time <= time) result = pi.intent;
        else break;
    }
    return result;
}

// ─────────────────────────────────────────────────────────────────────────────
// Main pipeline run
// ─────────────────────────────────────────────────────────────────────────────
std::vector<SkeletonFrame> WorldModelPipeline::run(
    const std::vector<trajectory::Waypoint>& waypoints,
    const std::vector<PipelineIntent>& intents) noexcept
{
    std::vector<SkeletonFrame> output;
    if (waypoints.size() < 2) return output;

    // 1. Generate root trajectory
    m_trajectory.setFPS(m_cfg.fps);
    m_trajectory.setWaypoints(
        std::vector<trajectory::Waypoint>(waypoints.begin(), waypoints.end()));

    auto trajFrames = m_trajectory.generate();
    if (trajFrames.empty()) return output;

    output.reserve(trajFrames.size());

    // 2. Set up state machine
    motion::MotionStateMachine* stateMachine = nullptr;
    std::unique_ptr<motion::MotionStateMachine> smOwned;
    if (m_library) {
        smOwned = std::make_unique<motion::MotionStateMachine>(*m_library);
        stateMachine = smOwned.get();
    }

    float dt = 1.0f / m_cfg.fps;
    motion::ActionIntent prevIntent = motion::ActionIntent::IDLE;
    const motion::MotionClip* prevClip = nullptr;
    int transitionCountdown = 0;

    // Pre-generate a buffer of transition frames when intent changes
    std::vector<motion::PoseFrame> transitionBuffer;
    int transitionBufferIdx = 0;

    for (int fi = 0; fi < static_cast<int>(trajFrames.size()); ++fi) {
        const trajectory::TrajectoryFrame& traj = trajFrames[fi];
        motion::ActionIntent intent = intentAt(traj.time, intents);

        // Detect intent change → generate transition
        if (stateMachine && intent != prevIntent) {
            stateMachine->requestIntent(intent);

            if (m_cfg.enableTransitionModel && prevClip) {
                const motion::MotionClip* nextClip = m_library->getClip(intent);
                if (nextClip && nextClip != prevClip) {
                    transition::TransitionRequest req;
                    req.fromClip        = prevClip;
                    req.toClip          = nextClip;
                    req.transitionFrames = m_cfg.transitionFrames;
                    auto tres = m_transition.generate(req);
                    if (tres.success) {
                        transitionBuffer    = std::move(tres.frames);
                        transitionBufferIdx = 0;
                        transitionCountdown = static_cast<int>(transitionBuffer.size());
                    }
                }
            }
            prevIntent = intent;
        }

        // 3. Get current pose
        motion::PoseFrame pose;

        if (transitionCountdown > 0 && !transitionBuffer.empty()) {
            pose = transitionBuffer[transitionBufferIdx++];
            --transitionCountdown;
        } else if (stateMachine) {
            auto smOut = stateMachine->update(dt);
            prevClip = smOut.currentClip;
            if (smOut.currentClip && !smOut.currentClip->empty()) {
                pose = smOut.currentClip->sampleLerp(smOut.clipTime);
            }
        } else if (m_library) {
            const motion::MotionClip* clip = m_library->getClip(intent);
            if (clip && !clip->empty()) {
                float clipT = std::fmod(traj.time * clip->fps, static_cast<float>(clip->numFrames()))
                              / static_cast<float>(clip->numFrames());
                pose = clip->sampleLerp(clipT);
            }
        }

        // 4. Apply IK
        applyIK(pose.localRotations, traj.position, traj.orientation);

        // 5. Forward kinematics
        SkeletonFrame frame;
        frame.time           = traj.time;
        frame.rootPosition   = traj.position;
        frame.rootOrientation = traj.orientation;
        frame.localRotations = pose.localRotations;
        frame.intent         = intent;

        forwardKinematics(pose.localRotations, traj.position, traj.orientation,
                          frame.globalTransforms);

        output.push_back(std::move(frame));
    }

    return output;
}

} // namespace pipeline
} // namespace turtle
