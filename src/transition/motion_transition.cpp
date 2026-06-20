#include "transition/motion_transition.h"
#include <cmath>
#include <algorithm>
#include <glm/gtc/quaternion.hpp>

namespace turtle {
namespace transition {

// ─────────────────────────────────────────────────────────────────────────────
// Encode PoseFrame to flat 6D rotation vector
// ─────────────────────────────────────────────────────────────────────────────
std::vector<float> MotionTransition::encodePose(const motion::PoseFrame& pose) const noexcept {
    std::vector<float> out;
    out.reserve(pose.localRotations.size() * 6);
    for (const glm::quat& q : pose.localRotations) {
        math::Rot6D r6 = math::quatToRot6D(q);
        auto arr = math::rot6DToArray(r6);
        out.insert(out.end(), arr.begin(), arr.end());
    }
    return out;
}

motion::PoseFrame MotionTransition::decodePose(const std::vector<float>& vec,
                                                 int numJoints) const noexcept {
    motion::PoseFrame frame;
    frame.localRotations.resize(numJoints, glm::quat(1, 0, 0, 0));

    int maxJoints = static_cast<int>(vec.size()) / 6;
    int N = std::min(numJoints, maxJoints);

    for (int i = 0; i < N; ++i) {
        std::array<float, 6> arr;
        for (int k = 0; k < 6; ++k) arr[k] = vec[i * 6 + k];
        math::Rot6D r6 = math::rot6DFromArray(arr);
        frame.localRotations[i] = math::rot6DToQuat(r6);
    }
    return frame;
}

// ─────────────────────────────────────────────────────────────────────────────
// Anomaly validation
// ─────────────────────────────────────────────────────────────────────────────
bool MotionTransition::validateFrame(const motion::PoseFrame& frame,
                                      const motion::PoseFrame& prevFrame) const noexcept {
    if (!m_anomalyConfig.enabled) return true;

    // Check joint angle magnitudes
    for (const glm::quat& q : frame.localRotations) {
        float angle = glm::degrees(2.0f * std::acos(std::abs(q.w)));
        if (angle > m_anomalyConfig.maxJointAngleDeg) return false;
    }

    // Check root displacement
    float disp = glm::length(frame.rootVelocity);
    if (disp > m_anomalyConfig.maxRootDisplacementPerFrame) return false;

    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Public API
// ─────────────────────────────────────────────────────────────────────────────
bool MotionTransition::loadModel(const std::string& modelPath) noexcept {
    return m_gru.loadFromFile(modelPath);
}

TransitionResult MotionTransition::generate(const TransitionRequest& req) noexcept {
    if (!req.fromClip || !req.toClip) {
        TransitionResult r;
        r.errorMessage = "Null clip in request";
        return r;
    }

    // Try GRU first if available
    if (m_gru.isLoaded()) {
        TransitionResult r = generateWithGRU(req);
        if (r.success) return r;
        // Fall through to interpolation
    }

    return generateWithInterpolation(req);
}

// ─────────────────────────────────────────────────────────────────────────────
// GRU-based generation
// ─────────────────────────────────────────────────────────────────────────────
TransitionResult MotionTransition::generateWithGRU(const TransitionRequest& req) noexcept {
    TransitionResult result;

    int fromFrame = req.fromFrame < 0
        ? req.fromClip->numFrames() - 1
        : std::min(req.fromFrame, req.fromClip->numFrames() - 1);
    int toFrame = std::min(req.toFrame, req.toClip->numFrames() - 1);

    const motion::PoseFrame& startPose = req.fromClip->frameAt(fromFrame);
    const motion::PoseFrame& endPose   = req.toClip->frameAt(toFrame);

    std::vector<float> startVec = encodePose(startPose);
    std::vector<float> endVec   = encodePose(endPose);

    int expectedInputSz = m_gru.inputSize();
    if (static_cast<int>(startVec.size()) * 2 != expectedInputSz) {
        // Model size mismatch — fall back
        result.errorMessage = "GRU input size mismatch";
        return result;
    }

    // Concatenate start+end as the conditioning input, feed for N steps
    std::vector<float> conditioning;
    conditioning.reserve(startVec.size() + endVec.size());
    conditioning.insert(conditioning.end(), startVec.begin(), startVec.end());
    conditioning.insert(conditioning.end(), endVec.begin(),   endVec.end());

    m_gru.resetHidden();
    int numJoints = req.fromClip->numJoints();

    motion::PoseFrame prevFrame = startPose;
    for (int i = 0; i < req.transitionFrames; ++i) {
        std::vector<float> out = m_gru.step(conditioning);
        if (out.empty()) { result.errorMessage = "GRU produced empty output"; return result; }

        motion::PoseFrame frame = decodePose(out, numJoints);
        // Interpolate root velocity
        float t = (req.transitionFrames > 1)
            ? static_cast<float>(i) / static_cast<float>(req.transitionFrames - 1)
            : 1.0f;
        frame.rootVelocity = glm::mix(startPose.rootVelocity, endPose.rootVelocity, t);

        if (!validateFrame(frame, prevFrame)) {
            result.errorMessage = "GRU output failed anomaly check at frame " + std::to_string(i);
            return result;
        }

        result.frames.push_back(frame);
        prevFrame = frame;
    }

    result.usedGRU = true;
    result.success = true;
    return result;
}

// ─────────────────────────────────────────────────────────────────────────────
// Linear-interpolation fallback
// ─────────────────────────────────────────────────────────────────────────────
TransitionResult MotionTransition::generateWithInterpolation(const TransitionRequest& req) noexcept {
    TransitionResult result;

    int fromFrame = req.fromFrame < 0
        ? req.fromClip->numFrames() - 1
        : std::min(req.fromFrame, req.fromClip->numFrames() - 1);
    int toFrame = std::min(req.toFrame, req.toClip->numFrames() - 1);

    const motion::PoseFrame& startPose = req.fromClip->frameAt(fromFrame);
    const motion::PoseFrame& endPose   = req.toClip->frameAt(toFrame);

    std::vector<float> startVec = encodePose(startPose);
    std::vector<float> endVec   = encodePose(endPose);

    auto interpFrames = m_fallback.interpolate(startVec, endVec, req.transitionFrames);

    int numJoints = std::min(req.fromClip->numJoints(), req.toClip->numJoints());
    result.frames.reserve(interpFrames.size());

    for (int i = 0; i < static_cast<int>(interpFrames.size()); ++i) {
        motion::PoseFrame frame = decodePose(interpFrames[i], numJoints);
        float t = (req.transitionFrames > 1)
            ? static_cast<float>(i) / static_cast<float>(req.transitionFrames - 1)
            : 1.0f;
        frame.rootVelocity = glm::mix(startPose.rootVelocity, endPose.rootVelocity, t);
        result.frames.push_back(frame);
    }

    result.usedGRU  = false;
    result.success  = true;
    return result;
}

} // namespace transition
} // namespace turtle
