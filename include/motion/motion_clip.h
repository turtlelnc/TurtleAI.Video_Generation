#pragma once

#include "math/rotation.h"
#include "bvh/bvh_loader.h"
#include <string>
#include <vector>
#include <cstdint>

namespace turtle {
namespace motion {

// ─────────────────────────────────────────────────────────────────────────────
// Action Intent enumeration
// ─────────────────────────────────────────────────────────────────────────────
enum class ActionIntent : uint8_t {
    IDLE        = 0,
    WALK        = 1,
    RUN         = 2,
    TURN_LEFT   = 3,
    TURN_RIGHT  = 4,
    JUMP        = 5,
    DANCE       = 6,
    FIGHT       = 7,
    COUNT       = 8
};

inline const char* actionIntentName(ActionIntent a) noexcept {
    switch (a) {
        case ActionIntent::IDLE:        return "IDLE";
        case ActionIntent::WALK:        return "WALK";
        case ActionIntent::RUN:         return "RUN";
        case ActionIntent::TURN_LEFT:   return "TURN_LEFT";
        case ActionIntent::TURN_RIGHT:  return "TURN_RIGHT";
        case ActionIntent::JUMP:        return "JUMP";
        case ActionIntent::DANCE:       return "DANCE";
        case ActionIntent::FIGHT:       return "FIGHT";
        default:                        return "UNKNOWN";
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// Per-frame skeleton pose (local rotations relative to root)
// ─────────────────────────────────────────────────────────────────────────────
struct PoseFrame {
    std::vector<glm::quat> localRotations; ///< One per joint
    glm::vec3              rootVelocity{ 0.0f }; ///< Local-space root delta per frame
    float                  rootAngularVel{ 0.0f }; ///< Yaw rate (deg/frame)
};

// ─────────────────────────────────────────────────────────────────────────────
// Motion Clip
// ─────────────────────────────────────────────────────────────────────────────
struct MotionClip {
    std::string            name;
    ActionIntent           intent{ ActionIntent::IDLE };
    float                  fps{ 30.0f };
    std::vector<PoseFrame> frames;
    std::vector<std::string> jointNames; ///< Shared skeleton definition

    int numFrames() const noexcept { return static_cast<int>(frames.size()); }
    int numJoints() const noexcept { return static_cast<int>(jointNames.size()); }
    bool empty()    const noexcept { return frames.empty(); }

    /// Get a pose frame, clamped to valid range
    const PoseFrame& frameAt(int idx) const noexcept {
        if (frames.empty()) { static PoseFrame dummy; return dummy; }
        idx = std::max(0, std::min(static_cast<int>(frames.size()) - 1, idx));
        return frames[idx];
    }

    /// Sample with linear interpolation between frames
    PoseFrame sampleLerp(float t) const noexcept {
        if (frames.empty()) return {};
        float scaledT = t * (static_cast<float>(frames.size()) - 1.0f);
        int   f0 = static_cast<int>(scaledT);
        float u  = scaledT - static_cast<float>(f0);
        int   f1 = std::min(f0 + 1, static_cast<int>(frames.size()) - 1);
        f0 = std::max(0, std::min(f0, static_cast<int>(frames.size()) - 1));

        const PoseFrame& a = frames[f0];
        const PoseFrame& b = frames[f1];

        PoseFrame out;
        out.rootVelocity   = glm::mix(a.rootVelocity, b.rootVelocity, u);
        out.rootAngularVel = a.rootAngularVel + (b.rootAngularVel - a.rootAngularVel) * u;

        int n = static_cast<int>(a.localRotations.size());
        out.localRotations.resize(n);
        for (int i = 0; i < n; ++i) {
            out.localRotations[i] = glm::slerp(a.localRotations[i], b.localRotations[i], u);
        }
        return out;
    }
};

// ─────────────────────────────────────────────────────────────────────────────
// Conversion: BVHData → MotionClip
// ─────────────────────────────────────────────────────────────────────────────
inline MotionClip motionClipFromBVH(const bvh::BVHData& bvhData,
                                     const std::string&  clipName,
                                     ActionIntent        intent,
                                     int startFrame = 0,
                                     int endFrame   = -1) noexcept {
    MotionClip clip;
    clip.name   = clipName;
    clip.intent = intent;
    clip.fps    = static_cast<float>(1.0 / bvhData.frameTime);

    // Collect non-end-site joints
    for (const auto& j : bvhData.joints) {
        if (!j.isEndSite)
            clip.jointNames.push_back(j.name);
    }

    int numBVHJoints = static_cast<int>(bvhData.joints.size());
    int numClipJoints = static_cast<int>(clip.jointNames.size());

    int totalFrames = static_cast<int>(bvhData.frames.size());
    if (endFrame < 0) endFrame = totalFrames - 1;
    startFrame = std::max(0, startFrame);
    endFrame   = std::min(endFrame, totalFrames - 1);

    clip.frames.reserve(endFrame - startFrame + 1);

    for (int fi = startFrame; fi <= endFrame; ++fi) {
        const bvh::BVHFrame& bf = bvhData.frames[fi];
        PoseFrame pf;

        // Map BVH joint rotations to clip joints (skip end-sites)
        pf.localRotations.reserve(numClipJoints);
        int clipIdx = 0;
        for (int ji = 0; ji < numBVHJoints; ++ji) {
            if (bvhData.joints[ji].isEndSite) continue;
            pf.localRotations.push_back(bf.jointRotations[ji]);
            ++clipIdx;
        }

        // Root velocity from consecutive frames
        if (fi > startFrame && fi - 1 < totalFrames) {
            glm::vec3 prevPos = bvhData.frames[fi - 1].rootPosition;
            glm::vec3 currPos = bf.rootPosition;
            pf.rootVelocity = currPos - prevPos;
        }

        clip.frames.push_back(std::move(pf));
    }

    return clip;
}

} // namespace motion
} // namespace turtle
