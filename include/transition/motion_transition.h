#pragma once

#include "gru_model.h"
#include "motion/motion_clip.h"
#include <vector>
#include <string>
#include <optional>

namespace turtle {
namespace transition {

// ─────────────────────────────────────────────────────────────────────────────
// Anomaly detection thresholds
// ─────────────────────────────────────────────────────────────────────────────
struct AnomalyConfig {
    float maxJointAngleDeg{ 170.0f };       ///< Max any joint rotation angle
    float maxRootDisplacementPerFrame{ 1.0f }; ///< Max root movement per frame (m)
    bool  enabled{ true };
};

// ─────────────────────────────────────────────────────────────────────────────
// Transition request
// ─────────────────────────────────────────────────────────────────────────────
struct TransitionRequest {
    const motion::MotionClip* fromClip{ nullptr };
    const motion::MotionClip* toClip{ nullptr };
    int   fromFrame{ -1 };  ///< -1 = last frame of fromClip
    int   toFrame{ 0 };     ///< First frame of toClip (usually 0)
    int   transitionFrames{ 15 }; ///< Desired transition length in frames
};

// ─────────────────────────────────────────────────────────────────────────────
// Transition result: generated in-between frames
// ─────────────────────────────────────────────────────────────────────────────
struct TransitionResult {
    std::vector<motion::PoseFrame> frames;
    bool usedGRU{ false };
    bool success{ false };
    std::string errorMessage;
};

// ─────────────────────────────────────────────────────────────────────────────
// Motion Transition Coordinator
// ─────────────────────────────────────────────────────────────────────────────
class MotionTransition {
public:
    MotionTransition() = default;

    /// Load GRU model weights. If loading fails, falls back to interpolation.
    bool loadModel(const std::string& modelPath) noexcept;
    bool hasModel() const noexcept { return m_gru.isLoaded(); }

    /// Set anomaly detection config
    void setAnomalyConfig(const AnomalyConfig& cfg) noexcept { m_anomalyConfig = cfg; }

    /// Generate transition frames between two clips.
    TransitionResult generate(const TransitionRequest& req) noexcept;

private:
    GRUModel                m_gru;
    SimpleInterpolationFallback m_fallback;
    AnomalyConfig           m_anomalyConfig;

    // Encode a PoseFrame into a flat 6D rotation vector
    std::vector<float> encodePose(const motion::PoseFrame& pose) const noexcept;

    // Decode flat 6D rotation vector back to PoseFrame
    motion::PoseFrame decodePose(const std::vector<float>& vec,
                                  int numJoints) const noexcept;

    // Validate a generated frame; return false if anomalous
    bool validateFrame(const motion::PoseFrame& frame,
                        const motion::PoseFrame& prevFrame) const noexcept;

    TransitionResult generateWithGRU(const TransitionRequest& req) noexcept;
    TransitionResult generateWithInterpolation(const TransitionRequest& req) noexcept;
};

} // namespace transition
} // namespace turtle
