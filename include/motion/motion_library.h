#pragma once

#include "motion_clip.h"
#include <unordered_map>
#include <vector>
#include <optional>
#include <functional>

namespace turtle {
namespace motion {

// ─────────────────────────────────────────────────────────────────────────────
// Motion Library: stores and retrieves MotionClips by ActionIntent
// ─────────────────────────────────────────────────────────────────────────────
class MotionLibrary {
public:
    MotionLibrary() = default;

    /// Register a clip. Multiple clips per intent are supported.
    void addClip(MotionClip clip) noexcept;

    /// Returns first matching clip for the given intent, or nullopt.
    const MotionClip* getClip(ActionIntent intent) const noexcept;

    /// Returns all clips for an intent
    std::vector<const MotionClip*> getClips(ActionIntent intent) const noexcept;

    /// Fallback: returns IDLE clip, or first registered clip, or nullptr
    const MotionClip* getFallback() const noexcept;

    bool empty() const noexcept { return m_clips.empty(); }

    /// Number of registered clips
    int count() const noexcept { return static_cast<int>(m_clips.size()); }

    /// Create a synthetic IDLE clip (single T-pose frame) as a default fallback
    static MotionClip makeSyntheticIdle(int numJoints, const std::vector<std::string>& jointNames) noexcept;

private:
    // Intent → vector of indices into m_clips
    std::unordered_map<uint8_t, std::vector<int>> m_index;
    std::vector<MotionClip> m_clips;
};

// ─────────────────────────────────────────────────────────────────────────────
// State Machine
// ─────────────────────────────────────────────────────────────────────────────
enum class TransitionState : uint8_t {
    STABLE,     ///< Playing a single clip
    BLENDING    ///< Mid-transition (used externally by transition module)
};

struct StateMachineOutput {
    const MotionClip* currentClip{ nullptr };
    const MotionClip* nextClip{ nullptr };    ///< non-null during transition
    float             blendFactor{ 0.0f };    ///< 0=current, 1=next
    float             clipTime{ 0.0f };       ///< Normalized [0,1] time in current clip
    ActionIntent      intent{ ActionIntent::IDLE };
    TransitionState   state{ TransitionState::STABLE };
};

class MotionStateMachine {
public:
    explicit MotionStateMachine(const MotionLibrary& library) noexcept;

    /// Request a transition to a new intent. Immediate if same intent.
    void requestIntent(ActionIntent intent) noexcept;

    /// Advance the state machine by one frame. Returns current output.
    StateMachineOutput update(float deltaTime) noexcept;

    ActionIntent currentIntent() const noexcept { return m_currentIntent; }
    ActionIntent pendingIntent() const noexcept { return m_pendingIntent; }

    /// Directly set clip time (for debug/scrubbing)
    void setClipTime(float t) noexcept { m_clipTime = t; }

    const MotionLibrary& library() const noexcept { return m_library; }

private:
    const MotionLibrary& m_library;
    ActionIntent         m_currentIntent{ ActionIntent::IDLE };
    ActionIntent         m_pendingIntent{ ActionIntent::IDLE };
    const MotionClip*    m_currentClip{ nullptr };
    const MotionClip*    m_nextClip{ nullptr };
    float                m_clipTime{ 0.0f };   ///< seconds
    bool                 m_transitioning{ false };

    void switchToClip(const MotionClip* clip) noexcept;
};

} // namespace motion
} // namespace turtle
