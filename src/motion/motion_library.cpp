#include "motion/motion_library.h"
#include <cstdio>

namespace turtle {
namespace motion {

// ─────────────────────────────────────────────────────────────────────────────
// MotionLibrary
// ─────────────────────────────────────────────────────────────────────────────
void MotionLibrary::addClip(MotionClip clip) noexcept {
    int idx = static_cast<int>(m_clips.size());
    uint8_t key = static_cast<uint8_t>(clip.intent);
    m_index[key].push_back(idx);
    m_clips.push_back(std::move(clip));
}

const MotionClip* MotionLibrary::getClip(ActionIntent intent) const noexcept {
    auto it = m_index.find(static_cast<uint8_t>(intent));
    if (it == m_index.end() || it->second.empty()) return getFallback();
    return &m_clips[it->second[0]];
}

std::vector<const MotionClip*> MotionLibrary::getClips(ActionIntent intent) const noexcept {
    std::vector<const MotionClip*> out;
    auto it = m_index.find(static_cast<uint8_t>(intent));
    if (it == m_index.end()) return out;
    for (int idx : it->second)
        out.push_back(&m_clips[idx]);
    return out;
}

const MotionClip* MotionLibrary::getFallback() const noexcept {
    // Prefer IDLE
    auto it = m_index.find(static_cast<uint8_t>(ActionIntent::IDLE));
    if (it != m_index.end() && !it->second.empty())
        return &m_clips[it->second[0]];
    // Any clip
    if (!m_clips.empty()) return &m_clips[0];
    return nullptr;
}

MotionClip MotionLibrary::makeSyntheticIdle(int numJoints,
                                             const std::vector<std::string>& jointNames) noexcept {
    MotionClip clip;
    clip.name   = "synthetic_idle";
    clip.intent = ActionIntent::IDLE;
    clip.fps    = 30.0f;
    clip.jointNames = jointNames;

    // Single T-pose frame: identity quaternions
    PoseFrame frame;
    frame.localRotations.assign(numJoints, glm::quat(1, 0, 0, 0));
    clip.frames.push_back(frame);
    // Duplicate a few frames so we have a minimal looping clip
    for (int i = 0; i < 29; ++i) clip.frames.push_back(frame);

    return clip;
}

// ─────────────────────────────────────────────────────────────────────────────
// MotionStateMachine
// ─────────────────────────────────────────────────────────────────────────────
MotionStateMachine::MotionStateMachine(const MotionLibrary& library) noexcept
    : m_library(library)
{
    m_currentClip = library.getFallback();
    if (m_currentClip) m_currentIntent = m_currentClip->intent;
    m_pendingIntent = m_currentIntent;
}

void MotionStateMachine::requestIntent(ActionIntent intent) noexcept {
    if (intent == m_currentIntent) return;
    m_pendingIntent = intent;
    m_nextClip = m_library.getClip(intent);
    if (!m_nextClip) {
        m_nextClip = m_library.getFallback();
    }
    m_transitioning = (m_nextClip != nullptr);
}

void MotionStateMachine::switchToClip(const MotionClip* clip) noexcept {
    m_currentClip   = clip;
    m_currentIntent = m_pendingIntent;
    m_clipTime      = 0.0f;
    m_nextClip      = nullptr;
    m_transitioning = false;
}

StateMachineOutput MotionStateMachine::update(float deltaTime) noexcept {
    StateMachineOutput out;

    // Immediate switch (no blending handled here; transition module does that)
    if (m_transitioning && m_nextClip) {
        switchToClip(m_nextClip);
    }

    // Advance clip time
    if (m_currentClip && !m_currentClip->empty()) {
        float duration = static_cast<float>(m_currentClip->numFrames()) / m_currentClip->fps;
        m_clipTime += deltaTime;
        // Loop
        if (m_clipTime > duration) m_clipTime = std::fmod(m_clipTime, duration);
    }

    out.currentClip  = m_currentClip;
    out.nextClip     = nullptr;
    out.blendFactor  = 0.0f;
    out.intent       = m_currentIntent;
    out.state        = TransitionState::STABLE;

    if (m_currentClip && !m_currentClip->empty()) {
        float duration = static_cast<float>(m_currentClip->numFrames()) / m_currentClip->fps;
        out.clipTime = (duration > 0.0f) ? (m_clipTime / duration) : 0.0f;
    }

    return out;
}

} // namespace motion
} // namespace turtle
