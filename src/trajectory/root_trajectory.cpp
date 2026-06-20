#include "trajectory/root_trajectory.h"
#include <cmath>
#include <algorithm>
#include <glm/gtx/quaternion.hpp>

namespace turtle {
namespace trajectory {

void RootTrajectory::setWaypoints(std::vector<Waypoint> wps) noexcept {
    m_wps = std::move(wps);
}

// ─────────────────────────────────────────────────────────────────────────────
// Catmull-Rom spline for positions
//   Uses phantom points by mirroring endpoints.
//   'segment' is 0-based, u in [0,1).
// ─────────────────────────────────────────────────────────────────────────────
glm::vec3 RootTrajectory::catmullRomPosition(int segment, float u) const noexcept {
    int n = static_cast<int>(m_wps.size());

    // Clamp indices with phantom extrapolation
    auto getPos = [&](int i) -> glm::vec3 {
        if (i < 0)   i = 0;
        if (i >= n)  i = n - 1;
        return m_wps[i].position;
    };

    glm::vec3 p0 = getPos(segment - 1);
    glm::vec3 p1 = getPos(segment);
    glm::vec3 p2 = getPos(segment + 1);
    glm::vec3 p3 = getPos(segment + 2);

    float u2 = u * u;
    float u3 = u2 * u;

    // Standard Catmull-Rom (alpha=0.5 centripetal variant would need re-param,
    // here we use uniform parameterization for simplicity)
    return 0.5f * ((2.0f * p1)
        + (-p0 + p2) * u
        + (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3) * u2
        + (-p0 + 3.0f * p1 - 3.0f * p2 + p3) * u3);
}

bool RootTrajectory::findSegment(float absTime, int& seg, float& localT) const noexcept {
    int n = static_cast<int>(m_wps.size());
    if (n < 2) return false;

    // Clamp to valid range
    float t0 = m_wps.front().time;
    float tN = m_wps.back().time;
    absTime = std::max(t0, std::min(tN, absTime));

    // Find which segment
    for (int i = 0; i < n - 1; ++i) {
        float ta = m_wps[i].time;
        float tb = m_wps[i + 1].time;
        if (absTime <= tb + 1e-6f) {
            float span = tb - ta;
            localT = (span > 1e-8f) ? (absTime - ta) / span : 0.0f;
            localT = std::max(0.0f, std::min(1.0f, localT));
            seg = i;
            return true;
        }
    }
    seg = n - 2;
    localT = 1.0f;
    return true;
}

TrajectoryFrame RootTrajectory::sampleAt(float t) const noexcept {
    TrajectoryFrame frame;
    frame.time = t;

    int seg = 0;
    float u = 0.0f;
    if (!findSegment(t, seg, u)) {
        // Return first waypoint
        if (!m_wps.empty()) {
            frame.position = m_wps[0].position;
            frame.orientation = glm::angleAxis(glm::radians(m_wps[0].yawDeg), glm::vec3(0,1,0));
        }
        return frame;
    }

    // Apply smoothstep easing per segment
    float us = smoothstep(u);

    // Position via Catmull-Rom
    frame.position = catmullRomPosition(seg, us);

    // Yaw: slerp between segment endpoints (shortest path)
    float yawA = m_wps[seg].yawDeg;
    float yawB = m_wps[seg + 1].yawDeg;

    // Wrap difference to [-180, 180]
    float diff = yawB - yawA;
    while (diff >  180.0f) diff -= 360.0f;
    while (diff < -180.0f) diff += 360.0f;
    float yaw = yawA + diff * us;

    frame.orientation = glm::angleAxis(glm::radians(yaw), glm::vec3(0, 1, 0));

    // Estimate speed by finite difference (~1 frame)
    constexpr float dt = 1.0f / 300.0f;
    int seg2 = 0; float u2 = 0.0f;
    findSegment(t + dt, seg2, u2);
    float u2s = smoothstep(u2);
    glm::vec3 nextPos = catmullRomPosition(seg2, u2s);
    frame.speed = glm::length(nextPos - frame.position) / dt;

    return frame;
}

std::vector<TrajectoryFrame> RootTrajectory::generate(float startTime, float endTime) const noexcept {
    if (m_wps.empty()) return {};
    if (endTime < 0.0f) endTime = m_wps.back().time;

    int numFrames = frameCount(startTime, endTime);
    std::vector<TrajectoryFrame> frames;
    frames.reserve(numFrames);

    float dt = 1.0f / m_fps;
    for (int i = 0; i < numFrames; ++i) {
        float t = startTime + i * dt;
        frames.push_back(sampleAt(t));
    }
    return frames;
}

int RootTrajectory::frameCount(float startTime, float endTime) const noexcept {
    if (endTime < 0.0f && !m_wps.empty()) endTime = m_wps.back().time;
    float duration = std::max(0.0f, endTime - startTime);
    return static_cast<int>(std::ceil(duration * m_fps)) + 1;
}

} // namespace trajectory
} // namespace turtle
