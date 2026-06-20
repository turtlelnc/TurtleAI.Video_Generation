#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <vector>
#include <cstdint>

namespace turtle {
namespace trajectory {

// ─────────────────────────────────────────────────────────────────────────────
// Input sparse waypoint
// ─────────────────────────────────────────────────────────────────────────────
struct Waypoint {
    glm::vec3 position{ 0.0f }; ///< World-space XZ position (Y=0 unless terrain)
    float     yawDeg{ 0.0f };   ///< Character facing direction in degrees
    float     time{ 0.0f };     ///< Absolute time (seconds) to reach this waypoint
};

// ─────────────────────────────────────────────────────────────────────────────
// Output per-frame pose
// ─────────────────────────────────────────────────────────────────────────────
struct TrajectoryFrame {
    glm::vec3 position{ 0.0f };        ///< Interpolated world-space position
    glm::quat orientation{ 1,0,0,0 };  ///< Facing direction as quaternion
    float     speed{ 0.0f };           ///< Estimated linear speed (m/s)
    float     time{ 0.0f };            ///< Frame timestamp (seconds)
};

// ─────────────────────────────────────────────────────────────────────────────
// Root Trajectory Model
//   Uses Catmull-Rom spline for position and shortest-path slerp for yaw.
//   A smooth ease-in/out speed curve is applied per segment.
// ─────────────────────────────────────────────────────────────────────────────
class RootTrajectory {
public:
    RootTrajectory() = default;

    /// Set target frame rate (default: 30)
    void setFPS(float fps) noexcept { m_fps = fps; }
    float fps() const noexcept { return m_fps; }

    /// Set waypoints (must be at least 2; waypoints must be in ascending time order)
    void setWaypoints(std::vector<Waypoint> wps) noexcept;

    /// Generate all frames between [startTime, endTime].
    /// If endTime < 0 uses the last waypoint's time.
    std::vector<TrajectoryFrame> generate(float startTime = 0.0f,
                                           float endTime   = -1.0f) const noexcept;

    /// Sample a single point at any arbitrary time
    TrajectoryFrame sampleAt(float t) const noexcept;

    int frameCount(float startTime = 0.0f, float endTime = -1.0f) const noexcept;

private:
    float                  m_fps{ 30.0f };
    std::vector<Waypoint>  m_wps;

    // Catmull-Rom interpolation for positions
    glm::vec3 catmullRomPosition(int segment, float u) const noexcept;

    // Per-segment ease-in/ease-out parameter (smoothstep)
    static float smoothstep(float t) noexcept { return t * t * (3.0f - 2.0f * t); }

    // Find segment index and local t for a given absolute time
    bool findSegment(float absTime, int& seg, float& localT) const noexcept;
};

} // namespace trajectory
} // namespace turtle
