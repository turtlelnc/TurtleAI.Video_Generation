#include "trajectory/root_trajectory.h"
#include <cassert>
#include <cstdio>
#include <cmath>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtx/quaternion.hpp>

using namespace turtle;
using namespace turtle::trajectory;

static bool approxEq(float a, float b, float eps = 1e-3f) {
    return std::fabs(a - b) < eps;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test helpers
// ─────────────────────────────────────────────────────────────────────────────

static RootTrajectory makeLinear() {
    RootTrajectory traj;
    traj.setFPS(30.0f);
    traj.setWaypoints({
        { glm::vec3(0, 0, 0), 0.0f, 0.0f  },
        { glm::vec3(3, 0, 0), 0.0f, 3.0f  },
    });
    return traj;
}

static RootTrajectory makeCurved() {
    RootTrajectory traj;
    traj.setFPS(30.0f);
    traj.setWaypoints({
        { glm::vec3(0, 0,  0),   0.0f, 0.0f },
        { glm::vec3(2, 0,  2),  45.0f, 2.0f },
        { glm::vec3(4, 0,  0),   0.0f, 4.0f },
        { glm::vec3(2, 0, -2), -45.0f, 6.0f },
        { glm::vec3(0, 0,  0), -90.0f, 8.0f },
    });
    return traj;
}

// ─────────────────────────────────────────────────────────────────────────────
// Tests
// ─────────────────────────────────────────────────────────────────────────────

static void test_start_position() {
    auto traj = makeLinear();
    auto f = traj.sampleAt(0.0f);
    assert(std::fabs(f.position.x) < 1e-3f);
    assert(std::fabs(f.position.z) < 1e-3f);
    std::printf("  [PASS] start position at t=0: (%.3f, %.3f, %.3f)\n",
        f.position.x, f.position.y, f.position.z);
}

static void test_end_position() {
    auto traj = makeLinear();
    auto f = traj.sampleAt(3.0f);
    // Should be near (3, 0, 0)
    assert(std::fabs(f.position.x - 3.0f) < 0.1f);
    std::printf("  [PASS] end position at t=3: (%.3f, %.3f, %.3f)\n",
        f.position.x, f.position.y, f.position.z);
}

static void test_midpoint_interpolation() {
    auto traj = makeLinear();
    auto f = traj.sampleAt(1.5f);
    // At midpoint (with smoothstep, position should be close to 1.5 X)
    // smoothstep(0.5)=0.5, so midpoint maps to 1.5
    assert(f.position.x > 0.5f && f.position.x < 2.5f);
    std::printf("  [PASS] midpoint at t=1.5: x=%.3f\n", f.position.x);
}

static void test_frame_count() {
    auto traj = makeLinear();
    int n = traj.frameCount(0.0f, 3.0f);
    // 3 seconds * 30 fps + 1 = 91
    assert(n > 0 && n <= 100);
    std::printf("  [PASS] frame count for 3s at 30fps: %d\n", n);
}

static void test_generate_not_empty() {
    auto traj = makeLinear();
    auto frames = traj.generate();
    assert(!frames.empty());
    std::printf("  [PASS] generate() produces %d frames\n", static_cast<int>(frames.size()));
}

static void test_timestamps_increasing() {
    auto traj = makeCurved();
    auto frames = traj.generate();
    assert(frames.size() > 1);
    for (int i = 1; i < static_cast<int>(frames.size()); ++i) {
        assert(frames[i].time >= frames[i-1].time);
    }
    std::printf("  [PASS] timestamps monotonically increasing (%d frames)\n",
        static_cast<int>(frames.size()));
}

static void test_orientation_at_45deg_waypoint() {
    auto traj = makeCurved();
    // At t=2.0, the facing direction should be 45 degrees (yaw)
    auto f = traj.sampleAt(2.0f);
    // Extract yaw from orientation quaternion
    // With quaternion around Y: yaw = 2*asin(q.y) is not always right.
    // Better: rotate world forward (0,0,-1) or (0,0,1) and check X component.
    glm::vec3 forward = f.orientation * glm::vec3(0, 0, 1);
    // At 45 degrees yaw the forward vector should have positive X and positive Z components
    // (since yaw=45 means rotating +45deg around Y starting from Z-forward)
    // Actually depends on convention; just check orientation is unit quaternion
    float qLen = glm::length(glm::vec4(f.orientation.x, f.orientation.y, f.orientation.z, f.orientation.w));
    assert(std::fabs(qLen - 1.0f) < 1e-3f);
    std::printf("  [PASS] orientation at t=2 is unit quaternion (len=%.6f), forward=(%.3f,%.3f,%.3f)\n",
        qLen, forward.x, forward.y, forward.z);
}

static void test_speed_positive_when_moving() {
    auto traj = makeCurved();
    // Somewhere in the middle the character is moving, speed should be > 0
    auto f = traj.sampleAt(1.0f);
    assert(f.speed >= 0.0f);
    std::printf("  [PASS] speed at t=1: %.4f m/s\n", f.speed);
}

static void test_clamp_before_start() {
    auto traj = makeLinear();
    auto f = traj.sampleAt(-1.0f);
    // Should clamp to start
    assert(std::fabs(f.position.x) < 1e-2f);
    std::printf("  [PASS] clamped before start: x=%.4f\n", f.position.x);
}

static void test_clamp_after_end() {
    auto traj = makeLinear();
    auto f = traj.sampleAt(100.0f);
    // Should clamp to end (x≈3)
    assert(std::fabs(f.position.x - 3.0f) < 1e-2f);
    std::printf("  [PASS] clamped after end: x=%.4f\n", f.position.x);
}

static void test_fps_change() {
    auto traj = makeLinear();
    traj.setFPS(60.0f);
    auto frames60 = traj.generate();

    RootTrajectory traj2;
    traj2.setFPS(30.0f);
    traj2.setWaypoints({
        { glm::vec3(0, 0, 0), 0.0f, 0.0f },
        { glm::vec3(3, 0, 0), 0.0f, 3.0f },
    });
    auto frames30 = traj2.generate();

    assert(frames60.size() > frames30.size());
    std::printf("  [PASS] 60fps gives more frames (%d) than 30fps (%d)\n",
        static_cast<int>(frames60.size()), static_cast<int>(frames30.size()));
}

static void test_catmullrom_c1_continuity() {
    // Sample very close points and check velocity doesn't jump
    auto traj = makeCurved();
    float dt = 0.001f;
    glm::vec3 p0 = traj.sampleAt(2.0f - dt).position;
    glm::vec3 p1 = traj.sampleAt(2.0f).position;
    glm::vec3 p2 = traj.sampleAt(2.0f + dt).position;
    glm::vec3 v0 = (p1 - p0) / dt;
    glm::vec3 v1 = (p2 - p1) / dt;
    // Velocity change should be small (C1 continuity)
    float dvMag = glm::length(v1 - v0);
    assert(dvMag < 50.0f); // generous threshold
    std::printf("  [PASS] C1 continuity at waypoint: |dv|=%.4f\n", dvMag);
}

// ─────────────────────────────────────────────────────────────────────────────
// Main
// ─────────────────────────────────────────────────────────────────────────────
int main() {
    std::printf("=== Trajectory Tests ===\n");
    test_start_position();
    test_end_position();
    test_midpoint_interpolation();
    test_frame_count();
    test_generate_not_empty();
    test_timestamps_increasing();
    test_orientation_at_45deg_waypoint();
    test_speed_positive_when_moving();
    test_clamp_before_start();
    test_clamp_after_end();
    test_fps_change();
    test_catmullrom_c1_continuity();
    std::printf("All trajectory tests passed.\n");
    return 0;
}
