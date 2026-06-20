#pragma once

#include "math/rotation.h"
#include <string>
#include <vector>
#include <cstdint>

namespace turtle {
namespace bvh {

// ─────────────────────────────────────────────────────────────────────────────
// Channel types found in BVH HIERARCHY
// ─────────────────────────────────────────────────────────────────────────────
enum class ChannelType : uint8_t {
    Xposition, Yposition, Zposition,
    Xrotation, Yrotation, Zrotation
};

// Rotation order inferred from channel sequence
enum class RotationOrder : uint8_t {
    XYZ, XZY, YXZ, YZX, ZXY, ZYX
};

// ─────────────────────────────────────────────────────────────────────────────
// Joint definition (HIERARCHY section)
// ─────────────────────────────────────────────────────────────────────────────
struct BVHJoint {
    std::string           name;
    int                   parentIndex{ -1 }; ///< -1 for root
    glm::vec3             offset{ 0.0f };    ///< OFFSET in bind-pose
    std::vector<ChannelType> channels;       ///< ordered channel list
    RotationOrder         rotOrder{ RotationOrder::ZXY };
    bool                  isEndSite{ false };
    std::vector<int>      childIndices;

    /// Index of first channel in the per-frame data array
    int channelOffset{ 0 };
};

// ─────────────────────────────────────────────────────────────────────────────
// Per-frame pose data
// ─────────────────────────────────────────────────────────────────────────────
struct BVHFrame {
    glm::vec3                    rootPosition{ 0.0f }; ///< World-space root position
    std::vector<glm::quat>       jointRotations;        ///< One per joint (incl. root)
};

// ─────────────────────────────────────────────────────────────────────────────
// Complete BVH data
// ─────────────────────────────────────────────────────────────────────────────
struct BVHData {
    std::vector<BVHJoint> joints;   ///< All joints in depth-first order
    std::vector<BVHFrame> frames;   ///< All animation frames
    double                frameTime{ 1.0 / 30.0 }; ///< Seconds per frame
    int                   totalChannels{ 0 };

    int jointIndex(const std::string& name) const noexcept;
};

// ─────────────────────────────────────────────────────────────────────────────
// Loader
// ─────────────────────────────────────────────────────────────────────────────
struct BVHLoadResult {
    bool    success{ false };
    BVHData data;
    std::string errorMessage;
};

BVHLoadResult loadBVH(const std::string& filePath) noexcept;
BVHLoadResult parseBVH(const std::string& content) noexcept;

/// Debug: print skeleton hierarchy to stdout
void printHierarchy(const BVHData& data) noexcept;

} // namespace bvh
} // namespace turtle
