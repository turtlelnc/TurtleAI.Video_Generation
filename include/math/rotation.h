#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtx/matrix_decompose.hpp>
#include <array>

namespace turtle {
namespace math {

// ─────────────────────────────────────────────────────────────────────────────
// 6D Rotation Representation
//   A 3x3 rotation matrix R has columns [c0, c1, c2].
//   The 6D representation stores only [c0, c1]; c2 = cross(c0, c1).
//   This gives a continuous mapping useful for neural network training.
// ─────────────────────────────────────────────────────────────────────────────

struct Rot6D {
    glm::vec3 col0; // first column of the rotation matrix
    glm::vec3 col1; // second column of the rotation matrix
};

/// Convert rotation matrix to 6D representation.
inline Rot6D matToRot6D(const glm::mat3& m) noexcept {
    return { glm::vec3(m[0]), glm::vec3(m[1]) };
}

/// Convert 6D representation back to a proper rotation matrix via Gram-Schmidt.
inline glm::mat3 rot6DToMat(const Rot6D& r) noexcept {
    glm::vec3 c0 = glm::normalize(r.col0);
    glm::vec3 c1 = glm::normalize(r.col1 - glm::dot(r.col1, c0) * c0);
    glm::vec3 c2 = glm::cross(c0, c1);
    return glm::mat3(c0, c1, c2);
}

/// Quaternion → rotation matrix → 6D
inline Rot6D quatToRot6D(const glm::quat& q) noexcept {
    return matToRot6D(glm::mat3_cast(q));
}

/// 6D → rotation matrix → quaternion
inline glm::quat rot6DToQuat(const Rot6D& r) noexcept {
    return glm::quat_cast(rot6DToMat(r));
}

/// Euler angles (degrees, XYZ order) → quaternion
inline glm::quat eulerXYZToQuat(float xDeg, float yDeg, float zDeg) noexcept {
    return glm::quat(glm::vec3(
        glm::radians(xDeg),
        glm::radians(yDeg),
        glm::radians(zDeg)));
}

/// Euler angles (degrees, ZXY order, common in BVH) → quaternion
inline glm::quat eulerZXYToQuat(float xDeg, float yDeg, float zDeg) noexcept {
    glm::quat qz = glm::angleAxis(glm::radians(zDeg), glm::vec3(0, 0, 1));
    glm::quat qx = glm::angleAxis(glm::radians(xDeg), glm::vec3(1, 0, 0));
    glm::quat qy = glm::angleAxis(glm::radians(yDeg), glm::vec3(0, 1, 0));
    return qy * qx * qz; // ZXY: apply Z first, then X, then Y
}

/// Euler angles (degrees, ZYX order) → quaternion
inline glm::quat eulerZYXToQuat(float xDeg, float yDeg, float zDeg) noexcept {
    glm::quat qz = glm::angleAxis(glm::radians(zDeg), glm::vec3(0, 0, 1));
    glm::quat qy = glm::angleAxis(glm::radians(yDeg), glm::vec3(0, 1, 0));
    glm::quat qx = glm::angleAxis(glm::radians(xDeg), glm::vec3(1, 0, 0));
    return qx * qy * qz;
}

/// Quaternion → Euler angles in degrees (XYZ extrinsic)
inline glm::vec3 quatToEulerXYZ(const glm::quat& q) noexcept {
    glm::vec3 angles = glm::eulerAngles(q); // radians
    return glm::degrees(angles);
}

/// Flatten Rot6D to a flat array of 6 floats (for neural network I/O)
inline std::array<float, 6> rot6DToArray(const Rot6D& r) noexcept {
    return { r.col0.x, r.col0.y, r.col0.z,
             r.col1.x, r.col1.y, r.col1.z };
}

/// Build Rot6D from flat array
inline Rot6D rot6DFromArray(const std::array<float, 6>& a) noexcept {
    return { { a[0], a[1], a[2] }, { a[3], a[4], a[5] } };
}

// ─────────────────────────────────────────────────────────────────────────────
// Bone Transform
// ─────────────────────────────────────────────────────────────────────────────

struct BoneTransform {
    glm::vec3 position{ 0.0f };  ///< Local translation
    glm::quat rotation{ 1, 0, 0, 0 }; ///< Local rotation quaternion (w,x,y,z)
    glm::vec3 scale{ 1.0f };     ///< Local scale (usually 1)

    /// Convert to 4x4 local matrix
    glm::mat4 toMatrix() const noexcept {
        glm::mat4 t = glm::translate(glm::mat4(1.0f), position);
        glm::mat4 r = glm::mat4_cast(rotation);
        glm::mat4 s = glm::scale(glm::mat4(1.0f), scale);
        return t * r * s;
    }

    /// Compose: parent * this (in local space of parent)
    BoneTransform compose(const BoneTransform& child) const noexcept {
        BoneTransform result;
        result.rotation = rotation * child.rotation;
        result.position = position + rotation * (scale * child.position);
        result.scale    = scale * child.scale;
        return result;
    }

    /// Linear interpolation
    static BoneTransform lerp(const BoneTransform& a,
                               const BoneTransform& b,
                               float t) noexcept {
        BoneTransform out;
        out.position = glm::mix(a.position, b.position, t);
        out.rotation = glm::slerp(a.rotation, b.rotation, t);
        out.scale    = glm::mix(a.scale, b.scale, t);
        return out;
    }
};

} // namespace math
} // namespace turtle
