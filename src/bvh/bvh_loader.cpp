#include "bvh/bvh_loader.h"
#include <fstream>
#include <sstream>
#include <cctype>
#include <cmath>
#include <algorithm>
#include <cassert>
#include <cstdio>

namespace turtle {
namespace bvh {

// ─────────────────────────────────────────────────────────────────────────────
// Tokenizer helpers
// ─────────────────────────────────────────────────────────────────────────────
static std::string toLower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

static ChannelType parseChannel(const std::string& tok) {
    std::string t = toLower(tok);
    if (t == "xposition") return ChannelType::Xposition;
    if (t == "yposition") return ChannelType::Yposition;
    if (t == "zposition") return ChannelType::Zposition;
    if (t == "xrotation") return ChannelType::Xrotation;
    if (t == "yrotation") return ChannelType::Yrotation;
    if (t == "zrotation") return ChannelType::Zrotation;
    return ChannelType::Xrotation; // fallback
}

/// Determine rotation order from the channel list of a joint
static RotationOrder inferRotationOrder(const std::vector<ChannelType>& ch) {
    // collect rotation channels in order
    std::vector<ChannelType> rot;
    for (auto c : ch) {
        if (c == ChannelType::Xrotation || c == ChannelType::Yrotation || c == ChannelType::Zrotation)
            rot.push_back(c);
    }
    if (rot.size() < 3) return RotationOrder::ZXY; // BVH default
    auto ax = [](ChannelType c) -> int {
        if (c == ChannelType::Xrotation) return 0;
        if (c == ChannelType::Yrotation) return 1;
        return 2;
    };
    int a = ax(rot[0]), b = ax(rot[1]), c2 = ax(rot[2]);
    if (a==0 && b==1 && c2==2) return RotationOrder::XYZ;
    if (a==0 && b==2 && c2==1) return RotationOrder::XZY;
    if (a==1 && b==0 && c2==2) return RotationOrder::YXZ;
    if (a==1 && b==2 && c2==0) return RotationOrder::YZX;
    if (a==2 && b==0 && c2==1) return RotationOrder::ZXY;
    if (a==2 && b==1 && c2==0) return RotationOrder::ZYX;
    return RotationOrder::ZXY;
}

/// Apply rotation angles (degrees) with the given order, returns quaternion.
/// BVH convention: channels applied right-to-left (last channel is innermost).
static glm::quat applyRotation(float xDeg, float yDeg, float zDeg, RotationOrder order) {
    using math::eulerXYZToQuat;
    glm::quat qx = glm::angleAxis(glm::radians(xDeg), glm::vec3(1, 0, 0));
    glm::quat qy = glm::angleAxis(glm::radians(yDeg), glm::vec3(0, 1, 0));
    glm::quat qz = glm::angleAxis(glm::radians(zDeg), glm::vec3(0, 0, 1));
    // BVH: channels listed first are applied first (outermost)
    // so result = q[0] * q[1] * q[2]
    switch (order) {
        case RotationOrder::XYZ: return qx * qy * qz;
        case RotationOrder::XZY: return qx * qz * qy;
        case RotationOrder::YXZ: return qy * qx * qz;
        case RotationOrder::YZX: return qy * qz * qx;
        case RotationOrder::ZXY: return qz * qx * qy;
        case RotationOrder::ZYX: return qz * qy * qx;
    }
    return qz * qx * qy;
}

// ─────────────────────────────────────────────────────────────────────────────
// Parser state
// ─────────────────────────────────────────────────────────────────────────────
struct Parser {
    std::istringstream ss;
    BVHData            data;
    std::string        errorMsg;
    bool               ok{ true };

    // stack of open joint indices during hierarchy parse
    std::vector<int> stack;

    explicit Parser(const std::string& content) : ss(content) {}

    std::string nextToken() {
        std::string tok;
        ss >> tok;
        return tok;
    }

    float nextFloat() {
        float v = 0.0f;
        ss >> v;
        return v;
    }

    int nextInt() {
        int v = 0;
        ss >> v;
        return v;
    }

    void fail(const std::string& msg) {
        ok = false;
        errorMsg = msg;
    }

    // ── HIERARCHY ────────────────────────────────────────────────────────────
    bool parseHierarchy() {
        std::string tok = nextToken();
        if (toLower(tok) != "hierarchy") { fail("Expected HIERARCHY"); return false; }

        tok = nextToken();
        if (toLower(tok) != "root") { fail("Expected ROOT"); return false; }

        return parseJoint(-1);
    }

    bool parseJoint(int parentIdx) {
        // joint name follows
        BVHJoint joint;
        joint.parentIndex = parentIdx;
        ss >> joint.name;

        // opening brace
        std::string tok = nextToken();
        if (tok != "{") { fail("Expected '{' after joint name " + joint.name); return false; }

        int myIndex = static_cast<int>(data.joints.size());
        data.joints.push_back(joint); // reserve slot
        if (parentIdx >= 0)
            data.joints[parentIdx].childIndices.push_back(myIndex);

        while (ok) {
            tok = nextToken();
            if (tok.empty()) { fail("Unexpected EOF in joint " + joint.name); return false; }

            std::string tl = toLower(tok);

            if (tl == "offset") {
                data.joints[myIndex].offset.x = nextFloat();
                data.joints[myIndex].offset.y = nextFloat();
                data.joints[myIndex].offset.z = nextFloat();
            } else if (tl == "channels") {
                int n = nextInt();
                data.joints[myIndex].channelOffset = data.totalChannels;
                data.totalChannels += n;
                for (int i = 0; i < n; ++i) {
                    std::string cname = nextToken();
                    data.joints[myIndex].channels.push_back(parseChannel(cname));
                }
                data.joints[myIndex].rotOrder = inferRotationOrder(data.joints[myIndex].channels);
            } else if (tl == "joint") {
                if (!parseJoint(myIndex)) return false;
            } else if (tl == "end") {
                // End Site
                tok = nextToken(); // "Site"
                tok = nextToken(); // "{"
                tok = nextToken(); // "OFFSET"
                glm::vec3 endOffset;
                endOffset.x = nextFloat();
                endOffset.y = nextFloat();
                endOffset.z = nextFloat();
                tok = nextToken(); // "}"
                // Create a dummy end-site joint
                BVHJoint endJoint;
                endJoint.name = data.joints[myIndex].name + "_End";
                endJoint.parentIndex = myIndex;
                endJoint.offset = endOffset;
                endJoint.isEndSite = true;
                int endIdx = static_cast<int>(data.joints.size());
                data.joints.push_back(endJoint);
                data.joints[myIndex].childIndices.push_back(endIdx);
            } else if (tok == "}") {
                return true;
            }
        }
        return ok;
    }

    // ── MOTION ───────────────────────────────────────────────────────────────
    bool parseMotion() {
        std::string tok = nextToken();
        if (toLower(tok) != "motion") { fail("Expected MOTION"); return false; }

        tok = nextToken(); // "Frames:"
        int numFrames = nextInt();

        tok = nextToken(); // "Frame"
        tok = nextToken(); // "Time:"
        double ft = 0.0;
        ss >> ft;
        data.frameTime = ft;

        // How many joints have rotation data?
        int numJoints = static_cast<int>(data.joints.size());

        data.frames.reserve(numFrames);

        for (int f = 0; f < numFrames && ok; ++f) {
            // Read one complete row of channel values
            std::vector<float> vals(data.totalChannels);
            for (int i = 0; i < data.totalChannels; ++i) {
                if (!(ss >> vals[i])) {
                    fail("Unexpected EOF in frame data");
                    return false;
                }
            }

            BVHFrame frame;
            frame.jointRotations.resize(numJoints, glm::quat(1, 0, 0, 0));

            for (int j = 0; j < numJoints; ++j) {
                const BVHJoint& jt = data.joints[j];
                if (jt.isEndSite || jt.channels.empty()) continue;

                float xPos = 0, yPos = 0, zPos = 0;
                float xRot = 0, yRot = 0, zRot = 0;

                int off = jt.channelOffset;
                for (int c = 0; c < static_cast<int>(jt.channels.size()); ++c) {
                    float v = vals[off + c];
                    switch (jt.channels[c]) {
                        case ChannelType::Xposition: xPos = v; break;
                        case ChannelType::Yposition: yPos = v; break;
                        case ChannelType::Zposition: zPos = v; break;
                        case ChannelType::Xrotation: xRot = v; break;
                        case ChannelType::Yrotation: yRot = v; break;
                        case ChannelType::Zrotation: zRot = v; break;
                    }
                }

                if (j == 0) {
                    // Root joint: capture world position
                    frame.rootPosition = glm::vec3(xPos, yPos, zPos);
                }

                frame.jointRotations[j] = applyRotation(xRot, yRot, zRot, jt.rotOrder);
            }

            data.frames.push_back(std::move(frame));
        }

        return ok;
    }

    bool run() {
        if (!parseHierarchy()) return false;
        if (!parseMotion())    return false;
        return true;
    }
};

// ─────────────────────────────────────────────────────────────────────────────
// Public API
// ─────────────────────────────────────────────────────────────────────────────
int BVHData::jointIndex(const std::string& name) const noexcept {
    for (int i = 0; i < static_cast<int>(joints.size()); ++i)
        if (joints[i].name == name) return i;
    return -1;
}

BVHLoadResult loadBVH(const std::string& filePath) noexcept {
    BVHLoadResult result;
    std::ifstream file(filePath);
    if (!file.is_open()) {
        result.errorMessage = "Cannot open file: " + filePath;
        return result;
    }
    std::string content((std::istreambuf_iterator<char>(file)),
                         std::istreambuf_iterator<char>());
    return parseBVH(content);
}

BVHLoadResult parseBVH(const std::string& content) noexcept {
    BVHLoadResult result;
    Parser parser(content);
    result.success = parser.run();
    result.data = std::move(parser.data);
    result.errorMessage = parser.errorMsg;
    return result;
}

void printHierarchy(const BVHData& data) noexcept {
    std::function<void(int, int)> print = [&](int idx, int depth) {
        for (int i = 0; i < depth; ++i) std::printf("  ");
        const BVHJoint& j = data.joints[idx];
        std::printf("[%d] %s  offset=(%.3f, %.3f, %.3f)  channels=%d\n",
            idx, j.name.c_str(),
            j.offset.x, j.offset.y, j.offset.z,
            static_cast<int>(j.channels.size()));
        for (int child : j.childIndices)
            print(child, depth + 1);
    };
    if (!data.joints.empty()) print(0, 0);
    std::printf("Frames: %d  FrameTime: %.6f\n",
        static_cast<int>(data.frames.size()), data.frameTime);
}

} // namespace bvh
} // namespace turtle
