#pragma once

#include "math/rotation.h"
#include <vector>
#include <string>
#include <cstdint>
#include <cstdio>

namespace turtle {
namespace transition {

// ─────────────────────────────────────────────────────────────────────────────
// Matrix utility (column-major, row × col)
// ─────────────────────────────────────────────────────────────────────────────
struct Matrix2D {
    std::vector<float> data;
    int rows{ 0 }, cols{ 0 };

    Matrix2D() = default;
    Matrix2D(int r, int c) : data(r * c, 0.0f), rows(r), cols(c) {}

    float& at(int r, int c)       noexcept { return data[r * cols + c]; }
    float  at(int r, int c) const noexcept { return data[r * cols + c]; }

    // y = W * x + b
    std::vector<float> matvec(const std::vector<float>& x) const noexcept;
};

// ─────────────────────────────────────────────────────────────────────────────
// GRU Cell (single step)
//
//   z = sigmoid(Wz·[h,x] + bz)          update gate
//   r = sigmoid(Wr·[h,x] + br)          reset gate
//   n = tanh(Wn·[r⊙h, x] + bn)          new gate
//   h' = (1−z)⊙n + z⊙h                 new hidden state
// ─────────────────────────────────────────────────────────────────────────────
struct GRUCellWeights {
    // Concatenated weight matrices: input_size + hidden_size → hidden_size
    Matrix2D Wz, Wr, Wn; // [hidden, input+hidden]
    std::vector<float> bz, br, bn; // [hidden]
    int inputSize{ 0 };
    int hiddenSize{ 0 };
};

struct GRUCell {
    GRUCellWeights weights;

    /// Single GRU step. x: input vector, h: hidden state (modified in place)
    void step(const std::vector<float>& x, std::vector<float>& h) const noexcept;
};

// ─────────────────────────────────────────────────────────────────────────────
// GRU Model: multi-step sequence inference
// ─────────────────────────────────────────────────────────────────────────────
struct GRUModelWeights {
    GRUCellWeights gru;
    Matrix2D       outputW;      // [output_size, hidden_size]
    std::vector<float> outputB;  // [output_size]
    int outputSize{ 0 };
};

class GRUModel {
public:
    GRUModel() = default;

    bool loadFromFile(const std::string& path) noexcept;
    bool isLoaded() const noexcept { return m_loaded; }

    // Reset hidden state to zeros
    void resetHidden() noexcept;

    /// Run one step: returns output vector of size outputSize
    std::vector<float> step(const std::vector<float>& input) noexcept;

    /// Run sequence: input shape [seqLen × inputSize], returns [seqLen × outputSize]
    std::vector<std::vector<float>> runSequence(
        const std::vector<std::vector<float>>& inputs) noexcept;

    int inputSize()  const noexcept { return m_weights.gru.inputSize;  }
    int hiddenSize() const noexcept { return m_weights.gru.hiddenSize; }
    int outputSize() const noexcept { return m_weights.outputSize;      }

private:
    GRUModelWeights      m_weights;
    std::vector<float>   m_hidden;
    bool                 m_loaded{ false };
    GRUCell              m_cell;
};

// ─────────────────────────────────────────────────────────────────────────────
// Fallback: Simple linear interpolation (no model needed)
// ─────────────────────────────────────────────────────────────────────────────
class SimpleInterpolationFallback {
public:
    /// Interpolate between two pose vectors (flat 6D rotation arrays)
    /// Returns transitionLen intermediate frames
    std::vector<std::vector<float>> interpolate(
        const std::vector<float>& poseFrom,
        const std::vector<float>& poseTo,
        int transitionLen) const noexcept;

    /// Smooth-step interpolation for nicer blending
    static float smoothstep(float t) noexcept {
        return t * t * (3.0f - 2.0f * t);
    }
};

// ─────────────────────────────────────────────────────────────────────────────
// Binary weight file format (little-endian):
//   Header: "GRUW" (4 bytes magic)
//   uint32: version (= 1)
//   int32:  inputSize
//   int32:  hiddenSize
//   int32:  outputSize
//   [floats for Wz, Wr, Wn: each hiddenSize×(inputSize+hiddenSize)]
//   [floats for bz, br, bn: each hiddenSize]
//   [floats for outputW: outputSize×hiddenSize]
//   [floats for outputB: outputSize]
// ─────────────────────────────────────────────────────────────────────────────
bool saveGRUWeights(const GRUModelWeights& w, const std::string& path) noexcept;

} // namespace transition
} // namespace turtle
