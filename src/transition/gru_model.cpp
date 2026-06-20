#include "transition/gru_model.h"
#include <cmath>
#include <algorithm>
#include <fstream>
#include <cstring>

namespace turtle {
namespace transition {

// ─────────────────────────────────────────────────────────────────────────────
// Activation functions
// ─────────────────────────────────────────────────────────────────────────────
static float sigmoid(float x) noexcept {
    return 1.0f / (1.0f + std::exp(-x));
}

static void sigmoidVec(std::vector<float>& v) noexcept {
    for (float& x : v) x = sigmoid(x);
}

static void tanhVec(std::vector<float>& v) noexcept {
    for (float& x : v) x = std::tanh(x);
}

// ─────────────────────────────────────────────────────────────────────────────
// Matrix2D: matvec y = W*x + b  (W is [rows × cols], x is [cols])
// ─────────────────────────────────────────────────────────────────────────────
std::vector<float> Matrix2D::matvec(const std::vector<float>& x) const noexcept {
    std::vector<float> y(rows, 0.0f);
    for (int r = 0; r < rows; ++r) {
        float sum = 0.0f;
        for (int c = 0; c < cols && c < static_cast<int>(x.size()); ++c) {
            sum += at(r, c) * x[c];
        }
        y[r] = sum;
    }
    return y;
}

// ─────────────────────────────────────────────────────────────────────────────
// GRU Cell single step
// ─────────────────────────────────────────────────────────────────────────────
void GRUCell::step(const std::vector<float>& x, std::vector<float>& h) const noexcept {
    int inputSz  = weights.inputSize;
    int hiddenSz = weights.hiddenSize;

    // Concatenate [h, x] → combined  (hidden first, then input)
    std::vector<float> hx;
    hx.reserve(hiddenSz + inputSz);
    hx.insert(hx.end(), h.begin(), h.end());
    hx.insert(hx.end(), x.begin(), x.end());

    // Update gate z
    std::vector<float> z = weights.Wz.matvec(hx);
    for (int i = 0; i < hiddenSz; ++i) z[i] += weights.bz[i];
    sigmoidVec(z);

    // Reset gate r
    std::vector<float> r = weights.Wr.matvec(hx);
    for (int i = 0; i < hiddenSz; ++i) r[i] += weights.br[i];
    sigmoidVec(r);

    // Candidate new state n = tanh(Wn * [r⊙h, x] + bn)
    std::vector<float> rh(hiddenSz);
    for (int i = 0; i < hiddenSz; ++i) rh[i] = r[i] * h[i];

    std::vector<float> rhx;
    rhx.reserve(hiddenSz + inputSz);
    rhx.insert(rhx.end(), rh.begin(), rh.end());
    rhx.insert(rhx.end(), x.begin(), x.end());

    std::vector<float> n = weights.Wn.matvec(rhx);
    for (int i = 0; i < hiddenSz; ++i) n[i] += weights.bn[i];
    tanhVec(n);

    // New hidden state h' = (1−z)⊙n + z⊙h
    for (int i = 0; i < hiddenSz; ++i) {
        h[i] = (1.0f - z[i]) * n[i] + z[i] * h[i];
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// File I/O helpers
// ─────────────────────────────────────────────────────────────────────────────
static bool readInt32(std::ifstream& f, int32_t& v) {
    return (bool)f.read(reinterpret_cast<char*>(&v), sizeof(int32_t));
}

static bool readFloats(std::ifstream& f, std::vector<float>& v, int count) {
    v.resize(count);
    return (bool)f.read(reinterpret_cast<char*>(v.data()), count * sizeof(float));
}

static bool readMatrix(std::ifstream& f, Matrix2D& m, int rows, int cols) {
    m = Matrix2D(rows, cols);
    return (bool)f.read(reinterpret_cast<char*>(m.data.data()), rows * cols * sizeof(float));
}

// ─────────────────────────────────────────────────────────────────────────────
// GRUModel
// ─────────────────────────────────────────────────────────────────────────────
bool GRUModel::loadFromFile(const std::string& path) noexcept {
    m_loaded = false;
    std::ifstream f(path, std::ios::binary);
    if (!f.is_open()) return false;

    // Magic
    char magic[5] = {};
    f.read(magic, 4);
    if (std::strncmp(magic, "GRUW", 4) != 0) return false;

    uint32_t version = 0;
    f.read(reinterpret_cast<char*>(&version), sizeof(uint32_t));
    if (version != 1) return false;

    int32_t inputSz, hiddenSz, outputSz;
    if (!readInt32(f, inputSz))  return false;
    if (!readInt32(f, hiddenSz)) return false;
    if (!readInt32(f, outputSz)) return false;

    int combinedSz = inputSz + hiddenSz;

    GRUModelWeights& w = m_weights;
    w.gru.inputSize  = inputSz;
    w.gru.hiddenSize = hiddenSz;
    w.outputSize     = outputSz;

    if (!readMatrix(f, w.gru.Wz, hiddenSz, combinedSz)) return false;
    if (!readMatrix(f, w.gru.Wr, hiddenSz, combinedSz)) return false;
    if (!readMatrix(f, w.gru.Wn, hiddenSz, combinedSz)) return false;

    if (!readFloats(f, w.gru.bz, hiddenSz)) return false;
    if (!readFloats(f, w.gru.br, hiddenSz)) return false;
    if (!readFloats(f, w.gru.bn, hiddenSz)) return false;

    if (!readMatrix(f, w.outputW, outputSz, hiddenSz)) return false;
    if (!readFloats(f, w.outputB, outputSz)) return false;

    m_cell.weights = w.gru;
    m_hidden.assign(hiddenSz, 0.0f);
    m_loaded = true;
    return true;
}

void GRUModel::resetHidden() noexcept {
    std::fill(m_hidden.begin(), m_hidden.end(), 0.0f);
}

std::vector<float> GRUModel::step(const std::vector<float>& input) noexcept {
    if (!m_loaded || m_hidden.empty()) return {};
    m_cell.step(input, m_hidden);

    // Output projection: y = outputW * h + outputB
    std::vector<float> out = m_weights.outputW.matvec(m_hidden);
    for (int i = 0; i < m_weights.outputSize; ++i)
        out[i] += m_weights.outputB[i];
    return out;
}

std::vector<std::vector<float>> GRUModel::runSequence(
    const std::vector<std::vector<float>>& inputs) noexcept
{
    std::vector<std::vector<float>> outputs;
    outputs.reserve(inputs.size());
    for (const auto& inp : inputs) {
        outputs.push_back(step(inp));
    }
    return outputs;
}

// ─────────────────────────────────────────────────────────────────────────────
// Save weights
// ─────────────────────────────────────────────────────────────────────────────
bool saveGRUWeights(const GRUModelWeights& w, const std::string& path) noexcept {
    std::ofstream f(path, std::ios::binary);
    if (!f.is_open()) return false;

    f.write("GRUW", 4);
    uint32_t version = 1;
    f.write(reinterpret_cast<const char*>(&version), sizeof(uint32_t));

    int32_t inputSz  = w.gru.inputSize;
    int32_t hiddenSz = w.gru.hiddenSize;
    int32_t outputSz = w.outputSize;
    f.write(reinterpret_cast<const char*>(&inputSz),  sizeof(int32_t));
    f.write(reinterpret_cast<const char*>(&hiddenSz), sizeof(int32_t));
    f.write(reinterpret_cast<const char*>(&outputSz), sizeof(int32_t));

    auto writeFloatVec = [&](const std::vector<float>& v) {
        f.write(reinterpret_cast<const char*>(v.data()), v.size() * sizeof(float));
    };

    writeFloatVec(w.gru.Wz.data);
    writeFloatVec(w.gru.Wr.data);
    writeFloatVec(w.gru.Wn.data);
    writeFloatVec(w.gru.bz);
    writeFloatVec(w.gru.br);
    writeFloatVec(w.gru.bn);
    writeFloatVec(w.outputW.data);
    writeFloatVec(w.outputB);

    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// SimpleInterpolationFallback
// ─────────────────────────────────────────────────────────────────────────────
std::vector<std::vector<float>> SimpleInterpolationFallback::interpolate(
    const std::vector<float>& poseFrom,
    const std::vector<float>& poseTo,
    int transitionLen) const noexcept
{
    std::vector<std::vector<float>> out;
    out.reserve(transitionLen);
    int dim = static_cast<int>(std::min(poseFrom.size(), poseTo.size()));

    for (int i = 0; i < transitionLen; ++i) {
        float t = (transitionLen > 1)
            ? smoothstep(static_cast<float>(i) / static_cast<float>(transitionLen - 1))
            : 1.0f;
        std::vector<float> frame(dim);
        for (int d = 0; d < dim; ++d) {
            frame[d] = poseFrom[d] + (poseTo[d] - poseFrom[d]) * t;
        }
        out.push_back(std::move(frame));
    }
    return out;
}

} // namespace transition
} // namespace turtle
