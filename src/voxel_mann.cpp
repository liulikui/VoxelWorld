#include "voxel_mann.hpp"

#include <tbb/parallel_for.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <unordered_map>

#if defined(_MSC_VER) && (defined(_M_X64) || defined(_M_IX86))
#include <immintrin.h>
#include <intrin.h>
#define VOXEL_MANN_X86_SIMD 1
#endif

namespace voxel {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kTrajDimIn = 13;
constexpr int kTrajDimOut = 6;
constexpr int kJointDimIn = 12;
constexpr int kJointDimOut = 12;

constexpr std::array<int, MannNetwork::kGatingIn> kControlNeurons{
    285, 286, 287, // Front Paw R velocity
    345, 346, 347, // Front Paw L velocity
    393, 394, 395, // Hind Paw R velocity
    441, 442, 443, // Hind Paw L velocity
    84, 85, 86, 87, 88, 89, 90 // Root speed + 6 style channels at root sample (6*13 + 6..12)
};

constexpr std::array<const char*, MannNetwork::kNumJoints> kMannBoneNames{{
    "Becken", "Bauch", "Bauch.001", "Brust", "Hals", "Kopf",
    "Schalterplatte_R", "Oberarm_R", "Unterarm_R", "Vorderpfote_R", "Vorderpfote_R_end",
    "Schalterplatte_L", "Oberarm_L", "Unterarm_L", "Vorderpfote_L", "Vorderpfote_L_end",
    "Oberschenkel_R", "Unterschenkel_R", "Pfote1_R", "Pfote2_R",
    "Oberschenkel_L", "Unterschenkel_L", "Pfote1_L", "Pfote2_L",
    "Schwanz", "Schwanz.001", "Schwanz.002",
}};

inline float elu(float x) { return x > 0.0f ? x : (std::exp(x) - 1.0f); }

#ifdef VOXEL_MANN_X86_SIMD
bool detectAvx2Fma() {
    int info[4]{};
    __cpuid(info, 0);
    if (info[0] < 7) return false;
    __cpuid(info, 1);
    const bool osxsave = (info[2] & (1 << 27)) != 0;
    const bool avx = (info[2] & (1 << 28)) != 0;
    const bool fma = (info[2] & (1 << 12)) != 0;
    if (!osxsave || !avx || !fma) return false;
    const unsigned long long xcr0 = _xgetbv(0);
    if ((xcr0 & 0x6ull) != 0x6ull) return false;
    __cpuidex(info, 7, 0);
    return (info[1] & (1 << 5)) != 0; // AVX2
}

inline bool hasAvx2Fma() {
    static const bool supported = detectAvx2Fma();
    return supported;
}

__declspec(noinline) float hsum256(__m256 v) {
    const __m128 lo = _mm256_castps256_ps128(v);
    const __m128 hi = _mm256_extractf128_ps(v, 1);
    __m128 sum = _mm_add_ps(lo, hi);
    sum = _mm_add_ps(sum, _mm_movehl_ps(sum, sum));
    sum = _mm_add_ss(sum, _mm_shuffle_ps(sum, sum, 1));
    return _mm_cvtss_f32(sum);
}

__declspec(noinline) void matVecAccumAvx2(const float* mat, const float* bias, const float* x,
                                          float* out, int rows, int cols, float scale) {
    const int cols32 = cols & ~31;
    const int cols8 = cols & ~7;
    for (int r = 0; r < rows; ++r) {
        const float* row = mat + std::size_t(r) * std::size_t(cols);
        __m256 a0 = _mm256_setzero_ps();
        __m256 a1 = _mm256_setzero_ps();
        __m256 a2 = _mm256_setzero_ps();
        __m256 a3 = _mm256_setzero_ps();
        int c = 0;
        for (; c < cols32; c += 32) {
            a0 = _mm256_fmadd_ps(_mm256_loadu_ps(row + c),      _mm256_loadu_ps(x + c),      a0);
            a1 = _mm256_fmadd_ps(_mm256_loadu_ps(row + c + 8),  _mm256_loadu_ps(x + c + 8),  a1);
            a2 = _mm256_fmadd_ps(_mm256_loadu_ps(row + c + 16), _mm256_loadu_ps(x + c + 16), a2);
            a3 = _mm256_fmadd_ps(_mm256_loadu_ps(row + c + 24), _mm256_loadu_ps(x + c + 24), a3);
        }
        a0 = _mm256_add_ps(_mm256_add_ps(a0, a1), _mm256_add_ps(a2, a3));
        for (; c < cols8; c += 8) {
            a0 = _mm256_fmadd_ps(_mm256_loadu_ps(row + c), _mm256_loadu_ps(x + c), a0);
        }
        float sum = bias[r] + hsum256(a0);
        for (; c < cols; ++c) sum += row[c] * x[c];
        out[r] += sum * scale;
    }
}

// Multi-agent L1-cached row broadcast kernel: reads each matrix row ONCE and dots against
// 4 active agents simultaneously in YMM registers, cutting RAM traffic by N×.
__declspec(noinline) void matVecBatchAccumAvx2(const float* mat, const float* bias,
                                               const float* const* xPtrs, float* const* outPtrs,
                                               const float* scales, std::size_t activeCount,
                                               int rowBegin, int rowEnd, int cols) {
    const int cols8 = cols & ~7;
    const int cols16 = cols & ~15;
    for (int r = rowBegin; r < rowEnd; ++r) {
        const float* row = mat + std::size_t(r) * std::size_t(cols);
        const float b = bias[r];
        std::size_t a = 0;
        for (; a + 4 <= activeCount; a += 4) {
            const float* x0 = xPtrs[a + 0];
            const float* x1 = xPtrs[a + 1];
            const float* x2 = xPtrs[a + 2];
            const float* x3 = xPtrs[a + 3];
            __m256 s0 = _mm256_setzero_ps();
            __m256 s1 = _mm256_setzero_ps();
            __m256 s2 = _mm256_setzero_ps();
            __m256 s3 = _mm256_setzero_ps();
            int c = 0;
            for (; c < cols16; c += 16) {
                const __m256 w0 = _mm256_loadu_ps(row + c);
                s0 = _mm256_fmadd_ps(w0, _mm256_loadu_ps(x0 + c), s0);
                s1 = _mm256_fmadd_ps(w0, _mm256_loadu_ps(x1 + c), s1);
                s2 = _mm256_fmadd_ps(w0, _mm256_loadu_ps(x2 + c), s2);
                s3 = _mm256_fmadd_ps(w0, _mm256_loadu_ps(x3 + c), s3);
                const __m256 w1 = _mm256_loadu_ps(row + c + 8);
                s0 = _mm256_fmadd_ps(w1, _mm256_loadu_ps(x0 + c + 8), s0);
                s1 = _mm256_fmadd_ps(w1, _mm256_loadu_ps(x1 + c + 8), s1);
                s2 = _mm256_fmadd_ps(w1, _mm256_loadu_ps(x2 + c + 8), s2);
                s3 = _mm256_fmadd_ps(w1, _mm256_loadu_ps(x3 + c + 8), s3);
            }
            for (; c < cols8; c += 8) {
                const __m256 w0 = _mm256_loadu_ps(row + c);
                s0 = _mm256_fmadd_ps(w0, _mm256_loadu_ps(x0 + c), s0);
                s1 = _mm256_fmadd_ps(w0, _mm256_loadu_ps(x1 + c), s1);
                s2 = _mm256_fmadd_ps(w0, _mm256_loadu_ps(x2 + c), s2);
                s3 = _mm256_fmadd_ps(w0, _mm256_loadu_ps(x3 + c), s3);
            }
            float r0 = b + hsum256(s0);
            float r1 = b + hsum256(s1);
            float r2 = b + hsum256(s2);
            float r3 = b + hsum256(s3);
            for (; c < cols; ++c) {
                const float w = row[c];
                r0 += w * x0[c];
                r1 += w * x1[c];
                r2 += w * x2[c];
                r3 += w * x3[c];
            }
            outPtrs[a + 0][r] += r0 * scales[a + 0];
            outPtrs[a + 1][r] += r1 * scales[a + 1];
            outPtrs[a + 2][r] += r2 * scales[a + 2];
            outPtrs[a + 3][r] += r3 * scales[a + 3];
        }
        for (; a < activeCount; ++a) {
            const float* xa = xPtrs[a];
            __m256 s0 = _mm256_setzero_ps();
            __m256 s1 = _mm256_setzero_ps();
            int c = 0;
            for (; c < cols16; c += 16) {
                s0 = _mm256_fmadd_ps(_mm256_loadu_ps(row + c),     _mm256_loadu_ps(xa + c),     s0);
                s1 = _mm256_fmadd_ps(_mm256_loadu_ps(row + c + 8), _mm256_loadu_ps(xa + c + 8), s1);
            }
            s0 = _mm256_add_ps(s0, s1);
            for (; c < cols8; c += 8) {
                s0 = _mm256_fmadd_ps(_mm256_loadu_ps(row + c), _mm256_loadu_ps(xa + c), s0);
            }
            float ra = b + hsum256(s0);
            for (; c < cols; ++c) ra += row[c] * xa[c];
            outPtrs[a][r] += ra * scales[a];
        }
    }
}
#endif

void matVecAccumScalar(const float* mat, const float* bias, const float* x, float* out, int rows, int cols, float scale) {
    for (int r = 0; r < rows; ++r) {
        const float* row = mat + std::size_t(r) * std::size_t(cols);
        float sum = bias[r];
        for (int c = 0; c < cols; ++c) sum += row[c] * x[c];
        out[r] += sum * scale;
    }
}

void matVecAccum(const float* mat, const float* bias, const float* x, float* out, int rows, int cols, float scale) {
#ifdef VOXEL_MANN_X86_SIMD
    if (cols >= 32 && hasAvx2Fma()) {
        matVecAccumAvx2(mat, bias, x, out, rows, cols, scale);
        return;
    }
#endif
    matVecAccumScalar(mat, bias, x, out, rows, cols, scale);
}

void matVecBatchAccum(const float* mat, const float* bias, const float* const* xPtrs, float* const* outPtrs,
                      const float* scales, std::size_t activeCount, int rowBegin, int rowEnd, int cols) {
#ifdef VOXEL_MANN_X86_SIMD
    if (cols >= 32 && hasAvx2Fma()) {
        matVecBatchAccumAvx2(mat, bias, xPtrs, outPtrs, scales, activeCount, rowBegin, rowEnd, cols);
        return;
    }
#endif
    for (int r = rowBegin; r < rowEnd; ++r) {
        const float* row = mat + std::size_t(r) * std::size_t(cols);
        const float b = bias[r];
        for (std::size_t a = 0; a < activeCount; ++a) {
            const float* xa = xPtrs[a];
            float sum = b;
            for (int c = 0; c < cols; ++c) sum += row[c] * xa[c];
            outPtrs[a][r] += sum * scales[a];
        }
    }
}

void matVecElu(const float* mat, const float* bias, const float* x, float* out, int rows, int cols) {
    for (int r = 0; r < rows; ++r) {
        const float* row = mat + std::size_t(r) * std::size_t(cols);
        float sum = bias[r];
        for (int c = 0; c < cols; ++c) sum += row[c] * x[c];
        out[r] = elu(sum);
    }
}

// Convert Unity LH (+X right, +Y up, +Z forward) -> VoxelWorld RH (+X right, +Y forward, +Z up).
inline Vec unityToVoxel(Vec u) { return {u.x, u.z, u.y}; }

// Orthonormal 3x3 rotation matrix from (forward, up) in VoxelWorld RH space (+X right, +Y forward, +Z up).
Mat4 basisFromFwdUpVoxel(Vec fwd, Vec up) {
    const Vec f = unit(fwd, {0, 1, 0});
    Vec r = cross(f, up);
    if (length(r) < 1e-6) r = cross(f, {0, 0, 1});
    if (length(r) < 1e-6) r = {1, 0, 0};
    r = unit(r);
    const Vec u = unit(cross(r, f), {0, 0, 1});
    Mat4 m = Mat4::identity();
    m.m[0][0] = r.x; m.m[0][1] = f.x; m.m[0][2] = u.x;
    m.m[1][0] = r.y; m.m[1][1] = f.y; m.m[1][2] = u.y;
    m.m[2][0] = r.z; m.m[2][1] = f.z; m.m[2][2] = u.z;
    return m;
}

Mat4 transpose3x3(const Mat4& a) {
    Mat4 r = Mat4::identity();
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) r.m[i][j] = a.m[j][i];
    return r;
}

// Shortest-arc 3x3 rotation matrix mapping unit vector `from` to unit vector `to`.
Mat4 shortestArcMat(Vec from, Vec to) {
    const Vec a = unit(from, {0, 1, 0});
    const Vec b = unit(to, {0, 1, 0});
    const double d = std::clamp(dot(a, b), -1.0, 1.0);
    if (d > 0.999999) return Mat4::identity();
    if (d < -0.999999) {
        Vec axis = cross(a, {1, 0, 0});
        if (length(axis) < 1e-4) axis = cross(a, {0, 1, 0});
        return Mat4::fromTransform({{}, Quat::fromAxisAngle(unit(axis), kPi), {1, 1, 1}});
    }
    const Vec axis = cross(a, b);
    const double angle = std::acos(d);
    return Mat4::fromTransform({{}, Quat::fromAxisAngle(unit(axis), angle), {1, 1, 1}});
}

// 2D Unity XZ root transform helpers (root at pos=(rx, 0, rz), forward dir=(dx, 0, dz), right=(dz, 0, -dx))
struct RootFrame2D {
    Vec pos{};
    Vec fwd{0, 0, 1};
    Vec right{1, 0, 0};

    static RootFrame2D from(Vec p, Vec d) {
        Vec f = unit({d.x, 0.0, d.z}, {0.0, 0.0, 1.0});
        // In Unity LH: cross_LH(up=(0,1,0), fwd=(fx,0,fz)) = (fz, 0, -fx) = Right!
        return {{p.x, 0.0, p.z}, f, {f.z, 0.0, -f.x}};
    }
    Vec toLocalPos(Vec w) const {
        const Vec rel = w - pos;
        return {dot(rel, right), rel.y, dot(rel, fwd)};
    }
    Vec toLocalDir(Vec d) const {
        return {dot(d, right), d.y, dot(d, fwd)};
    }
    Vec fromLocalPos(Vec l) const {
        return {pos.x + right.x * l.x + fwd.x * l.z, l.y, pos.z + right.z * l.x + fwd.z * l.z};
    }
    Vec fromLocalDir(Vec l) const {
        return {right.x * l.x + fwd.x * l.z, l.y, right.z * l.x + fwd.z * l.z};
    }
};

Vec rotateYUnity(Vec v, double angleDeg) {
    // Unity Quaternion.AngleAxis(deg, Vector3.up): positive angle rotates +Z toward +X (clockwise from above)
    const double rad = angleDeg * (kPi / 180.0);
    const double c = std::cos(rad), s = std::sin(rad);
    return {v.x * c + v.z * s, v.y, -v.x * s + v.z * c};
}

// Signed angle in radians from Unity XZ direction `a` to `b` (+right / clockwise from above).
double signedAngleYUnity(Vec a, Vec b, double tieSign) {
    const Vec ua = unit({a.x, 0.0, a.z}, {0.0, 0.0, 1.0});
    const Vec ub = unit({b.x, 0.0, b.z}, {0.0, 0.0, 1.0});
    const double d = std::clamp(ua.x * ub.x + ua.z * ub.z, -1.0, 1.0);
    const double s = ub.x * ua.z - ub.z * ua.x;
    if (d < -0.995 && std::abs(s) < 0.08) {
        return (tieSign >= 0.0 ? 1.0 : -1.0) * kPi;
    }
    return std::atan2(s, d);
}

Vec slerpDirYUnity(Vec cur, Vec dst, double alpha, double tieSign) {
    const double a = std::clamp(alpha, 0.0, 1.0);
    const double dAng = signedAngleYUnity(cur, dst, tieSign);
    return unit(rotateYUnity(cur, dAng * a * (180.0 / kPi)), {0.0, 0.0, 1.0});
}

}  // namespace

bool MannNetwork::load(const std::string& binPath, std::string* outError) {
    auto fail = [&](const std::string& msg) {
        if (outError) *outError = msg;
        loaded_ = false;
        return false;
    };

    std::ifstream in(binPath, std::ios::binary);
    if (!in) return fail("Cannot open MANN weights: " + binPath);

    char magic[4]{};
    std::uint32_t count = 0;
    in.read(magic, 4);
    in.read(reinterpret_cast<char*>(&count), 4);
    if (!in || std::memcmp(magic, "MANN", 4) != 0 || count < 58) {
        return fail("Invalid MANN binary header");
    }

    std::unordered_map<std::string, Matrix> mats;
    for (std::uint32_t i = 0; i < count; ++i) {
        std::uint32_t nameLen = 0, rows = 0, cols = 0;
        in.read(reinterpret_cast<char*>(&nameLen), 4);
        in.read(reinterpret_cast<char*>(&rows), 4);
        in.read(reinterpret_cast<char*>(&cols), 4);
        if (!in || nameLen > 64 || rows == 0 || cols == 0) return fail("Corrupt MANN matrix header");
        std::string name(nameLen, '\0');
        in.read(name.data(), std::streamsize(nameLen));
        Matrix m{int(rows), int(cols), std::vector<float>(std::size_t(rows) * std::size_t(cols))};
        in.read(reinterpret_cast<char*>(m.data.data()), std::streamsize(m.data.size() * sizeof(float)));
        if (!in) return fail("Truncated MANN matrix data: " + name);
        mats.emplace(std::move(name), std::move(m));
    }

    auto takeVec = [&](const std::string& name, int expected, std::vector<float>& dst) -> bool {
        auto it = mats.find(name);
        if (it == mats.end() || int(it->second.data.size()) != expected) return false;
        dst = std::move(it->second.data);
        return true;
    };
    auto takeMat = [&](const std::string& name, int r, int c, Matrix& dst) -> bool {
        auto it = mats.find(name);
        if (it == mats.end() || it->second.rows != r || it->second.cols != c) return false;
        dst = std::move(it->second);
        return true;
    };

    if (!takeVec("Xmean", kXDim, xMean_) || !takeVec("Xstd", kXDim, xStd_) ||
        !takeVec("Ymean", kYDim, yMean_) || !takeVec("Ystd", kYDim, yStd_) ||
        !takeMat("wc0_w", kGatingHidden, kGatingIn, wc0_w_) || !takeMat("wc0_b", kGatingHidden, 1, wc0_b_) ||
        !takeMat("wc1_w", kGatingHidden, kGatingHidden, wc1_w_) || !takeMat("wc1_b", kGatingHidden, 1, wc1_b_) ||
        !takeMat("wc2_w", kNumExperts, kGatingHidden, wc2_w_) || !takeMat("wc2_b", kNumExperts, 1, wc2_b_)) {
        return fail("Missing MANN gating/normalization matrices");
    }

    for (int e = 0; e < kNumExperts; ++e) {
        const std::string s = std::to_string(e);
        if (!takeMat("cp0_a" + s, kHDim, kXDim, cp0_a_[std::size_t(e)]) ||
            !takeMat("cp0_b" + s, kHDim, 1, cp0_b_[std::size_t(e)]) ||
            !takeMat("cp1_a" + s, kHDim, kHDim, cp1_a_[std::size_t(e)]) ||
            !takeMat("cp1_b" + s, kHDim, 1, cp1_b_[std::size_t(e)]) ||
            !takeMat("cp2_a" + s, kYDim, kHDim, cp2_a_[std::size_t(e)]) ||
            !takeMat("cp2_b" + s, kYDim, 1, cp2_b_[std::size_t(e)])) {
            return fail("Missing MANN expert matrices for expert " + s);
        }
    }

    xInvStd_.resize(kXDim);
    for (int i = 0; i < kXDim; ++i) {
        const float sd = xStd_[std::size_t(i)];
        xInvStd_[std::size_t(i)] = (std::abs(sd) > 1e-6f) ? (1.0f / sd) : 0.0f;
    }
    loaded_ = true;
    return true;
}

void MannNetwork::predict(const float* xIn, float* yOut, float* outGatingWeights,
                          float gallopLogitBias) const {
    if (!loaded_) return;

    // 1. Normalize input X
    float xn[kXDim];
    for (int i = 0; i < kXDim; ++i) {
        xn[i] = (xIn[i] - xMean_[std::size_t(i)]) * xInvStd_[std::size_t(i)];
    }

    // 2. Gating Network: 19 -> 32 (ELU) -> 32 (ELU) -> 8 (SoftMax)
    float bx[kGatingIn];
    for (int i = 0; i < kGatingIn; ++i) bx[i] = xn[kControlNeurons[std::size_t(i)]];

    float g0[kGatingHidden], g1[kGatingHidden], gLogits[kNumExperts]{};
    matVecElu(wc0_w_.data.data(), wc0_b_.data.data(), bx, g0, kGatingHidden, kGatingIn);
    matVecElu(wc1_w_.data.data(), wc1_b_.data.data(), g0, g1, kGatingHidden, kGatingHidden);
    matVecAccum(wc2_w_.data.data(), wc2_b_.data.data(), g1, gLogits, kNumExperts, kGatingHidden, 1.0f);
    gLogits[5] += gallopLogitBias;
    gLogits[1] -= gallopLogitBias * 0.6f;

    float maxLogit = gLogits[0];
    for (int e = 1; e < kNumExperts; ++e) maxLogit = std::max(maxLogit, gLogits[e]);
    float gWeights[kNumExperts];
    float gSum = 0.0f;
    for (int e = 0; e < kNumExperts; ++e) {
        gWeights[e] = std::exp(gLogits[e] - maxLogit);
        gSum += gWeights[e];
    }
    const float invGSum = gSum > 1e-8f ? (1.0f / gSum) : (1.0f / float(kNumExperts));
    for (int e = 0; e < kNumExperts; ++e) {
        gWeights[e] *= invGSum;
        if (outGatingWeights) outGatingWeights[e] = gWeights[e];
    }

    // 3. Mode-Adaptive Motion Prediction Network: sum_e g[e] * (W_e * h + b_e)
    float h0[kHDim]{};
    for (int e = 0; e < kNumExperts; ++e) {
        if (gWeights[e] <= 1e-5f) continue;
        matVecAccum(cp0_a_[std::size_t(e)].data.data(), cp0_b_[std::size_t(e)].data.data(),
                    xn, h0, kHDim, kXDim, gWeights[e]);
    }
    for (int i = 0; i < kHDim; ++i) h0[i] = elu(h0[i]);

    float h1[kHDim]{};
    for (int e = 0; e < kNumExperts; ++e) {
        if (gWeights[e] <= 1e-5f) continue;
        matVecAccum(cp1_a_[std::size_t(e)].data.data(), cp1_b_[std::size_t(e)].data.data(),
                    h0, h1, kHDim, kHDim, gWeights[e]);
    }
    for (int i = 0; i < kHDim; ++i) h1[i] = elu(h1[i]);

    float yn[kYDim]{};
    for (int e = 0; e < kNumExperts; ++e) {
        if (gWeights[e] <= 1e-5f) continue;
        matVecAccum(cp2_a_[std::size_t(e)].data.data(), cp2_b_[std::size_t(e)].data.data(),
                    h1, yn, kYDim, kHDim, gWeights[e]);
    }

    // 4. Renormalize output Y
    for (int i = 0; i < kYDim; ++i) {
        yOut[i] = yn[i] * yStd_[std::size_t(i)] + yMean_[std::size_t(i)];
    }
}

void MannNetwork::predictBatch(std::size_t count, const float* xInBatch, float* yOutBatch,
                               float* outGatingBatch, const float* gallopLogitBiases) const {
    if (!loaded_ || count == 0) return;
    if (count == 1) {
        predict(xInBatch, yOutBatch, outGatingBatch, gallopLogitBiases ? gallopLogitBiases[0] : 0.0f);
        return;
    }

    std::vector<float> xnBuf(count * std::size_t(kXDim));
    std::vector<float> h0Buf(count * std::size_t(kHDim), 0.0f);
    std::vector<float> h1Buf(count * std::size_t(kHDim), 0.0f);
    std::vector<float> ynBuf(count * std::size_t(kYDim), 0.0f);
    std::vector<std::array<float, kNumExperts>> gAll(count);

    for (std::size_t a = 0; a < count; ++a) {
        const float* xIn = xInBatch + a * std::size_t(kXDim);
        float* xn = xnBuf.data() + a * std::size_t(kXDim);
        for (int i = 0; i < kXDim; ++i) {
            xn[i] = (xIn[i] - xMean_[std::size_t(i)]) * xInvStd_[std::size_t(i)];
        }
        float bx[kGatingIn];
        for (int i = 0; i < kGatingIn; ++i) bx[i] = xn[kControlNeurons[std::size_t(i)]];

        float g0[kGatingHidden], g1[kGatingHidden], gLogits[kNumExperts]{};
        matVecElu(wc0_w_.data.data(), wc0_b_.data.data(), bx, g0, kGatingHidden, kGatingIn);
        matVecElu(wc1_w_.data.data(), wc1_b_.data.data(), g0, g1, kGatingHidden, kGatingHidden);
        matVecAccum(wc2_w_.data.data(), wc2_b_.data.data(), g1, gLogits, kNumExperts, kGatingHidden, 1.0f);
        if (gallopLogitBiases) {
            gLogits[5] += gallopLogitBiases[a];
            gLogits[1] -= gallopLogitBiases[a] * 0.6f;
        }

        float maxLogit = gLogits[0];
        for (int e = 1; e < kNumExperts; ++e) maxLogit = std::max(maxLogit, gLogits[e]);
        float gSum = 0.0f;
        for (int e = 0; e < kNumExperts; ++e) {
            gAll[a][std::size_t(e)] = std::exp(gLogits[e] - maxLogit);
            gSum += gAll[a][std::size_t(e)];
        }
        const float invGSum = gSum > 1e-8f ? (1.0f / gSum) : (1.0f / float(kNumExperts));
        for (int e = 0; e < kNumExperts; ++e) {
            gAll[a][std::size_t(e)] *= invGSum;
            if (outGatingBatch) outGatingBatch[a * std::size_t(kNumExperts) + std::size_t(e)] = gAll[a][std::size_t(e)];
        }
    }

    auto runLayer = [&](const std::array<Matrix, kNumExperts>& weights,
                        const std::array<Matrix, kNumExperts>& biases,
                        const float* inBuf, int inDim, float* outBuf, int outDim, bool applyElu) {
        tbb::parallel_for(tbb::blocked_range<int>(0, outDim, 32), [&](const tbb::blocked_range<int>& range) {
            std::vector<const float*> xPtrs(count);
            std::vector<float*> outPtrs(count);
            std::vector<float> scales(count);
            for (int e = 0; e < kNumExperts; ++e) {
                std::size_t active = 0;
                for (std::size_t a = 0; a < count; ++a) {
                    const float gw = gAll[a][std::size_t(e)];
                    if (gw <= 1e-5f) continue;
                    xPtrs[active] = inBuf + a * std::size_t(inDim);
                    outPtrs[active] = outBuf + a * std::size_t(outDim);
                    scales[active] = gw;
                    ++active;
                }
                if (active == 0) continue;
                matVecBatchAccum(weights[std::size_t(e)].data.data(), biases[std::size_t(e)].data.data(),
                                 xPtrs.data(), outPtrs.data(), scales.data(), active,
                                 range.begin(), range.end(), inDim);
            }
            if (applyElu) {
                for (std::size_t a = 0; a < count; ++a) {
                    float* dst = outBuf + a * std::size_t(outDim);
                    for (int r = range.begin(); r < range.end(); ++r) dst[r] = elu(dst[r]);
                }
            }
        });
    };

    runLayer(cp0_a_, cp0_b_, xnBuf.data(), kXDim, h0Buf.data(), kHDim, true);
    runLayer(cp1_a_, cp1_b_, h0Buf.data(), kHDim, h1Buf.data(), kHDim, true);
    runLayer(cp2_a_, cp2_b_, h1Buf.data(), kHDim, ynBuf.data(), kYDim, false);

    for (std::size_t a = 0; a < count; ++a) {
        const float* yn = ynBuf.data() + a * std::size_t(kYDim);
        float* yOut = yOutBatch + a * std::size_t(kYDim);
        for (int i = 0; i < kYDim; ++i) {
            yOut[i] = yn[i] * yStd_[std::size_t(i)] + yMean_[std::size_t(i)];
        }
    }
}

MannSkeletonBinding buildMannSkeletonBinding(const Skeleton& skeleton, const MannNetwork& network,
                                             const SkinnedMesh* bindMesh) {
    MannSkeletonBinding b;
    if (!skeleton.finalized() || !network.loaded()) return b;

    const std::size_t count = skeleton.jointCount();
    b.skelToMann.assign(count, -1);
    b.bindModels.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        const auto& j = skeleton.joint(i);
        const Mat4 loc = Mat4::fromTransform(j.bindLocal);
        b.bindModels[i] = j.parent >= 0 ? (b.bindModels[std::size_t(j.parent)] * loc) : loc;
    }

    // Converge a neutral standing Idle pose AND a steady straight Walk cycle, then mirror-symmetrize
    // the reference frames across the sagittal plane (X -> -X). Without symmetrization, MANN's
    // unconstrained Idle rollout spontaneously settles into a relaxed right-turned S-curve (~19 deg
    // chest/neck yaw, ~24 deg L/R shoulder asymmetry), whose inverse then forces the wolf's entire
    // body to twist permanently to the left during straight walking and running!
    MannAgentState idleRef;
    idleRef.initialize(network);
    const std::array<double, MannNetwork::kNumStyles> idleStyles{1.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    for (int k = 0; k < 90; ++k) {
        idleRef.step(network, 1.0 / double(MannAgentState::kFramerate), 0.0, 0.0, idleStyles);
    }
    const RootFrame2D idleRoot = RootFrame2D::from(
        idleRef.traj[MannAgentState::kRootIndex - 1].pos,
        idleRef.traj[MannAgentState::kRootIndex - 1].dir);

    MannAgentState walkRef;
    walkRef.initialize(network);
    const std::array<double, MannNetwork::kNumStyles> moveStyles{0.0, 1.0, 0.0, 0.0, 0.0, 0.0};
    for (int k = 0; k < 120; ++k) {
        walkRef.step(network, 1.0 / double(MannAgentState::kFramerate), 1.1, 0.0, moveStyles);
    }
    std::array<Vec, MannNetwork::kNumJoints> walkAvgPos{}, walkAvgFwd{}, walkAvgUp{};
    constexpr int kWalkAvgFrames = 120;
    for (int k = 0; k < kWalkAvgFrames; ++k) {
        walkRef.step(network, 1.0 / double(MannAgentState::kFramerate), 1.1, 0.0, moveStyles);
        const RootFrame2D wRoot = RootFrame2D::from(
            walkRef.traj[MannAgentState::kRootIndex - 1].pos,
            walkRef.traj[MannAgentState::kRootIndex - 1].dir);
        for (int m = 0; m < MannNetwork::kNumJoints; ++m) {
            walkAvgPos[std::size_t(m)] = walkAvgPos[std::size_t(m)] + wRoot.toLocalPos(walkRef.bonePos[std::size_t(m)]);
            walkAvgFwd[std::size_t(m)] = walkAvgFwd[std::size_t(m)] + wRoot.toLocalDir(walkRef.boneFwd[std::size_t(m)]);
            walkAvgUp[std::size_t(m)]  = walkAvgUp[std::size_t(m)]  + wRoot.toLocalDir(walkRef.boneUp[std::size_t(m)]);
        }
    }
    for (int m = 0; m < MannNetwork::kNumJoints; ++m) {
        walkAvgPos[std::size_t(m)] = walkAvgPos[std::size_t(m)] * (1.0 / double(kWalkAvgFrames));
        walkAvgFwd[std::size_t(m)] = unit(walkAvgFwd[std::size_t(m)], {1, 0, 0});
        walkAvgUp[std::size_t(m)]  = unit(walkAvgUp[std::size_t(m)], {0, 1, 0});
    }

    // Exact Left-Right mirror pairing for the 27 MANN Wolf.fbx joints:
    // Center bones (0..5 spine/head, 24..26 tail) map to themselves; R/L limbs map to their twin.
    constexpr std::array<int, MannNetwork::kNumJoints> kMirrorJoint{{
        0, 1, 2, 3, 4, 5,
        11, 12, 13, 14, 15,
        6, 7, 8, 9, 10,
        20, 21, 22, 23,
        16, 17, 18, 19,
        24, 25, 26
    }};
    auto mirrorPosU = [](Vec p) -> Vec { return {-p.x, p.y, p.z}; };
    auto mirrorFwdU = [](Vec f) -> Vec { return {f.x, -f.y, -f.z}; };
    auto mirrorUpU  = [](Vec u) -> Vec { return {-u.x, u.y, u.z}; };

    // Extract raw Idle pose in root-local Unity frame, then mirror-symmetrize both Idle and Walk references.
    std::array<Vec, MannNetwork::kNumJoints> rawIdlePos{}, rawIdleFwd{}, rawIdleUp{};
    for (int m = 0; m < MannNetwork::kNumJoints; ++m) {
        rawIdlePos[std::size_t(m)] = idleRoot.toLocalPos(idleRef.bonePos[std::size_t(m)]);
        rawIdleFwd[std::size_t(m)] = unit(idleRoot.toLocalDir(idleRef.boneFwd[std::size_t(m)]), {1, 0, 0});
        rawIdleUp[std::size_t(m)]  = unit(idleRoot.toLocalDir(idleRef.boneUp[std::size_t(m)]), {0, 1, 0});
    }

    // Align ONLY the sagittal (YZ pitch) angle of limbs and tail between wolf_mann.glb's bind pose
    // and MANN's symmetrized standing stance so:
    //   - wolf_mann.glb keeps its exact narrow timber-wolf chest/shoulder/hip lateral stance (no bulldog splay),
    //   - upper/lower legs match MANN's exact forward/back stride pitch symmetrically on both sides,
    //   - tail hangs naturally at Idle and streams horizontally during Gallop (no sky-high or sideways tail).
    constexpr std::array<int, MannNetwork::kNumJoints> kMannSagittalChild{{
        -1, -1, -1, -1, -1, -1,   // Becken..Kopf keep exact wolf_mann.glb bind silhouette
        -1,  8,  9, -1, -1,       // Oberarm_R -> Unterarm_R -> Vorderpfote_R (keep Schalterplatte narrow)
        -1, 13, 14, -1, -1,       // Oberarm_L -> Unterarm_L -> Vorderpfote_L
        17, 18, 19, -1,           // Oberschenkel_R -> Unterschenkel_R -> Pfote1_R -> Pfote2_R
        21, 22, 23, -1,           // Oberschenkel_L -> Unterschenkel_L -> Pfote1_L -> Pfote2_L
        25, 26, -1                // Schwanz -> Schwanz.001 -> Schwanz.002
    }};

    std::array<Mat4, MannNetwork::kNumJoints> idleRotInv{};
    int matched = 0;
    for (int m = 0; m < MannNetwork::kNumJoints; ++m) {
        const int skelIdx = skeleton.findJoint(kMannBoneNames[std::size_t(m)]);
        b.mannToSkel[std::size_t(m)] = skelIdx;
        if (skelIdx >= 0) {
            b.skelToMann[std::size_t(skelIdx)] = m;
            b.bindPosVoxel[std::size_t(m)] = b.bindModels[std::size_t(skelIdx)].transformPoint({0, 0, 0});
            ++matched;
        }
        const int p = kMirrorJoint[std::size_t(m)];
        const Vec symIdlePos = (rawIdlePos[std::size_t(m)] + mirrorPosU(rawIdlePos[std::size_t(p)])) * 0.5;
        const Vec symIdleFwd = unit(rawIdleFwd[std::size_t(m)] + mirrorFwdU(rawIdleFwd[std::size_t(p)]), rawIdleFwd[std::size_t(m)]);
        const Vec symIdleUp  = unit(rawIdleUp[std::size_t(m)]  + mirrorUpU(rawIdleUp[std::size_t(p)]),   rawIdleUp[std::size_t(m)]);
        b.idleBonePosUnity[std::size_t(m)] = symIdlePos;
        b.idleBoneFwdUnity[std::size_t(m)] = symIdleFwd;
        b.idleBoneUpUnity[std::size_t(m)]  = symIdleUp;

        // Spine & head (0..5) use the mirror-symmetrized straight-walk reference (level spine, zero yaw/roll bias);
        // limbs and tail use the mirror-symmetrized standing Idle reference for exact four-legged stance alignment.
        const bool isSpineOrHead = (m <= 5);
        const Vec refPosU = symIdlePos;
        const Vec refFwdU = isSpineOrHead
            ? unit(walkAvgFwd[std::size_t(m)] + mirrorFwdU(walkAvgFwd[std::size_t(p)]), symIdleFwd)
            : symIdleFwd;
        const Vec refUpU  = isSpineOrHead
            ? unit(walkAvgUp[std::size_t(m)] + mirrorUpU(walkAvgUp[std::size_t(p)]), symIdleUp)
            : symIdleUp;
        b.meanPosVoxel[std::size_t(m)] = unityToVoxel(refPosU);
        idleRotInv[std::size_t(m)] = transpose3x3(basisFromFwdUpVoxel(unityToVoxel(refFwdU), unityToVoxel(refUpU)));
        b.meanRotInv[std::size_t(m)] = idleRotInv[std::size_t(m)];
    }

    std::array<Mat4, MannNetwork::kNumJoints> alignInv;
    alignInv.fill(Mat4::identity());
    for (int m = 0; m < MannNetwork::kNumJoints; ++m) {
        const int c = kMannSagittalChild[std::size_t(m)];
        if (c < 0 || b.mannToSkel[std::size_t(m)] < 0 || b.mannToSkel[std::size_t(c)] < 0) continue;
        const Vec rawIdle = b.meanPosVoxel[std::size_t(c)] - b.meanPosVoxel[std::size_t(m)];
        const Vec rawBind = b.bindPosVoxel[std::size_t(c)] - b.bindPosVoxel[std::size_t(m)];
        // Project onto sagittal (Y, Z) plane so lateral X stance stays symmetric and narrow.
        const Vec dIdle{0.0, rawIdle.y, rawIdle.z};
        const Vec dBind{0.0, rawBind.y, rawBind.z};
        if (length(dIdle) < 1e-4 || length(dBind) < 1e-4) continue;
        alignInv[std::size_t(m)] = shortestArcMat(dBind, dIdle);
        b.meanRotInv[std::size_t(m)] = idleRotInv[std::size_t(m)] * alignInv[std::size_t(m)];
    }
    // Propagate tail tip alignment from Schwanz.001 -> Schwanz.002 so the whole tail forms one smooth arc.
    b.meanRotInv[26] = idleRotInv[26] * alignInv[25];

    b.earLSkel = skeleton.findJoint("Ohr_L");
    b.earRSkel = skeleton.findJoint("Ohr_R");
    b.jawSkel = skeleton.findJoint("Unterkiefer");
    b.tailTipSkel = skeleton.findJoint("Schwanz.003");

    b.valid = (matched >= 24);
    if (b.valid) {
        // Compute exact paw-joint to paw-pad-bottom thickness from the loaded mesh (or bind default).
        double bindMinVertZ = 0.002;
        if (bindMesh && !bindMesh->vertices.empty()) {
            bindMinVertZ = 1e30;
            for (const auto& v : bindMesh->vertices) bindMinVertZ = std::min(bindMinVertZ, v.position.z);
        }
        constexpr std::array<int, 4> kPawMann{9, 14, 19, 23}; // FR, FL, HR, HL
        for (int p = 0; p < 4; ++p) {
            const int mi = kPawMann[std::size_t(p)];
            b.pawSoleClearance[std::size_t(p)] = std::clamp(b.bindPosVoxel[std::size_t(mi)].z - bindMinVertZ, 0.002, 0.040);
        }
        // Measure exact vertical sole height in the converged standing Idle FK pose so buildSkinningPalette
        // seats all four paw pads flush on Z=0 instead of floating from bent-knee FK shortening.
        b.idleGroundOffset = 0.0;
        MannAgentState calib;
        calib.initialize(network, &b);
        SkinningPalette calibPal;
        calib.buildSkinningPalette(skeleton, b, 0.0, 0.0, 0.0, calibPal);
        double minSoleZ = 1e30;
        for (int p = 0; p < 4; ++p) {
            const int si = b.mannToSkel[std::size_t(kPawMann[std::size_t(p)])];
            if (si >= 0 && std::size_t(si) < calibPal.modelMatrices.size()) {
                minSoleZ = std::min(minSoleZ, calibPal.modelMatrices[std::size_t(si)].m[2][3] - b.pawSoleClearance[std::size_t(p)]);
            }
        }
        if (std::isfinite(minSoleZ) && minSoleZ > 0.0 && minSoleZ < 0.12) {
            b.idleGroundOffset = minSoleZ;
        }
    }
    return b;
}

void MannAgentState::initialize(const MannNetwork& network, const MannSkeletonBinding* binding) {
    if (!network.loaded()) return;
    initialized = true;
    timeAccum = 0.0;
    targetDir = {0, 0, 1};
    targetVel = {};
    trajCorrection = 1.0;
    lastRootDeltaLocal = {};
    lastYawDeltaRad = 0.0;
    prevPawLocal = {};
    hasPrevPaws = false;
    smoothedTurnRad = 0.0;
    smoothedYawRate = 0.0;
    smoothedRootSpd = 0.0;

    for (auto& pt : traj) {
        pt.pos = {};
        pt.dir = {0, 0, 1};
        pt.vel = {};
        pt.speed = 0.0;
        pt.styles = {1.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    }

    if (binding && binding->valid) {
        for (int i = 0; i < MannNetwork::kNumJoints; ++i) {
            bonePos[std::size_t(i)] = binding->idleBonePosUnity[std::size_t(i)];
            boneFwd[std::size_t(i)] = binding->idleBoneFwdUnity[std::size_t(i)];
            boneUp[std::size_t(i)]  = binding->idleBoneUpUnity[std::size_t(i)];
            boneVel[std::size_t(i)] = {};
        }
        return;
    }

    const auto& xm = network.xMean();
    for (int i = 0; i < MannNetwork::kNumJoints; ++i) {
        const std::size_t base = std::size_t(156 + i * kJointDimIn);
        bonePos[std::size_t(i)] = {xm[base + 0], xm[base + 1], xm[base + 2]};
        boneFwd[std::size_t(i)] = unit({xm[base + 3], xm[base + 4], xm[base + 5]}, {0, 0, 1});
        boneUp[std::size_t(i)]  = unit({xm[base + 6], xm[base + 7], xm[base + 8]}, {0, 1, 0});
        boneVel[std::size_t(i)] = {};
    }
}

bool MannAgentState::beginStep(const MannNetwork& network, double dt, double desiredSpeed, double turnCmd,
                               const std::array<double, MannNetwork::kNumStyles>& desiredStyles,
                               const MannSkeletonBinding* binding, float* outXIn, StepContext& outCtx) {
    if (!network.loaded()) return false;
    if (!initialized) initialize(network, binding);

    lastRootDeltaLocal = {};
    lastYawDeltaRad = 0.0;
    if (dt < 0.0) return false;
    if (dt > 0.0) {
        idleClock += dt;
        const double curSpd = length(traj[kRootIndex].vel);
        const double targetIdle = (desiredSpeed < 0.20 && curSpd < 0.30) ? 1.0 : 0.0;
        idleBlend += (targetIdle - idleBlend) * (1.0 - std::exp(-5.5 * dt));
    }

    constexpr double kStepDt = 1.0 / double(kFramerate);
    constexpr double kStepEps = 0.0005;
    timeAccum = std::min(timeAccum + dt, kStepDt * 3.5);
    if (timeAccum + kStepEps < kStepDt) return false;
    timeAccum = std::max(0.0, timeAccum - kStepDt);

    const double turn = std::clamp(turnCmd, -1.0, 1.0);
    const double clampedReqSpeed = std::clamp(desiredSpeed, 0.0, 3.35);
    const double speedFrac = std::clamp(clampedReqSpeed / 3.0, 0.0, 1.0);
    const bool stationaryIdle = (clampedReqSpeed <= 0.05) && (desiredStyles[0] > 0.5) && (desiredStyles[1] <= 0.05);
    const double effectiveTurn = stationaryIdle ? 0.0 : turn;
    // Full-range signed turn angle [-180..+180 deg] (+right / -left) matching SIGGRAPH 2018 MANN control.
    const double turnAngleRad = effectiveTurn * kPi;
    const double absTurnRad = std::abs(turnAngleRad);
    // Ramp sharpness cleanly so both 90 deg hard cuts and 180 deg hairpins trigger crisp apex braking & pivoting.
    const double sharpness = std::clamp((absTurnRad - 0.25) / 1.25, 0.0, 1.0);
    const double turnSign = (turnAngleRad >= 0.0) ? 1.0 : -1.0;

    // Physically grounded hairpin braking: dip speed into the apex for tight cuts/U-turns so the wolf
    // plants its paws and pivots sharply, then accelerate back out along the new heading.
    const double apexFactor = 1.0 - 0.52 * sharpness * speedFrac;
    const double targetSpeedMag = clampedReqSpeed * apexFactor;

    const bool control = (std::abs(effectiveTurn) > 0.01) || (clampedReqSpeed > 0.05) || (desiredStyles[1] > 0.05);
    const double dirGain = control ? (0.30 + 0.28 * sharpness) : 0.08;
    const double velGain = (clampedReqSpeed > 2.25 || sharpness > 0.15) ? 0.38 : (control ? 0.25 : 0.20);

    const Vec rootDir = unit(traj[kRootIndex].dir, {0, 0, 1});
    const double goalAngleDeg = turnAngleRad * (180.0 / kPi);
    const Vec goalDir = rotateYUnity(rootDir, goalAngleDeg);
    targetDir = slerpDirYUnity(targetDir, goalDir, dirGain, turnSign);
    // Smooth signed turn-angle slew (~75 ms to 90%): feels instantaneous to the player while preventing
    // 1-frame +180 -> -180 discontinuities from pushing MANN out of distribution under chaotic inputs.
    const double turnSlewAlpha = control ? (0.24 + 0.16 * sharpness) : 0.16;
    smoothedTurnRad += (turnAngleRad - smoothedTurnRad) * turnSlewAlpha;
    const double cmdAngleDeg = smoothedTurnRad * (180.0 / kPi);
    const double cmdAbsDeg = std::abs(cmdAngleDeg);
    const double cmdSign = (cmdAngleDeg >= 0.0) ? 1.0 : -1.0;

    const Vec goalVel = targetDir * targetSpeedMag;
    targetVel = targetVel + (goalVel - targetVel) * velGain;
    const double targetVelMag = length(targetVel);
    // Keep trajCorrection low during gallop and sharp cuts so MANN commits immediately to the new J-curve.
    const double targetTc = (clampedReqSpeed > 2.25 || sharpness > 0.12) ? 0.08 : (control ? 0.30 : 0.85);
    trajCorrection += (targetTc - trajCorrection) * 0.38;

    std::array<double, MannNetwork::kNumStyles> effStyles = desiredStyles;
    const double curMoveSpeed = std::max(targetVelMag, length(traj[kRootIndex].vel));
    if (effStyles[0] > 0.0 && curMoveSpeed > 0.18) {
        const double moveKeep = std::clamp((curMoveSpeed - 0.18) / 0.38, 0.0, 1.0);
        const double shift = effStyles[0] * moveKeep;
        effStyles[0] -= shift;
        effStyles[1] += shift;
    }
    // Smooth closed-loop Expert-5 (bounding gallop) gating assist ONLY when trapped in diagonal Trot
    // hysteresis (speed 1.10..2.85 m/s AND E5 < 0.45) while commanding straight/gentle gallop (> 2.40 m/s):
    // turns off cleanly during sharp turns so MANN's native braking/turning experts take over!
    const double actualRootSpd = length(traj[kRootIndex].vel);
    const double e5Weight = double(lastGating[5]);
    float gallopBias = 0.0f;
    if (targetSpeedMag > 2.40 && actualRootSpd > 1.10 && actualRootSpd < 2.85 &&
        e5Weight < 0.45 && absTurnRad < 0.65 && effStyles[1] > 0.75) {
        const double gap = std::clamp((2.85 - actualRootSpd) / 0.65, 0.0, 1.0);
        const double e5Need = std::clamp((0.45 - e5Weight) / 0.20, 0.0, 1.0);
        const double straight = std::clamp((0.65 - absTurnRad) / 0.30, 0.0, 1.0);
        gallopBias = float(2.6 * gap * e5Need * straight);
    }

    std::array<Vec, kPoints> blendPos;
    blendPos[kRootIndex] = traj[kRootIndex].pos;
    const double invFuture = 1.0 / double(kFuturePoints);
    // In mann_weights.bin, the 5 future trajectory samples (10 points apart) span 1.0 s (0.20 s per sample).
    constexpr double kFuturePointDt = 1.0 / double(kFuturePoints);
    // Time-horizon clamped J-curve: complete small/medium/90-deg turns within 0.24..0.40s and 180-deg
    // hairpins within ~0.72..0.88s (scaled gently with locomotion speed for natural quadruped inertia).
    const double pivotRateDeg = 185.0 + 70.0 * speedFrac;
    const double turnHorizon = std::clamp(cmdAbsDeg / pivotRateDeg, 0.24, 0.85);
    const double dirExp = 1.60 + 1.10 * sharpness;
    const double posExp = 1.85 + 0.90 * sharpness;
    const double curGoalAngDeg = signedAngleYUnity(rootDir, targetDir, cmdSign) * (180.0 / kPi);
    const double blendGoalAngDeg = (sharpness > 0.02) ? cmdAngleDeg : curGoalAngDeg;
    for (int i = kRootIndex + 1; i < kPoints; ++i) {
        const double w = double(i - kRootIndex) * invFuture; // future time in seconds [0.02 .. 1.00]
        const double u = std::clamp(w / turnHorizon, 0.0, 1.0);
        const double scalePos = 1.0 - std::pow(1.0 - w, posExp);
        const double scaleDir = 1.0 - std::pow(1.0 - w, dirExp);
        const double scaleVel = 1.0 - std::pow(1.0 - w, posExp);
        const double angFrac = 1.0 - std::pow(1.0 - u, 1.95);
        const Vec desDirAtI = rotateYUnity(rootDir, blendGoalAngDeg * angFrac);
        const Vec nextDir = slerpDirYUnity(traj[std::size_t(i)].dir, desDirAtI, scaleDir, cmdSign);
        const double tExit = std::clamp((u - 0.28) / 0.72, 0.0, 1.0);
        const double exitSmooth = tExit * tExit * (3.0 - 2.0 * tExit);
        const double desSpdAtI = (sharpness > 1e-3)
            ? (clampedReqSpeed * (apexFactor + (1.0 - apexFactor) * 0.94 * exitSmooth))
            : targetVelMag;
        const Vec desVelAtI = nextDir * desSpdAtI;
        const Vec prevStep = traj[std::size_t(i)].pos - traj[std::size_t(i - 1)].pos;
        const Vec desStep = desVelAtI * kFuturePointDt;
        blendPos[std::size_t(i)] = blendPos[std::size_t(i - 1)] + (prevStep + (desStep - prevStep) * scalePos);
        traj[std::size_t(i)].dir = nextDir;
        traj[std::size_t(i)].vel = traj[std::size_t(i)].vel + (desVelAtI - traj[std::size_t(i)].vel) * scaleVel;
    }
    for (int i = kRootIndex + 1; i < kPoints; ++i) traj[std::size_t(i)].pos = blendPos[std::size_t(i)];
    for (int i = kRootIndex; i < kPoints; ++i) {
        const double w = double(i - kRootIndex) * invFuture;
        const double u = std::clamp(w / turnHorizon, 0.0, 1.0);
        const double stBlend = std::clamp(0.15 + 0.85 * w, 0.0, 1.0);
        double sSum = 0.0;
        for (int s = 0; s < MannNetwork::kNumStyles; ++s) {
            traj[std::size_t(i)].styles[std::size_t(s)] += (effStyles[std::size_t(s)] - traj[std::size_t(i)].styles[std::size_t(s)]) * stBlend;
            sSum += traj[std::size_t(i)].styles[std::size_t(s)];
        }
        if (sSum > 1e-6) for (double& sv : traj[std::size_t(i)].styles) sv /= sSum;
        const double tExit = std::clamp((u - 0.28) / 0.72, 0.0, 1.0);
        const double exitSmooth = tExit * tExit * (3.0 - 2.0 * tExit);
        const double spdTarget = (sharpness > 1e-3)
            ? (clampedReqSpeed * (apexFactor + (1.0 - apexFactor) * 0.94 * exitSmooth))
            : targetVelMag;
        traj[std::size_t(i)].speed += (spdTarget - traj[std::size_t(i)].speed) * velGain;
    }

    const RootFrame2D curRoot = RootFrame2D::from(traj[kRootIndex].pos, traj[kRootIndex].dir);
    int cursor = 0;
    for (int s = 0; s < kPointSamples; ++s) {
        const auto& pt = traj[std::size_t(std::min(s * kPointDensity, kPoints - 1))];
        const Vec lp = curRoot.toLocalPos(pt.pos);
        const Vec ld = curRoot.toLocalDir(pt.dir);
        const Vec lv = curRoot.toLocalDir(pt.vel);
        outXIn[cursor + 0] = float(lp.x);
        outXIn[cursor + 1] = float(lp.z);
        outXIn[cursor + 2] = float(ld.x);
        outXIn[cursor + 3] = float(ld.z);
        outXIn[cursor + 4] = float(lv.x);
        outXIn[cursor + 5] = float(lv.z);
        outXIn[cursor + 6] = float(pt.speed);
        for (int st = 0; st < MannNetwork::kNumStyles; ++st) {
            outXIn[cursor + 7 + st] = float(pt.styles[std::size_t(st)]);
        }
        cursor += kTrajDimIn;
    }

    const RootFrame2D prevRoot = RootFrame2D::from(traj[kRootIndex - 1].pos, traj[kRootIndex - 1].dir);
    for (int j = 0; j < MannNetwork::kNumJoints; ++j) {
        const Vec lp = prevRoot.toLocalPos(bonePos[std::size_t(j)]);
        const Vec lf = prevRoot.toLocalDir(boneFwd[std::size_t(j)]);
        const Vec lu = prevRoot.toLocalDir(boneUp[std::size_t(j)]);
        const Vec lv = prevRoot.toLocalDir(boneVel[std::size_t(j)]);
        outXIn[cursor +  0] = float(lp.x); outXIn[cursor +  1] = float(lp.y); outXIn[cursor +  2] = float(lp.z);
        outXIn[cursor +  3] = float(lf.x); outXIn[cursor +  4] = float(lf.y); outXIn[cursor +  5] = float(lf.z);
        outXIn[cursor +  6] = float(lu.x); outXIn[cursor +  7] = float(lu.y); outXIn[cursor +  8] = float(lu.z);
        outXIn[cursor +  9] = float(lv.x); outXIn[cursor + 10] = float(lv.y); outXIn[cursor + 11] = float(lv.z);
        cursor += kJointDimIn;
    }

    outCtx = StepContext{curRoot.pos, curRoot.fwd, curRoot.right, effectiveTurn, turnAngleRad, sharpness, stationaryIdle, gallopBias, desiredStyles, binding};
    return true;
}

void MannAgentState::finishStep(const float* yOut, const StepContext& ctx) {
    constexpr double kStepDt = 1.0 / double(kFramerate);
    const RootFrame2D curRoot{ctx.curRootPos, ctx.curRootFwd, ctx.curRootRight};
    const auto& desiredStyles = ctx.desiredStyles;
    const MannSkeletonBinding* binding = ctx.binding;
    const double effectiveTurn = ctx.effectiveTurn;
    const bool stationaryIdle = ctx.stationaryIdle;

    for (int i = 0; i < kRootIndex; ++i) traj[std::size_t(i)] = traj[std::size_t(i + 1)];

    const auto& rStyles = traj[kRootIndex].styles;
    const double updateGain = std::min(
        std::pow(std::max(0.0, 1.0 - rStyles[0]), 0.25),
        std::pow(std::max(0.0, 1.0 - (rStyles[3] + rStyles[4] + rStyles[5])), 0.5)
    );
    const int rmBase = kTrajDimOut * 6 + kJointDimOut * MannNetwork::kNumJoints;
    const double rmX = updateGain * double(yOut[rmBase + 0]) * kStepDt;
    const double rmAngleDeg = updateGain * double(yOut[rmBase + 1]) * kStepDt;
    const double rmZ = updateGain * double(yOut[rmBase + 2]) * kStepDt;

    lastRootDeltaLocal.x += rmX;
    lastRootDeltaLocal.y += rmZ;
    lastYawDeltaRad += rmAngleDeg * (kPi / 180.0);

    const double instYawRate = rmAngleDeg * (kPi / 180.0) * double(kFramerate);
    const double instSpd = std::hypot(rmX, rmZ) * double(kFramerate);
    smoothedYawRate += (instYawRate - smoothedYawRate) * 0.22;
    smoothedRootSpd += (instSpd - smoothedRootSpd) * 0.22;

    const Vec localTrans{rmX, 0.0, rmZ};
    traj[kRootIndex].pos = curRoot.fromLocalPos(localTrans);
    traj[kRootIndex].dir = unit(rotateYUnity(traj[kRootIndex].dir, rmAngleDeg), {0, 0, 1});
    traj[kRootIndex].vel = curRoot.fromLocalDir(localTrans) * double(kFramerate);
    // Keep traj[kRootIndex].speed driven by the commanded speed (neuron 84 in Gating Network)
    // instead of clobbering it back down to Trot speed every frame!
    const RootFrame2D nextRoot = RootFrame2D::from(traj[kRootIndex].pos, traj[kRootIndex].dir);

    const Vec worldStep = curRoot.fromLocalDir(localTrans);
    for (int i = kRootIndex + 1; i < kPoints; ++i) {
        const Vec relPos = traj[std::size_t(i)].pos - curRoot.pos;
        traj[std::size_t(i)].pos = curRoot.pos + worldStep + rotateYUnity(relPos, rmAngleDeg);
        traj[std::size_t(i)].dir = unit(rotateYUnity(traj[std::size_t(i)].dir, rmAngleDeg), {0, 0, 1});
        traj[std::size_t(i)].vel = rotateYUnity(traj[std::size_t(i)].vel, rmAngleDeg);
    }
    for (int i = kRootIndex + 1; i < kPoints; ++i) {
        const int prevS = (i / kPointDensity) - 6;
        const int nextS = std::min(5, (i % kPointDensity == 0) ? prevS : (prevS + 1));
        const double f = double(i % kPointDensity) / double(kPointDensity);
        auto readTraj = [&](int sIdx, Vec& oPos, Vec& oDir, Vec& oVel) {
            const int b = std::clamp(sIdx, 0, 5) * kTrajDimOut;
            oPos = nextRoot.fromLocalPos({double(yOut[b + 0]), 0.0, double(yOut[b + 1])});
            oDir = nextRoot.fromLocalDir(unit({double(yOut[b + 2]), 0.0, double(yOut[b + 3])}, {0, 0, 1}));
            oVel = nextRoot.fromLocalDir({double(yOut[b + 4]), 0.0, double(yOut[b + 5])});
        };
        Vec p0, d0, v0, p1, d1, v1;
        readTraj(prevS, p0, d0, v0);
        readTraj(nextS, p1, d1, v1);
        const Vec pos = p0 + (p1 - p0) * f;
        const Vec dir = unit(d0 + (d1 - d0) * f, {0, 0, 1});
        const Vec vel = v0 + (v1 - v0) * f;
        const double tc = std::clamp(trajCorrection, 0.0, 1.0);
        traj[std::size_t(i)].pos = traj[std::size_t(i)].pos + (pos - traj[std::size_t(i)].pos) * tc;
        traj[std::size_t(i)].dir = unit(traj[std::size_t(i)].dir + (dir - traj[std::size_t(i)].dir) * tc, {0, 0, 1});
        traj[std::size_t(i)].vel = traj[std::size_t(i)].vel + (vel - traj[std::size_t(i)].vel) * tc;
    }

    const int boneBase = kTrajDimOut * 6;
    for (int j = 0; j < MannNetwork::kNumJoints; ++j) {
        const int b = boneBase + j * kJointDimOut;
        const Vec pos = curRoot.fromLocalPos({double(yOut[b + 0]), double(yOut[b + 1]), double(yOut[b + 2])});
        const Vec fwd = curRoot.fromLocalDir(unit({double(yOut[b + 3]), double(yOut[b + 4]), double(yOut[b + 5])}, {0, 0, 1}));
        const Vec up  = curRoot.fromLocalDir(unit({double(yOut[b + 6]), double(yOut[b + 7]), double(yOut[b + 8])}, {0, 1, 0}));
        const Vec vel = curRoot.fromLocalDir({double(yOut[b + 9]), double(yOut[b + 10]), double(yOut[b + 11])});

        bonePos[std::size_t(j)] = (bonePos[std::size_t(j)] + vel * kStepDt) * 0.5 + pos * 0.5;
        boneFwd[std::size_t(j)] = fwd;
        boneUp[std::size_t(j)]  = up;
        boneVel[std::size_t(j)] = vel;
    }

    if (binding && binding->valid && desiredStyles[2] < 0.05 && desiredStyles[3] < 0.05 &&
        desiredStyles[4] < 0.05 && desiredStyles[5] < 0.05) {
        const double straightFactor = std::clamp(1.0 - std::abs(effectiveTurn) / 0.10, 0.0, 1.0);
        if (stationaryIdle) {
            constexpr double kIdleLatDamp = 0.45;
            for (int j : {0, 1, 2, 3, 4, 5, 24, 25, 26}) {
                Vec lp = curRoot.toLocalPos(bonePos[std::size_t(j)]);
                Vec lf = curRoot.toLocalDir(boneFwd[std::size_t(j)]);
                Vec lu = curRoot.toLocalDir(boneUp[std::size_t(j)]);
                lp.x *= (1.0 - kIdleLatDamp);
                lf.y *= (1.0 - kIdleLatDamp);
                lf.z *= (1.0 - kIdleLatDamp);
                lu.x *= (1.0 - kIdleLatDamp);
                bonePos[std::size_t(j)] = curRoot.fromLocalPos(lp);
                boneFwd[std::size_t(j)] = curRoot.fromLocalDir(unit(lf, {(j == 4 || j == 5) ? -1.0 : 1.0, 0.0, 0.0}));
                boneUp[std::size_t(j)]  = curRoot.fromLocalDir(unit(lu, {0.0, 1.0, 0.0}));
            }
        } else if (straightFactor > 1e-3) {
            const double headPull = 0.58 * straightFactor;
            for (int j = 4; j <= 5; ++j) {
                Vec lp = curRoot.toLocalPos(bonePos[std::size_t(j)]);
                Vec lf = curRoot.toLocalDir(boneFwd[std::size_t(j)]);
                Vec lu = curRoot.toLocalDir(boneUp[std::size_t(j)]);
                lp.x *= (1.0 - headPull);
                lf.z *= (1.0 - headPull);
                lu.x *= (1.0 - headPull);
                bonePos[std::size_t(j)] = curRoot.fromLocalPos(lp);
                boneFwd[std::size_t(j)] = curRoot.fromLocalDir(unit(lf, {j >= 4 ? -1.0 : 1.0, 0.0, 0.0}));
                boneUp[std::size_t(j)]  = curRoot.fromLocalDir(unit(lu, {0.0, 1.0, 0.0}));
            }
        }
    }

    if (binding && binding->valid && desiredStyles[2] < 0.05 && desiredStyles[3] < 0.05 &&
        desiredStyles[4] < 0.05 && desiredStyles[5] < 0.05) {
        bool nonFinite = false;
        double maxVelMag = 0.0;
        for (int j = 0; j < MannNetwork::kNumJoints; ++j) {
            const Vec& bp = bonePos[std::size_t(j)];
            const Vec& bv = boneVel[std::size_t(j)];
            if (!std::isfinite(bp.x) || !std::isfinite(bp.y) || !std::isfinite(bp.z) ||
                !std::isfinite(bv.x) || !std::isfinite(bv.y) || !std::isfinite(bv.z)) {
                nonFinite = true;
                break;
            }
            maxVelMag = std::max(maxVelMag, length(bv));
        }
        const Vec pelvisL = curRoot.toLocalPos(bonePos[0]);
        const Vec chestL  = curRoot.toLocalPos(bonePos[3]);
        const bool collapsed = nonFinite || pelvisL.y < 0.25 || pelvisL.y > 0.62 ||
                               (chestL.y - pelvisL.y) > 0.14 || (chestL.y - pelvisL.y) < -0.14 ||
                               maxVelMag > 14.0;
        if (collapsed) {
            const double pull = nonFinite ? 1.0 : 0.15;
            for (int j = 0; j < MannNetwork::kNumJoints; ++j) {
                const Vec refPosW = curRoot.fromLocalPos(binding->idleBonePosUnity[std::size_t(j)]);
                const Vec refFwdW = curRoot.fromLocalDir(binding->idleBoneFwdUnity[std::size_t(j)]);
                const Vec refUpW  = curRoot.fromLocalDir(binding->idleBoneUpUnity[std::size_t(j)]);
                if (nonFinite) {
                    bonePos[std::size_t(j)] = refPosW;
                    boneFwd[std::size_t(j)] = refFwdW;
                    boneUp[std::size_t(j)]  = refUpW;
                    boneVel[std::size_t(j)] = {};
                } else {
                    bonePos[std::size_t(j)] = bonePos[std::size_t(j)] + (refPosW - bonePos[std::size_t(j)]) * pull;
                    boneFwd[std::size_t(j)] = unit(boneFwd[std::size_t(j)] + (refFwdW - boneFwd[std::size_t(j)]) * pull, refFwdW);
                    boneUp[std::size_t(j)]  = unit(boneUp[std::size_t(j)]  + (refUpW  - boneUp[std::size_t(j)])  * pull, refUpW);
                    boneVel[std::size_t(j)] = boneVel[std::size_t(j)] * (1.0 - pull);
                }
            }
            if (nonFinite) {
                targetVel = {};
                for (auto& pt : traj) { pt.pos = curRoot.pos; pt.dir = curRoot.fwd; pt.vel = {}; pt.speed = 0.0; }
            }
        }
    }

    const Vec drift{traj[kRootIndex].pos.x, 0.0, traj[kRootIndex].pos.z};
    if (length(drift) > 5.0) {
        for (auto& pt : traj) pt.pos = pt.pos - drift;
        for (auto& bp : bonePos) bp = bp - drift;
    }
}

void MannAgentState::step(const MannNetwork& network, double dt, double desiredSpeed, double turnCmd,
                          const std::array<double, MannNetwork::kNumStyles>& desiredStyles,
                          const MannSkeletonBinding* binding) {
    float xIn[MannNetwork::kXDim]{};
    StepContext ctx{};
    if (!beginStep(network, dt, desiredSpeed, turnCmd, desiredStyles, binding, xIn, ctx)) return;
    float yOut[MannNetwork::kYDim]{};
    network.predict(xIn, yOut, lastGating.data(), ctx.gallopLogitBias);
    finishStep(yOut, ctx);
}

void MannAgentState::buildSkinningPalette(const Skeleton& skeleton, const MannSkeletonBinding& binding,
                                          double lookAtYaw, double lookAtPitch, double lookAtWeight,
                                          SkinningPalette& outPalette) const {
    const std::size_t count = skeleton.jointCount();
    outPalette.modelMatrices.resize(count);
    outPalette.skinMatrices.resize(count);
    if (!binding.valid || !initialized) {
        for (std::size_t i = 0; i < count; ++i) {
            outPalette.modelMatrices[i] = binding.bindModels.size() == count ? binding.bindModels[i] : Mat4::identity();
            outPalette.skinMatrices[i] = Mat4::identity();
        }
        return;
    }

    // Lifelike procedural Idle micro-animation (breathing ribcage, dwell-and-glance head scanning,
    // fluid 4-segment tail sway, independent alert ear flicks, and subtle jaw breathing).
    // Smoothly weighted by idleBlend -> fades cleanly to 0 during Walk/Trot/Gallop locomotion.
    const double idleW = std::clamp(idleBlend, 0.0, 1.0);
    const double tIdle = idleClock;
    const double phi = idleSeed;
    const double breath = std::sin(tIdle * 2.10 + phi) + 0.28 * std::sin(tIdle * 4.20 + phi * 1.7);
    const double swayWave = std::sin(tIdle * 0.52 + phi * 1.3);
    const double rawScan = 0.62 * std::sin(tIdle * 0.92 + phi) + 0.38 * std::sin(tIdle * 1.85 + phi * 2.1);
    const double headScanYaw = std::tanh(rawScan * 1.45) * 0.24;
    const double headScanPitch = 0.085 * std::sin(tIdle * 0.80 + phi * 0.8) + 0.050 * std::sin(tIdle * 1.70 + phi * 1.4);
    const double headScanRoll = 0.075 * std::sin(tIdle * 0.68 + phi * 1.9);
    const double scanW = idleW * (1.0 - 0.80 * std::clamp(lookAtWeight, 0.0, 1.0));
    const double tailEnv = 0.65 + 0.35 * std::sin(tIdle * 0.37 + phi * 0.6);

    // Physically grounded centripetal banking & tail counterbalance rudder during sharp high-speed turns.
    // Strictly zero during straight locomotion and Idle (deadzone rejects micro gait oscillation).
    const double moveW = 1.0 - idleW;
    const double centripetal = (smoothedYawRate * smoothedRootSpd) / 9.81;
    const double bankMag = std::clamp((std::abs(centripetal) - 0.06) * 0.24, 0.0, 0.14) * moveW;
    const double bankRoll = (centripetal >= 0.0) ? bankMag : -bankMag;
    const double rudderMag = std::clamp((std::abs(smoothedYawRate) - 0.35) * 0.12, 0.0, 0.36) * moveW;
    const double tailRudderYaw = (smoothedYawRate >= 0.0) ? -rudderMag : rudderMag;
    const double sharpLookFade = 1.0 - 0.80 * std::clamp((std::abs(smoothedTurnRad) - 0.55) / 1.15, 0.0, 1.0);

    // bonePos/Fwd/Up were unpacked in the pre-step root frame (now stored at kRootIndex - 1).
    // Use rigid hierarchical FK for all child joint positions so wolf_mann.glb's exact bone lengths
    // are strictly preserved (zero joint dislocation, leg bowing, or limb stretching across retargeted proportions).
    const RootFrame2D poseRoot = RootFrame2D::from(traj[kRootIndex - 1].pos, traj[kRootIndex - 1].dir);
    for (std::size_t i = 0; i < count; ++i) {
        const auto& joint = skeleton.joint(i);
        const int mannIdx = binding.skelToMann[i];
        if (mannIdx >= 0) {
            const auto mi = std::size_t(mannIdx);
            const Vec pU = poseRoot.toLocalPos(bonePos[mi]);
            const Vec fU = poseRoot.toLocalDir(boneFwd[mi]);
            const Vec uU = poseRoot.toLocalDir(boneUp[mi]);

            Mat4 rCur = basisFromFwdUpVoxel(unityToVoxel(fU), unityToVoxel(uU));
            Mat4 rDelta = rCur * binding.meanRotInv[mi];

            if (std::abs(bankRoll) > 1e-5 || std::abs(tailRudderYaw) > 1e-5) {
                double tRoll = 0.0, tYaw = 0.0;
                if (mannIdx <= 3) { // Becken, Bauch, Bauch.001, Brust: full centripetal lean
                    tRoll = bankRoll;
                } else if (mannIdx == 4) { // Hals: counter-stabilize slightly toward horizon
                    tRoll = bankRoll * 0.65;
                } else if (mannIdx == 5) { // Kopf: predators keep eyes steadier than torso
                    tRoll = bankRoll * 0.35;
                } else if (mannIdx == 6 || mannIdx == 7 || mannIdx == 11 || mannIdx == 12 ||
                           mannIdx == 16 || mannIdx == 17 || mannIdx == 20 || mannIdx == 21) {
                    tRoll = bankRoll * 0.85;
                } else if (mannIdx == 8 || mannIdx == 13 || mannIdx == 18 || mannIdx == 22) {
                    tRoll = bankRoll * 0.50;
                } else if (mannIdx >= 24 && mannIdx <= 26) { // Schwanz..Schwanz.002: dynamic counterbalance rudder
                    static constexpr double kTailW[3]{0.45, 0.75, 1.0};
                    tRoll = bankRoll * 1.15;
                    tYaw = tailRudderYaw * kTailW[mannIdx - 24];
                }
                if (std::abs(tRoll) + std::abs(tYaw) > 1e-6) {
                    const Mat4 turnRot = Mat4::fromTransform({{}, Quat::fromEuler(0.0, tRoll, tYaw), {1, 1, 1}});
                    rDelta = turnRot * rDelta;
                }
            }

            if (idleW > 1e-3) {
                double dPitch = 0.0, dRoll = 0.0, dYaw = 0.0;
                if (mannIdx == 0) { // Becken: subtle standing weight shift
                    dRoll = 0.018 * swayWave * idleW;
                } else if (mannIdx == 1) { // Bauch: lower spine breathing
                    dPitch = 0.022 * breath * idleW;
                } else if (mannIdx == 2) { // Bauch.001: mid spine breathing + sway
                    dPitch = 0.030 * breath * idleW;
                    dYaw = 0.025 * swayWave * idleW;
                } else if (mannIdx == 3) { // Brust: ribcage expansion
                    dPitch = 0.036 * breath * idleW;
                    dYaw = 0.032 * swayWave * idleW;
                } else if (mannIdx == 4) { // Hals: neck curiosity scan (world-space angle, cumulative with spine)
                    dPitch = (-0.016 * breath * idleW) + headScanPitch * 0.55 * scanW;
                    dRoll = headScanRoll * 0.45 * scanW;
                    dYaw = (0.032 * swayWave * idleW) + headScanYaw * 0.55 * scanW;
                } else if (mannIdx == 5) { // Kopf: head dwell-and-glance curiosity (full cumulative world angle)
                    dPitch = headScanPitch * 1.15 * scanW;
                    dRoll = headScanRoll * 1.10 * scanW;
                    dYaw = (0.032 * swayWave * idleW) + headScanYaw * 1.25 * scanW;
                } else if (mannIdx >= 24 && mannIdx <= 26) { // Schwanz..Schwanz.002: cumulative fluid S-wave tail sway
                    const int seg = mannIdx - 24;
                    const double w0 = std::sin(tIdle * 2.25 + phi * 1.4);
                    const double w1 = std::sin(tIdle * 2.25 + phi * 1.4 - 0.65);
                    const double w2 = std::sin(tIdle * 2.25 + phi * 1.4 - 1.30);
                    const double cumYaw = (seg == 0) ? (0.16 * w0)
                                        : (seg == 1) ? (0.16 * w0 + 0.18 * w1)
                                                     : (0.16 * w0 + 0.18 * w1 + 0.20 * w2);
                    const double cumPitch = (0.045 + 0.030 * double(seg)) * std::cos(tIdle * 1.65 + phi * 1.4 - double(seg) * 0.55);
                    dYaw = cumYaw * tailEnv * idleW;
                    dPitch = cumPitch * idleW;
                }
                if (std::abs(dPitch) + std::abs(dRoll) + std::abs(dYaw) > 1e-6) {
                    const Mat4 idleRot = Mat4::fromTransform({{}, Quat::fromEuler(dPitch, dRoll, dYaw), {1, 1, 1}});
                    rDelta = idleRot * rDelta;
                }
            }

            // Optional smooth additive LookAt on Neck (4) and Head (5), clamped to anatomical canine range
            // and gently faded during extreme sharp turns so MANN's native head-lead never over-twists.
            if (lookAtWeight > 1e-4 && (mannIdx == 4 || mannIdx == 5)) {
                const double clampedYaw = std::clamp(lookAtYaw, -0.68, 0.68);
                const double clampedPitch = std::clamp(lookAtPitch, -0.25, 0.30);
                const double w = std::clamp(lookAtWeight, 0.0, 1.0) * sharpLookFade * (mannIdx == 5 ? 0.48 : 0.22);
                const Mat4 lookRot = Mat4::fromTransform({{}, Quat::fromEuler(clampedPitch * w, 0.0, clampedYaw * w), {1, 1, 1}});
                rDelta = lookRot * rDelta;
            }

            // Root bone (Becken) takes MANN's pelvic translation delta; in standing Idle (idleW -> 1),
            // apply calibrated idleGroundOffset so bent-knee Idle legs rest flush on Z=0 without
            // over-dropping Walk/Trot/Gallop (whose MANN pelvis height already seats stance paws at Z=0).
            Vec pV = (joint.parent >= 0)
                ? outPalette.modelMatrices[std::size_t(joint.parent)].transformPoint(joint.bindLocal.translation)
                : (binding.bindPosVoxel[mi] + (unityToVoxel(pU) - binding.meanPosVoxel[mi]) - Vec{0.0, 0.0, binding.idleGroundOffset * idleW});
            if (mannIdx == 0) {
                if (idleW > 1e-3) {
                    pV.x += 0.0055 * swayWave * idleW;
                }
                if (std::abs(bankRoll) > 1e-5) {
                    pV.x += 0.045 * std::sin(bankRoll);
                    pV.z -= 0.018 * std::abs(std::sin(bankRoll));
                }
            }

            // Front & hind paws (Vorderpfote_R/L, Vorderpfote_R/L_end, Pfote2_R/L):
            // In wolf_mann.glb these bones are horizontal paw pads (+Y forward), whereas in MANN mocap
            // they are steeply angled metacarpal segments whose roll/twist would bend horizontal pads sideways.
            // Keep paws aligned in the sagittal plane: flat when planted near ground, gently flexed downward when lifted.
            const bool isFrontPaw = (mannIdx == 9 || mannIdx == 10 || mannIdx == 14 || mannIdx == 15);
            const bool isHindPaw  = (mannIdx == 19 || mannIdx == 23);
            if (isFrontPaw || isHindPaw) {
                const double soleClear = isFrontPaw ? binding.pawSoleClearance[0] : binding.pawSoleClearance[2];
                const double pawLift = std::clamp(((pV.z - soleClear) - 0.015) / 0.14, 0.0, 1.0);
                // Extract clean sagittal flexion pitch from MANN's delta rotation, clamped to anatomical paw range,
                // while zeroing out lateral roll/yaw twist so paws never bend sideways like a banana.
                const Vec pitchedFwd = rDelta.transformDirection({0.0, 1.0, 0.0});
                const double rawPitch = std::atan2(pitchedFwd.z, std::max(0.15, pitchedFwd.y));
                const double pawPitch = pawLift * std::clamp(rawPitch - 0.35 * pawLift, -0.75, 0.20);
                rDelta = Mat4::fromTransform({{}, Quat::fromEuler(pawPitch, 0.0, 0.0), {1, 1, 1}});
            }

            Mat4 bindRot = binding.bindModels[i];
            bindRot.m[0][3] = bindRot.m[1][3] = bindRot.m[2][3] = 0.0;
            Mat4 model = rDelta * bindRot;
            model.m[0][3] = pV.x;
            model.m[1][3] = pV.y;
            model.m[2][3] = pV.z;
            outPalette.modelMatrices[i] = model;
        } else {
            // Secondary child bones (ears, jaw, tail tip, eyes, claws) follow parent with subtle Idle & turn life.
            Transform localT = joint.bindLocal;
            if (int(i) == binding.tailTipSkel && std::abs(tailRudderYaw) > 1e-5) {
                localT.rotation = localT.rotation * Quat::fromEuler(0.0, 0.0, tailRudderYaw * 0.28);
            }
            if (idleW > 1e-3) {
                const int idx = int(i);
                if (idx == binding.earLSkel || idx == binding.earRSkel) {
                    const bool isLeft = (idx == binding.earLSkel);
                    const double flickFreq = isLeft ? 1.37 : 1.79;
                    const double flickRaw = std::max(0.0, std::sin(tIdle * flickFreq + phi * (isLeft ? 1.1 : 2.3)));
                    const double flick = std::pow(flickRaw, 8.0) * 0.24 * idleW;
                    const double listen = std::sin(tIdle * (isLeft ? 0.83 : 0.91) + phi) * 0.07 * idleW;
                    const double sign = isLeft ? 1.0 : -1.0;
                    localT.rotation = localT.rotation * Quat::fromEuler(-flick * 0.65, sign * (flick + listen), sign * listen * 0.5);
                } else if (idx == binding.jawSkel) {
                    const double pant = (0.025 + 0.028 * (0.5 + 0.5 * std::sin(tIdle * 2.10 + phi - 0.55))) * idleW;
                    localT.rotation = localT.rotation * Quat::fromEuler(pant, 0.0, 0.0);
                } else if (idx == binding.tailTipSkel) {
                    const double tipPhase = tIdle * 2.25 + phi * 1.4 - 1.86;
                    const double tipYaw = std::sin(tipPhase) * 0.20 * tailEnv * idleW;
                    const double tipPitch = std::cos(tipPhase * 0.72) * 0.07 * idleW;
                    localT.rotation = localT.rotation * Quat::fromEuler(tipPitch, 0.0, tipYaw);
                }
            }
            const Mat4 local = Mat4::fromTransform(localT);
            outPalette.modelMatrices[i] = joint.parent >= 0
                ? (outPalette.modelMatrices[std::size_t(joint.parent)] * local)
                : local;
        }
    }

    // Ground contact clamp using exact per-paw sole clearance:
    //  - Never let any paw pad sink below Z = 0.0.
    //  - During standing Idle / Walk / Trot stance (when not in airborne gallop flight), gently settle
    //    any tiny residual gap (< 2.2 cm) so planted paw pads meet the ground shadow flush with zero hover.
    constexpr std::array<int, 4> kPawMannIndices{9, 14, 19, 23}; // Vorderpfote_R/L, Pfote2_R/L
    double minSoleZ = 1e9;
    for (int p = 0; p < 4; ++p) {
        const int si = binding.mannToSkel[std::size_t(kPawMannIndices[std::size_t(p)])];
        if (si >= 0 && std::size_t(si) < count) {
            minSoleZ = std::min(minSoleZ, outPalette.modelMatrices[std::size_t(si)].m[2][3] - binding.pawSoleClearance[std::size_t(p)]);
        }
    }
    double groundShift = 0.0;
    if (minSoleZ < 0.0) {
        groundShift = -minSoleZ;
    } else if (binding.idleGroundOffset > 1e-4 && minSoleZ < 0.036) {
        // In standing Idle, Walk, and Trot (no airborne flight phase), settle any residual positive sole
        // gap so the lowest stance paw pad always meets the ground flush (0.0 cm hover) while keeping
        // relative paw lift between stance and swing paws 100% intact. Fades cleanly to 0 for airborne Gallop!
        const double nonGallop = std::clamp(1.0 - (smoothedRootSpd - 1.95) / 0.55, 0.0, 1.0);
        const double settleW = std::max(idleW, nonGallop);
        if (settleW > 1e-3) groundShift = -minSoleZ * settleW;
    }
    for (std::size_t i = 0; i < count; ++i) {
        if (std::abs(groundShift) > 1e-7) outPalette.modelMatrices[i].m[2][3] += groundShift;
        outPalette.skinMatrices[i] = outPalette.modelMatrices[i] * skeleton.joint(i).invBindModel;
    }
}

void MannAgentState::lockRootDeltaToContacts(const MannSkeletonBinding& binding, const SkinningPalette& palette) {
    if (!binding.valid || !initialized) return;
    constexpr std::array<int, 4> kPawMannIndices{9, 14, 19, 23}; // FR, FL, HR, HL
    std::array<Vec, 4> curPaws{};
    for (int p = 0; p < 4; ++p) {
        const int si = binding.mannToSkel[std::size_t(kPawMannIndices[std::size_t(p)])];
        if (si < 0 || std::size_t(si) >= palette.modelMatrices.size()) return;
        const auto& m = palette.modelMatrices[std::size_t(si)];
        curPaws[std::size_t(p)] = {m.m[0][3], m.m[1][3], m.m[2][3]};
    }

    const double rawDx = lastRootDeltaLocal.x;
    const double rawDy = lastRootDeltaLocal.y;
    const double rawMag = std::hypot(rawDx, rawDy);
    if (!hasPrevPaws || rawMag < 1e-5) {
        prevPawLocal = curPaws;
        hasPrevPaws = true;
        return;
    }

    const double c = std::cos(lastYawDeltaRad);
    const double s = std::sin(lastYawDeltaRad);
    auto smooth01 = [](double edge0, double edge1, double x) {
        const double t = std::clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
        return t * t * (3.0 - 2.0 * t);
    };

    double sumW = 0.0, sumDx = 0.0, sumDy = 0.0;
    // Compute each paw's sole height above ground (Z=0) using its calibrated sole clearance.
    std::array<double, 4> pawLift{};
    double minLift = 1e9;
    for (int p = 0; p < 4; ++p) {
        const double restZ = binding.pawSoleClearance[std::size_t(p)];
        const double hz = std::max(curPaws[std::size_t(p)].z, prevPawLocal[std::size_t(p)].z);
        pawLift[std::size_t(p)] = hz - restZ;
        minLift = std::min(minLift, pawLift[std::size_t(p)]);
    }

    for (int p = 0; p < 4; ++p) {
        const Vec& cur = curPaws[std::size_t(p)];
        const Vec& prev = prevPawLocal[std::size_t(p)];
        const double absContact = 1.0 - smooth01(0.012, 0.044, pawLift[std::size_t(p)]);
        const double relContact = 1.0 - smooth01(0.002, 0.015, pawLift[std::size_t(p)] - minLift);
        const double contactW = absContact * (0.20 + 0.80 * relContact);
        if (contactW <= 1e-4) continue;
        // Express previous paw local pos in the yaw-rotated frame so turning adds zero false slip.
        const double prevRotX = prev.x * c - prev.y * s;
        const double prevRotY = prev.x * s + prev.y * c;
        const double lockDx = prevRotX - cur.x;
        const double lockDy = prevRotY - cur.y;
        // Only lock to paws actively pushing along the travel direction (reject swing-onset artifacts).
        if (rawDy > 0.001 && lockDy < -0.002) continue;
        if (std::hypot(lockDx, lockDy) > std::max(0.06, 2.2 * rawMag)) continue;
        sumW += contactW;
        sumDx += lockDx * contactW;
        sumDy += lockDy * contactW;
    }

    if (sumW > 1e-4) {
        const double avgDx = sumDx / sumW;
        const double avgDy = sumDy / sumW;
        // Full contact lock whenever >= 1 paw is firmly planted; smoothly release only in airborne flight.
        const double lockAlpha = smooth01(0.05, 0.40, sumW);
        double targetDy = rawDy + (avgDy - rawDy) * (0.98 * lockAlpha);
        if (rawDy > 0.0015) {
            targetDy = std::clamp(targetDy, 0.25 * rawDy, 1.45 * rawDy);
        }
        const double targetDx = rawDx + (avgDx - rawDx) * (0.60 * lockAlpha);
        lastRootDeltaLocal.x = targetDx;
        lastRootDeltaLocal.y = targetDy;
    }

    prevPawLocal = curPaws;
    hasPrevPaws = true;
}

}  // namespace voxel
