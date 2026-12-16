#include "voxel_mann.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <unordered_map>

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

void matVecAccum(const float* mat, const float* bias, const float* x, float* out, int rows, int cols, float scale) {
    for (int r = 0; r < rows; ++r) {
        const float* row = mat + std::size_t(r) * std::size_t(cols);
        float sum = bias[r];
        for (int c = 0; c < cols; ++c) sum += row[c] * x[c];
        out[r] += sum * scale;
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

    loaded_ = true;
    return true;
}

void MannNetwork::predict(const float* xIn, float* yOut, float* outGatingWeights) const {
    if (!loaded_) return;

    // 1. Normalize input X
    float xn[kXDim];
    for (int i = 0; i < kXDim; ++i) {
        const float sd = xStd_[std::size_t(i)];
        xn[i] = (std::abs(sd) > 1e-6f) ? ((xIn[i] - xMean_[std::size_t(i)]) / sd) : 0.0f;
    }

    // 2. Gating Network: 19 -> 32 (ELU) -> 32 (ELU) -> 8 (SoftMax)
    float bx[kGatingIn];
    for (int i = 0; i < kGatingIn; ++i) bx[i] = xn[kControlNeurons[std::size_t(i)]];

    float g0[kGatingHidden], g1[kGatingHidden], gLogits[kNumExperts]{};
    matVecElu(wc0_w_.data.data(), wc0_b_.data.data(), bx, g0, kGatingHidden, kGatingIn);
    matVecElu(wc1_w_.data.data(), wc1_b_.data.data(), g0, g1, kGatingHidden, kGatingHidden);
    matVecAccum(wc2_w_.data.data(), wc2_b_.data.data(), g1, gLogits, kNumExperts, kGatingHidden, 1.0f);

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

MannSkeletonBinding buildMannSkeletonBinding(const Skeleton& skeleton, const MannNetwork& network) {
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

    b.valid = (matched >= 24);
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

void MannAgentState::step(const MannNetwork& network, double dt, double desiredSpeed, double turnCmd,
                          const std::array<double, MannNetwork::kNumStyles>& desiredStyles,
                          const MannSkeletonBinding* binding) {
    if (!network.loaded()) return;
    if (!initialized) initialize(network, binding);

    lastRootDeltaLocal = {};
    lastYawDeltaRad = 0.0;
    if (dt <= 0.0) return;

    // Cap to at most 1 neural network step per frame so a transient hitch can never spiral into a stall loop!
    timeAccum = std::min(timeAccum + dt, 1.0 / double(kFramerate) * 1.5);
    constexpr double kStepDt = 1.0 / double(kFramerate);
    int stepsRun = 0;

    while (timeAccum >= kStepDt && stepsRun < 1) {
        timeAccum -= kStepDt;
        ++stepsRun;

        // 1. Predict future trajectory (port of BioAnimation_Wolf::PredictTrajectory)
        //    Keep turn angle and speed inside MANN's trained locomotion manifold so sharp turns
        //    during Flee/Alert never push xIn out-of-distribution, and smoothly decelerate in
        //    Move style before entering Idle so root brakes never slam mid-gallop.
        const double turn = std::clamp(turnCmd, -1.0, 1.0);
        const double clampedReqSpeed = std::clamp(desiredSpeed, 0.0, 2.55);
        const double speedFrac = std::clamp(clampedReqSpeed / 2.4, 0.0, 1.0);
        const double turnSlowdown = 1.0 - 0.48 * std::abs(turn) * speedFrac;
        const double targetSpeedMag = clampedReqSpeed * turnSlowdown;
        const bool stationaryIdle = (targetSpeedMag <= 0.05) && (desiredStyles[0] > 0.5) && (desiredStyles[1] <= 0.05);
        const double effectiveTurn = stationaryIdle ? 0.0 : turn;
        const double maxTurnDeg = 50.0 - 18.0 * speedFrac;

        const bool control = (std::abs(effectiveTurn) > 0.01) || (targetSpeedMag > 0.05) || (desiredStyles[1] > 0.05);
        const double dirGain = control ? 0.25 : 0.08;
        const double velGain = control ? 0.25 : 0.20;

        const Vec rootDir = unit(traj[kRootIndex].dir, {0, 0, 1});
        const Vec goalDir = rotateYUnity(rootDir, effectiveTurn * maxTurnDeg);
        targetDir = unit(targetDir + (goalDir - targetDir) * dirGain, {0, 0, 1});
        const Vec goalVel = targetDir * targetSpeedMag;
        targetVel = targetVel + (goalVel - targetVel) * velGain;
        const double targetVelMag = length(targetVel);
        // Keep future trajectory strongly anchored to MANN's predicted manifold (especially while
        // stopping/idle so stale gallop velocities can never linger and trap the network OOD).
        trajCorrection += ((control ? 0.85 : 1.0) - trajCorrection) * 0.25;

        // Avoid switching abruptly to 100% Idle style while the wolf is still running fast:
        // blend smoothly from Move -> Idle as velocity actually decelerates below 0.50 m/s.
        std::array<double, MannNetwork::kNumStyles> effStyles = desiredStyles;
        const double curMoveSpeed = std::max(targetVelMag, length(traj[kRootIndex].vel));
        if (effStyles[0] > 0.0 && curMoveSpeed > 0.18) {
            const double moveKeep = std::clamp((curMoveSpeed - 0.18) / 0.38, 0.0, 1.0);
            const double shift = effStyles[0] * moveKeep;
            effStyles[0] -= shift;
            effStyles[1] += shift;
        }

        std::array<Vec, kPoints> blendPos;
        blendPos[kRootIndex] = traj[kRootIndex].pos;
        const double invFuture = 1.0 / double(kFuturePoints);
        for (int i = kRootIndex + 1; i < kPoints; ++i) {
            const double w = double(i - kRootIndex) * invFuture;
            const double scalePos = 1.0 - std::pow(1.0 - w, 0.75);
            const double scaleDir = 1.0 - std::pow(1.0 - w, 1.25);
            const double scaleVel = 1.0 - std::pow(1.0 - w, 1.00);
            const Vec nextDir = unit(traj[std::size_t(i)].dir + (targetDir - traj[std::size_t(i)].dir) * scaleDir, {0, 0, 1});
            const Vec desVelAtI = nextDir * targetVelMag;
            const Vec prevStep = traj[std::size_t(i)].pos - traj[std::size_t(i - 1)].pos;
            const Vec desStep = desVelAtI * kStepDt;
            blendPos[std::size_t(i)] = blendPos[std::size_t(i - 1)] + (prevStep + (desStep - prevStep) * scalePos);
            traj[std::size_t(i)].dir = nextDir;
            traj[std::size_t(i)].vel = traj[std::size_t(i)].vel + (desVelAtI - traj[std::size_t(i)].vel) * scaleVel;
        }
        for (int i = kRootIndex + 1; i < kPoints; ++i) traj[std::size_t(i)].pos = blendPos[std::size_t(i)];
        for (int i = kRootIndex; i < kPoints; ++i) {
            const double w = double(i - kRootIndex) * invFuture;
            const double stBlend = std::clamp(0.15 + 0.85 * w, 0.0, 1.0);
            double sSum = 0.0;
            for (int s = 0; s < MannNetwork::kNumStyles; ++s) {
                traj[std::size_t(i)].styles[std::size_t(s)] += (effStyles[std::size_t(s)] - traj[std::size_t(i)].styles[std::size_t(s)]) * stBlend;
                sSum += traj[std::size_t(i)].styles[std::size_t(s)];
            }
            if (sSum > 1e-6) for (double& sv : traj[std::size_t(i)].styles) sv /= sSum;
            traj[std::size_t(i)].speed += (targetVelMag - traj[std::size_t(i)].speed) * velGain;
        }

        // 2. Pack 480-dim MANN input vector X
        float xIn[MannNetwork::kXDim]{};
        const RootFrame2D curRoot = RootFrame2D::from(traj[kRootIndex].pos, traj[kRootIndex].dir);
        int cursor = 0;
        for (int s = 0; s < kPointSamples; ++s) {
            const auto& pt = traj[std::size_t(std::min(s * kPointDensity, kPoints - 1))];
            const Vec lp = curRoot.toLocalPos(pt.pos);
            const Vec ld = curRoot.toLocalDir(pt.dir);
            const Vec lv = curRoot.toLocalDir(pt.vel);
            xIn[cursor + 0] = float(lp.x);
            xIn[cursor + 1] = float(lp.z);
            xIn[cursor + 2] = float(ld.x);
            xIn[cursor + 3] = float(ld.z);
            xIn[cursor + 4] = float(lv.x);
            xIn[cursor + 5] = float(lv.z);
            xIn[cursor + 6] = float(pt.speed);
            for (int st = 0; st < MannNetwork::kNumStyles; ++st) {
                xIn[cursor + 7 + st] = float(pt.styles[std::size_t(st)]);
            }
            cursor += kTrajDimIn;
        }

        const RootFrame2D prevRoot = RootFrame2D::from(traj[kRootIndex - 1].pos, traj[kRootIndex - 1].dir);
        for (int j = 0; j < MannNetwork::kNumJoints; ++j) {
            const Vec lp = prevRoot.toLocalPos(bonePos[std::size_t(j)]);
            const Vec lf = prevRoot.toLocalDir(boneFwd[std::size_t(j)]);
            const Vec lu = prevRoot.toLocalDir(boneUp[std::size_t(j)]);
            const Vec lv = prevRoot.toLocalDir(boneVel[std::size_t(j)]);
            xIn[cursor +  0] = float(lp.x); xIn[cursor +  1] = float(lp.y); xIn[cursor +  2] = float(lp.z);
            xIn[cursor +  3] = float(lf.x); xIn[cursor +  4] = float(lf.y); xIn[cursor +  5] = float(lf.z);
            xIn[cursor +  6] = float(lu.x); xIn[cursor +  7] = float(lu.y); xIn[cursor +  8] = float(lu.z);
            xIn[cursor +  9] = float(lv.x); xIn[cursor + 10] = float(lv.y); xIn[cursor + 11] = float(lv.z);
            cursor += kJointDimIn;
        }

        // 3. Run Mode-Adaptive Neural Network forward pass!
        float yOut[MannNetwork::kYDim]{};
        network.predict(xIn, yOut, lastGating.data());

        // 4. Shift past trajectory
        for (int i = 0; i < kRootIndex; ++i) traj[std::size_t(i)] = traj[std::size_t(i + 1)];

        // 5. Update root motion from MANN output
        const auto& rStyles = traj[kRootIndex].styles;
        const double updateGain = std::min(
            std::pow(std::max(0.0, 1.0 - rStyles[0]), 0.25),
            std::pow(std::max(0.0, 1.0 - (rStyles[3] + rStyles[4] + rStyles[5])), 0.5)
        );
        const int rmBase = kTrajDimOut * 6 + kJointDimOut * MannNetwork::kNumJoints;
        const double rmX = updateGain * double(yOut[rmBase + 0]) * kStepDt;
        const double rmAngleDeg = updateGain * double(yOut[rmBase + 1]) * kStepDt;
        const double rmZ = updateGain * double(yOut[rmBase + 2]) * kStepDt;

        // Accumulate root motion for VoxelWorld placement (Unity +X=right, +Z=forward -> Voxel +X=right, +Y=forward)
        lastRootDeltaLocal.x += rmX;
        lastRootDeltaLocal.y += rmZ;
        lastYawDeltaRad += rmAngleDeg * (kPi / 180.0);

        const Vec localTrans{rmX, 0.0, rmZ};
        traj[kRootIndex].pos = curRoot.fromLocalPos(localTrans);
        traj[kRootIndex].dir = unit(rotateYUnity(traj[kRootIndex].dir, rmAngleDeg), {0, 0, 1});
        traj[kRootIndex].vel = curRoot.fromLocalDir(localTrans) * double(kFramerate);
        traj[kRootIndex].speed = length(traj[kRootIndex].vel);
        const RootFrame2D nextRoot = RootFrame2D::from(traj[kRootIndex].pos, traj[kRootIndex].dir);

        // 6. Update future trajectory points with MANN predictions.
        //    Rigidly transport the prior future curve with root motion (position translation + heading/velocity
        //    rotation only; never add translational velocity onto velocity!), then blend with MANN's prediction.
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

        // 7. Unpack 27 MANN-predicted bone positions, orientations & velocities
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

        // 7a. Gentle sagittal-symmetry stabilizer for MANN's learned neural biases:
        //     - During stationary Idle, MANN's unconstrained attractor slowly twists Becken/Brust/Kopf
        //       by 20-37 deg into a permanent S-curve; a subtle pull toward the symmetrized standing
        //       Idle reference preserves natural breathing while keeping the stance square.
        //     - During straight locomotion (|turn| ~ 0), MANN's SGD-trained weights exhibit a ~17 deg
        //       leftward head bias; gently relaxing neck/head lateral yaw when going straight keeps
        //       the wolf looking straight ahead while allowing full natural head-lead during turns.
        if (binding && binding->valid && desiredStyles[2] < 0.05 && desiredStyles[3] < 0.05 &&
            desiredStyles[4] < 0.05 && desiredStyles[5] < 0.05) {
            const double straightFactor = std::clamp(1.0 - std::abs(effectiveTurn) / 0.20, 0.0, 1.0);
            if (stationaryIdle) {
                // Relax only lateral/yaw/roll asymmetry on spine, head and tail so Idle keeps
                // full vertical breathing while never twisting into a 37 deg S-curve over time.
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

        // 7b. Autoregressive manifold safety guard: if extreme steering ever nudges MANN toward
        //     sitting/rearing/collapse or non-finite values while only Idle/Move are active,
        //     gently blend the neural state back toward the converged standing Idle reference.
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

        // 8. Recenter local Unity trajectory around origin periodically to prevent float drift
        const Vec drift{traj[kRootIndex].pos.x, 0.0, traj[kRootIndex].pos.z};
        if (length(drift) > 5.0) {
            for (auto& pt : traj) pt.pos = pt.pos - drift;
            for (auto& bp : bonePos) bp = bp - drift;
        }
    }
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

            // Optional smooth additive LookAt on Neck (4) and Head (5), clamped to anatomical canine range
            if (lookAtWeight > 1e-4 && (mannIdx == 4 || mannIdx == 5)) {
                const double clampedYaw = std::clamp(lookAtYaw, -0.68, 0.68);
                const double clampedPitch = std::clamp(lookAtPitch, -0.25, 0.30);
                const double w = std::clamp(lookAtWeight, 0.0, 1.0) * (mannIdx == 5 ? 0.48 : 0.22);
                const Mat4 lookRot = Mat4::fromTransform({{}, Quat::fromEuler(clampedPitch * w, 0.0, clampedYaw * w), {1, 1, 1}});
                rDelta = lookRot * rDelta;
            }

            // Root bone (Becken) takes MANN's pelvic translation delta; all child bones attach
            // rigidly to their parent joint's FK endpoint so bone lengths never stretch or dislocate.
            const Vec pV = (joint.parent >= 0)
                ? outPalette.modelMatrices[std::size_t(joint.parent)].transformPoint(joint.bindLocal.translation)
                : (binding.bindPosVoxel[mi] + (unityToVoxel(pU) - binding.meanPosVoxel[mi]));

            // Front & hind paws (Vorderpfote_R/L, Vorderpfote_R/L_end, Pfote2_R/L):
            // In wolf_mann.glb these bones are horizontal paw pads (+Y forward), whereas in MANN mocap
            // they are steeply angled metacarpal segments whose roll/twist would bend horizontal pads sideways.
            // Keep paws aligned in the sagittal plane: flat when planted near ground, gently flexed downward when lifted.
            const bool isFrontPaw = (mannIdx == 9 || mannIdx == 10 || mannIdx == 14 || mannIdx == 15);
            const bool isHindPaw  = (mannIdx == 19 || mannIdx == 23);
            if (isFrontPaw || isHindPaw) {
                const double pawLift = std::clamp((pV.z - 0.025) / 0.14, 0.0, 1.0);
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
            // Secondary child bones (Kopf.002, Bauch.003, ears, jaw, eyes, claws, tail tip) follow parent rigidly.
            const Mat4 local = Mat4::fromTransform(joint.bindLocal);
            outPalette.modelMatrices[i] = joint.parent >= 0
                ? (outPalette.modelMatrices[std::size_t(joint.parent)] * local)
                : local;
        }
    }

    // Ground clamp: prevent planted paws from dipping below Z=0 while preserving airborne gallop lift.
    constexpr std::array<int, 4> kPawMannIndices{9, 14, 19, 23}; // Vorderpfote_R/L, Pfote2_R/L
    double minPawZ = 1e9;
    for (int pm : kPawMannIndices) {
        const int si = binding.mannToSkel[std::size_t(pm)];
        if (si >= 0 && std::size_t(si) < count) {
            minPawZ = std::min(minPawZ, outPalette.modelMatrices[std::size_t(si)].m[2][3]);
        }
    }
    const double groundLift = (minPawZ < 0.008) ? (0.008 - minPawZ) : 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        if (groundLift > 0.0) outPalette.modelMatrices[i].m[2][3] += groundLift;
        outPalette.skinMatrices[i] = outPalette.modelMatrices[i] * skeleton.joint(i).invBindModel;
    }
}

}  // namespace voxel
