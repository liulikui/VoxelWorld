#pragma once

#include "voxel_animation.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace voxel {

// Native C++17 inference engine for SIGGRAPH 2018:
// "Mode-Adaptive Neural Networks for Quadruped Motion Control" (Zhang, Starke, Komura, Saito).
// Architecture:
//   - Gating Network:  19 -> 32 (ELU) -> 32 (ELU) -> 8 (SoftMax)
//   - Motion Network: 480 -> 512 (ELU) -> 512 (ELU) -> 363, dynamically blended across 8 experts.
class MannNetwork {
public:
    static constexpr int kXDim = 480;
    static constexpr int kHDim = 512;
    static constexpr int kYDim = 363;
    static constexpr int kGatingIn = 19;
    static constexpr int kGatingHidden = 32;
    static constexpr int kNumExperts = 8;
    static constexpr int kNumJoints = 27;
    static constexpr int kNumStyles = 6; // 0=Idle, 1=Move, 2=Jump, 3=Sit, 4=Stand, 5=Lie

    bool load(const std::string& binPath, std::string* outError = nullptr);
    bool loaded() const { return loaded_; }

    // Thread-safe const forward pass (zero heap allocation; safe inside tbb::parallel_for).
    void predict(const float* xIn, float* yOut, float* outGatingWeights = nullptr,
                 float gallopLogitBias = 0.0f) const;

    // Cache-optimal batched forward pass across `count` agents simultaneously: streams each
    // expert weight matrix from RAM once and dots each L1-hot row against all active agents via AVX2+FMA.
    void predictBatch(std::size_t count, const float* xInBatch, float* yOutBatch,
                      float* outGatingBatch = nullptr, const float* gallopLogitBiases = nullptr) const;

    const std::vector<float>& xMean() const { return xMean_; }
    const std::vector<float>& yMean() const { return yMean_; }

private:
    struct Matrix {
        int rows{};
        int cols{};
        std::vector<float> data;
    };

    bool loaded_{};
    std::vector<float> xMean_, xStd_, xInvStd_, yMean_, yStd_;
    Matrix wc0_w_, wc0_b_, wc1_w_, wc1_b_, wc2_w_, wc2_b_;
    std::array<Matrix, kNumExperts> cp0_a_, cp0_b_, cp1_a_, cp1_b_, cp2_a_, cp2_b_;
};

// Maps the 27 SIGGRAPH 2018 MANN quadruped bones to the loaded Wolf.fbx / wolf_mann.glb skeleton
// and caches bind-pose reference frames for exact delta-rotation skinning.
struct MannSkeletonBinding {
    bool valid{};
    std::array<int, MannNetwork::kNumJoints> mannToSkel{};
    std::vector<int> skelToMann;
    std::vector<Mat4> bindModels;
    std::array<Mat4, MannNetwork::kNumJoints> meanRotInv;
    std::array<Vec, MannNetwork::kNumJoints> meanPosVoxel;
    std::array<Vec, MannNetwork::kNumJoints> bindPosVoxel;
    // Secondary anatomical joint indices (for lifelike Idle ear flicks, breathing jaw, and tail tip wave)
    int earLSkel{-1};
    int earRSkel{-1};
    int jawSkel{-1};
    int tailTipSkel{-1};
    // Converged neutral four-legged standing Idle pose (Unity root-local frame) for glitch-free
    // spawn initialization and gentle OOD/collapse recovery.
    std::array<Vec, MannNetwork::kNumJoints> idleBonePosUnity;
    std::array<Vec, MannNetwork::kNumJoints> idleBoneFwdUnity;
    std::array<Vec, MannNetwork::kNumJoints> idleBoneUpUnity;
    // Exact sole calibration: distance from each paw joint {FR=9, FL=14, HR=19, HL=23} down to the
    // mesh paw pad bottom, plus vertical root drop compensating FK leg bend in standing Idle so paws
    // rest flush at Z=0 without floating (while preserving airborne gallop suspension).
    std::array<double, 4> pawSoleClearance{0.006, 0.006, 0.017, 0.017};
    double idleGroundOffset{0.0};
};

MannSkeletonBinding buildMannSkeletonBinding(const Skeleton& skeleton, const MannNetwork& network,
                                             const SkinnedMesh* bindMesh = nullptr);

// Per-agent autoregressive 60 Hz MANN quadruped controller (direct port of BioAnimation_Wolf.cs).
struct MannAgentState {
    static constexpr int kFramerate = 60;
    static constexpr int kPoints = 111;
    static constexpr int kRootIndex = 60;
    static constexpr int kFuturePoints = 50;
    static constexpr int kPointDensity = 10;
    static constexpr int kPointSamples = 12;

    struct TrajPoint {
        Vec pos{};     // Unity-local XZ plane (x=right, y=0, z=forward)
        Vec dir{0, 0, 1};
        Vec vel{};
        double speed{};
        std::array<double, MannNetwork::kNumStyles> styles{1.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    };

    bool initialized{};
    double timeAccum{};
    Vec targetDir{0, 0, 1};
    Vec targetVel{};
    double trajCorrection{1.0};
    std::array<TrajPoint, kPoints> traj{};

    // Autoregressive 27-bone state in local Unity space (pos, forward, up, velocity)
    std::array<Vec, MannNetwork::kNumJoints> bonePos{};
    std::array<Vec, MannNetwork::kNumJoints> boneFwd{};
    std::array<Vec, MannNetwork::kNumJoints> boneUp{};
    std::array<Vec, MannNetwork::kNumJoints> boneVel{};

    // Accumulated root displacement since last frame (in agent-local meters & radians)
    Vec lastRootDeltaLocal{}; // x=right, y=forward (in VoxelWorld local coords)
    double lastYawDeltaRad{};
    std::array<float, MannNetwork::kNumExperts> lastGating{};
    std::array<Vec, 4> prevPawLocal{};
    bool hasPrevPaws{false};
    double idleClock{};
    double idleSeed{};
    double idleBlend{1.0};
    double smoothedTurnRad{};  // smoothed commanded turn angle (rad, +right / -left)
    double smoothedYawRate{};  // smoothed actual root yaw rate (rad/s, +right / -left)
    double smoothedRootSpd{};  // smoothed actual native root speed (m/s)

    void initialize(const MannNetwork& network, const MannSkeletonBinding* binding = nullptr);

    // Split two-phase step API for zero-redundancy batched MANN inference across a pack of wolves.
    struct StepContext {
        Vec curRootPos{};
        Vec curRootFwd{0, 0, 1};
        Vec curRootRight{1, 0, 0};
        double effectiveTurn{};
        double turnAngleRad{};
        double sharpness{};
        bool stationaryIdle{};
        float gallopLogitBias{};
        std::array<double, MannNetwork::kNumStyles> desiredStyles{};
        const MannSkeletonBinding* binding{};
    };
    bool beginStep(const MannNetwork& network, double dt, double desiredSpeed, double turnCmd,
                   const std::array<double, MannNetwork::kNumStyles>& desiredStyles,
                   const MannSkeletonBinding* binding, float* outXIn, StepContext& outCtx);
    void finishStep(const float* yOut, const StepContext& ctx);

    // Steps the 60 Hz MANN neural controller for dt seconds given desired forward speed (m/s, native scale),
    // desired turn command [-1..+1] (+right / -left), and style weights [Idle, Move, Jump, Sit, Stand, Lie].
    void step(const MannNetwork& network, double dt, double desiredSpeed, double turnCmd,
              const std::array<double, MannNetwork::kNumStyles>& desiredStyles,
              const MannSkeletonBinding* binding = nullptr);

    // Writes the full skeleton SkinningPalette (27 MANN-driven core bones + 39 inherited child bones)
    // plus optional additive LookAt on Neck/Head.
    void buildSkinningPalette(const Skeleton& skeleton, const MannSkeletonBinding& binding,
                              double lookAtYaw, double lookAtPitch, double lookAtWeight,
                              SkinningPalette& outPalette) const;

    // Locks lastRootDeltaLocal to actual planted FK paw push-off to eliminate stance-phase foot sliding
    // while carrying airborne momentum smoothly through gallop suspension phases.
    void lockRootDeltaToContacts(const MannSkeletonBinding& binding, const SkinningPalette& palette);
};

}  // namespace voxel
