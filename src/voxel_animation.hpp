#pragma once

#include "render_coordinates.hpp"
#include "terrain.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace voxel {

struct Quat {
    double x{}, y{}, z{}, w{1.0};

    static Quat identity() { return {0.0, 0.0, 0.0, 1.0}; }
    static Quat fromAxisAngle(Vec axis, double radians);
    static Quat fromEuler(double pitchX, double yawY, double rollZ);
    Quat normalized() const;
    Quat operator*(const Quat& rhs) const;
    Vec rotate(Vec v) const;
    static Quat slerp(const Quat& a, const Quat& b, double t);
};

struct Transform {
    Vec translation{};
    Quat rotation{Quat::identity()};
    Vec scale{1.0, 1.0, 1.0};

    static Transform identity() { return {}; }
    static Transform blend(const Transform& a, const Transform& b, double t);
};

struct Mat4 {
    // Row-major 4x4 matrix in double precision.
    std::array<std::array<double, 4>, 4> m{{
        {1, 0, 0, 0},
        {0, 1, 0, 0},
        {0, 0, 1, 0},
        {0, 0, 0, 1},
    }};

    static Mat4 identity() { return {}; }
    static Mat4 fromTransform(const Transform& t);
    Mat4 operator*(const Mat4& rhs) const;
    Mat4 inverseAffine() const;
    Vec transformPoint(Vec p) const;
    Vec transformDirection(Vec d) const;
};

struct Joint {
    std::string name;
    int parent{-1};
    Transform bindLocal{};
    Mat4 invBindModel{};
};

class Skeleton {
public:
    int addJoint(std::string name, int parent, Transform bindLocal);
    void finalize();

    std::size_t jointCount() const { return joints_.size(); }
    const Joint& joint(std::size_t index) const { return joints_[index]; }
    int findJoint(const std::string& name) const;
    bool finalized() const { return finalized_; }

private:
    std::vector<Joint> joints_;
    bool finalized_{};
};

struct JointKeyframe {
    double time{};
    Transform transform{};
};

struct JointTrack {
    int joint{-1};
    std::vector<JointKeyframe> keys;
};

struct AnimationClip {
    std::string name;
    double duration{1.0};
    bool loop{true};
    std::vector<JointTrack> tracks;
};

struct Pose {
    std::vector<Transform> local;
};

struct SkinningPalette {
    std::vector<Mat4> modelMatrices;
    std::vector<Mat4> skinMatrices;
};

struct SkinnedVertex {
    Vec position{};
    Vec normal{0, 0, 1};
    std::uint32_t color{0xfeffffffu};
    std::array<std::uint8_t, 4> joints{};
    std::array<float, 4> weights{1.0f, 0.0f, 0.0f, 0.0f};
};

struct SkinnedMesh {
    // Triangle list (3 vertices per triangle).
    std::vector<SkinnedVertex> vertices;
};

// GPU-native 48-byte static bind-pose vertex uploaded ONCE to VRAM for hardware skinning.
struct GpuSkinnedVertex {
    float position[3]{};
    float normal[3]{};
    std::uint32_t color{0xfaffffffu};
    std::uint8_t joints[4]{};
    float weights[4]{1.0f, 0.0f, 0.0f, 0.0f};
};
static_assert(sizeof(GpuSkinnedVertex) == 48);

// Row-major 4x4 bone skinning matrix uploaded per-frame into StructuredBuffer<float4x4> (t44).
struct GpuSkinMatrix {
    float m[16]{};
};
static_assert(sizeof(GpuSkinMatrix) == 64);

// Per-instance planet-scale double-split transform & bone palette offsets (t45).
struct GpuSkinnedInstance {
    float originHi[4]{};     // xyz = worldOrigin hi, w = worldScale
    float originLo[4]{};     // xyz = worldOrigin lo, w = 0
    float right[4]{};        // xyz = worldRight
    float forward[4]{};      // xyz = worldForward
    float up[4]{};           // xyz = worldUp
    float prevOriginHi[4]{}; // xyz = prev worldOrigin hi, w = prevScale
    float prevOriginLo[4]{}; // xyz = prev worldOrigin lo, w = hasPrev (1.0 or 0.0)
    float prevRight[4]{};
    float prevForward[4]{};
    float prevUp[4]{};
    std::uint32_t lod{};
    std::uint32_t boneOffset{};
    std::uint32_t prevBoneOffset{};
    std::uint32_t species{};
};
static_assert(sizeof(GpuSkinnedInstance) == 176);

// Synchronized 1D locomotion blend space (e.g., Idle -> Walk -> Trot -> Run).
// Normalized syncPhase in [0, 1) keeps all moving gaits in phase so blending
// between Walk/Trot/Run never stutters and stride length locks directly to ground speed.
struct LocomotionBlend {
    bool enabled{};
    const AnimationClip* idleClip{};
    std::array<const AnimationClip*, 3> gaitClips{}; // 0=Walk, 1=Trot, 2=Run
    double idleTime{};
    double syncPhase{};       // Normalized gait cycle [0, 1)
    double moveWeight{};      // 0 = pure Idle, 1 = full moving gait
    std::array<double, 3> gaitWeights{1.0, 0.0, 0.0}; // Sum to 1 when moveWeight > 0
};

// Feature descriptor for Motion Matching queries (future trajectory + velocity + gait phase).
struct MotionFeature {
    double speed{};
    double yawRate{};
    double alertWeight{};
    double gaitPhaseSin{};
    double gaitPhaseCos{};
    std::array<Vec, 3> futurePos{};    // Local predicted displacement at +0.15s, +0.35s, +0.60s
    std::array<double, 3> futureYaw{}; // Local predicted heading delta at +0.15s, +0.35s, +0.60s
};

struct MotionDatabaseFrame {
    int clipIndex{};
    int nextFrame{-1};
    double time{};
    double dt{1.0 / 30.0};
    MotionFeature feature{};
    Pose pose{};
};

class MotionDatabase {
public:
    void clear() { frames_.clear(); clipCount_ = 0; }

    // Samples an animation clip into the dense 30 Hz Motion Matching database with analytic trajectory features.
    void addClip(const Skeleton& skeleton, const AnimationClip& clip, double speed, double yawRate,
                 double alertWeight, int fps = 30);

    // Finds the lowest-cost database frame matching the desired trajectory & gait phase.
    int queryBestFrame(const MotionFeature& desired, int currentFrame, double stayBias = 0.08) const;

    std::size_t frameCount() const { return frames_.size(); }
    const MotionDatabaseFrame& frame(std::size_t idx) const { return frames_[idx]; }

private:
    std::vector<MotionDatabaseFrame> frames_;
    int clipCount_{};
};

// Critically-damped 2nd-order spring inertializer: smoothly absorbs pose/velocity discontinuities
// when Motion Matching jumps between clips without stiff linear cross-fading or foot popping.
struct InertializerState {
    bool initialized{};
    double halfLife{0.14}; // Seconds for spring offset to decay by 50%
    std::vector<Vec> posOffset;
    std::vector<Vec> posVel;
    std::vector<Vec> rotOffset; // Axis-angle rotation error vector
    std::vector<Vec> rotVel;
    Pose lastPose;
};

struct MotionMatcherState {
    bool enabled{};
    const MotionDatabase* database{};
    MotionFeature desired{};
    int currentFrame{-1};
    double frameTimeAcc{};
    double searchCooldown{};
    double searchInterval{0.08};
    double playRate{1.0};
};

// Analytical 2-bone limb IK target in character-local space (+X right, +Y forward, +Z up).
struct TwoBoneIKTarget {
    bool enabled{};
    int upperJoint{-1};     // Shoulder or Hip
    int lowerJoint{-1};     // Elbow or Knee/Stifle
    int effectorJoint{-1};  // Paw or Hock/Ankle
    Vec targetLocal{};      // Desired effector position in character-local space
    Vec poleDirection{0, -1, 0}; // Bend hint in character-local space (-Y for front elbow, +Y for hind knee)
    double weight{1.0};     // [0, 1] IK blend weight
    double distalPitch{};   // Extra local pitch on effector joint (paw toe-off / plant)
};

// Procedural LookAt, turn-curvature/banking, spring-damper secondary motion, and 4-limb IK.
struct ProceduralPoseLayer {
    // LookAt in character-local coordinates (+Y forward, +X right, +Z up).
    double lookAtYaw{};      // Radians: +left / -right around local +Z
    double lookAtPitch{};    // Radians: +up / -down around local +X
    double lookAtWeight{};   // [0, 1]
    double turnCurvature{};  // Signed spine bend into turn (radians)
    double turnBank{};       // Signed pelvis roll into fast turn (radians)
    double alertCrouch{};    // [0, 1] tense lowered stance & perked ears

    // Real-time spring-damper secondary physics & terrain slope/inertia lean.
    double pelvisOffsetZ{};  // Vertical suspension bounce (meters)
    double bodyPitch{};      // Pitch from terrain slope + accel/brake inertia (radians)
    double tailSwingYaw{};   // Spring-driven tail lateral whip (radians)
    double tailSwingPitch{}; // Spring-driven tail vertical bounce (radians)
    double earBounce{};      // Vertical inertia ear bounce (radians)

    // Optional joint indices (-1 disables that bone's procedural contribution).
    int pelvisJoint{-1};
    int lumbarJoint{-1};
    int spineJoint{-1};
    int midSpineJoint{-1};
    int chestJoint{-1};
    int neckJoint{-1};
    int neckUpperJoint{-1};
    int headJoint{-1};
    int earLJoint{-1};
    int earRJoint{-1};
    int tailBaseJoint{-1};
    int tailMidJoint{-1};
    int tailMid2Joint{-1};
    int tailTipJoint{-1};
    int tailTip2Joint{-1};

    // Analytical 2-bone IK targets (up to 4 limbs: FL, FR, BL, BR).
    std::array<TwoBoneIKTarget, 4> limbIK{};
};

struct AnimatedInstance {
    std::uint64_t id{};
    std::uint64_t motionId{};
    const Skeleton* skeleton{};
    const SkinnedMesh* mesh{};

    // Standard single/cross-fade clip playback (used when locomotion.enabled == false).
    const AnimationClip* primaryClip{};
    const AnimationClip* secondaryClip{};
    double primaryTime{};
    double secondaryTime{};
    double blendWeight{};
    double blendDuration{};
    double playbackRate{1.0};

    // Motion Matching + Critically-Damped Spring Inertialization (takes priority when enabled).
    MotionMatcherState motionMatcher{};
    InertializerState inertializer{};

    // Synchronized locomotion BlendSpace + optional state override (e.g. Howl).
    LocomotionBlend locomotion{};
    const AnimationClip* overrideClip{};
    double overrideTime{};
    double overrideWeight{}; // [0, 1] smooth blend from locomotion -> overrideClip

    // Additive LookAt, turn-curvature, banking, and alert posture.
    ProceduralPoseLayer procedural{};

    // World-space placement frame on the planet surface.
    Vec worldOrigin{};
    Vec worldRight{1, 0, 0};
    Vec worldForward{0, 1, 0};
    Vec worldUp{0, 0, 1};
    double worldScale{1.0};

    // Updated in parallel every frame.
    SkinningPalette palette;

    void play(const AnimationClip* clip, double crossFadeSeconds = 0.25, bool restartIfSame = false);
};

struct AnimationStats {
    std::size_t activeInstances{};
    std::size_t totalJoints{};
    std::size_t totalVertices{};
    int workerThreads{};
    double updateMs{};
};

void sampleAnimationClip(const Skeleton& skeleton, const AnimationClip& clip, double time, Pose& outPose);
void blendPoses(const Pose& a, const Pose& b, double alpha, Pose& outPose);
void applyProceduralLayer(const Skeleton& skeleton, const ProceduralPoseLayer& layer, Pose& pose);
void computeSkinningPalette(const Skeleton& skeleton, const Pose& pose, SkinningPalette& outPalette);

class AnimationSystem {
public:
    explicit AnimationSystem(int maxThreads = 0);

    // Advances animation clocks, evaluates BlendSpace / state overrides / LookAt / turn-lean,
    // computes hierarchical skinning matrices, and skins all active instances in parallel via TBB.
    AnimationStats update(std::vector<AnimatedInstance>& instances, double dt, std::vector<Vertex>& outVertices) const;

    // Evaluates only the skinning palettes in parallel (without CPU vertex skinning).
    AnimationStats updatePalettes(std::vector<AnimatedInstance>& instances, double dt) const;

private:
    int maxThreads_{};
};

}  // namespace voxel
