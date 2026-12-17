#pragma once

#include "voxel_animation.hpp"
#include "voxel_mann.hpp"
#include "snow_tracks.hpp"

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

namespace voxel {

enum class WolfBehavior : std::uint8_t {
    Idle,
    Patrol,
    Trot,
    Alert,
    Howl,
    Flee,
    FollowAlpha,
};

struct WolfAsset {
    Skeleton skeleton;
    // Seamless SDF-extracted meshes with progressive 3D fur tufts:
    // LOD0 (< 28 m): high-res organic SDF + dense directional fur clumps
    // LOD1 (28-75 m): medium SDF + silhouette ruff/tail fur
    // LOD2 (> 75 m): coarse SDF silhouette
    std::array<SkinnedMesh, 3> meshLods;
    AnimationClip idleClip;
    AnimationClip alertIdleClip;
    AnimationClip walkClip;
    AnimationClip trotClip;
    AnimationClip canterClip;
    AnimationClip runClip;
    AnimationClip howlClip;
    MotionDatabase motionDb;
    // SIGGRAPH 2018 Mode-Adaptive Neural Network (MANN) quadruped controller (when assets/mann_weights.bin + wolf_mann.glb exist)
    MannNetwork mann;
    MannSkeletonBinding mannBinding;
    bool usingMann{};
};

WolfAsset makeWolfAsset();

struct WildlifeStats {
    std::size_t activeWolves{};
    std::size_t dormantWolves{};
    std::size_t activePacks{};
    std::array<std::size_t, 3> lodCounts{};
    AnimationStats animation;
};

struct WolfInfo {
    std::uint64_t id{};
    std::uint64_t packId{};
    bool isAlpha{};
    bool dormant{};
    Vec position{};
    Vec prevPosition{};
    Vec forward{0, 1, 0};
    Vec up{0, 0, 1};
    double speed{};
    double actualSpeed{};
    double scale{1.0};
    bool sprinting{};
    WolfBehavior behavior{WolfBehavior::Idle};
};

struct WolfPlayerControl {
    std::uint64_t wolfId{};
    bool active{};
    Vec desiredWorldDir{};
    double desiredSpeed{};
    bool wantHowl{};
    bool sprint{};
};

class WildlifeManager {
public:
    WildlifeManager(const Planet& planet, std::uint64_t seed, int animationThreads = 0);
    ~WildlifeManager();

    void reset();

    // CPU-skinning path (retained for headless tests).
    WildlifeStats update(const std::vector<Vec>& spawnSources, const std::vector<Vec>& threatSources,
                         double dt, std::vector<Vertex>& outVertices);
    WildlifeStats update(const std::vector<Vec>& invokers, double dt, std::vector<Vertex>& outVertices) {
        return update(invokers, invokers, dt, outVertices);
    }

    // GPU-skinning path: evaluates ONLY bone palettes in parallel on CPU (~0.15ms) and packs
    // compact per-frame bone matrices + planet-scale instance frames for DX12 hardware skinning.
    std::array<std::vector<GpuSkinnedVertex>, 3> gpuLodMeshes() const;
    WildlifeStats updateGpu(const std::vector<Vec>& spawnSources, const std::vector<Vec>& threatSources,
                            double dt, std::vector<GpuSkinnedInstance>& outInstances,
                            std::vector<GpuSkinMatrix>& outBones, SnowTracks* snow = nullptr, Vec snowFocus = {});

    std::size_t activeWolves() const { return wolves_.size(); }
    const WolfAsset& asset() const { return asset_; }

    std::vector<WolfInfo> wolfInfos() const;
    std::optional<WolfInfo> findWolf(std::uint64_t id) const;
    std::optional<std::uint64_t> pickWolf(Vec rayOrigin, Vec rayDir, double maxDistance = 160.0) const;
    std::optional<std::uint64_t> nearestWolf(Vec point, double maxDistance = 220.0) const;
    void setPlayerControl(const WolfPlayerControl& control) { playerControl_ = control; }
    const WolfPlayerControl& playerControl() const { return playerControl_; }

private:
    struct FootState {
        Vec plantedWorld{};
        Vec liftStartWorld{};
        Vec stepTargetWorld{};
        bool initialized{};
        bool swinging{};
        double swingPhase{}; // [0, 1]
    };

    struct HabitatTileKey {
        int face{};
        int u{};
        int v{};
        bool operator==(const HabitatTileKey& o) const { return face == o.face && u == o.u && v == o.v; }
    };

    struct WolfAgent {
        std::uint64_t id{};
        std::uint64_t packId{};
        HabitatTileKey tileKey{};
        bool isAlpha{};
        bool dormant{};
        Vec position{};
        Vec homePos{};
        Vec forward{0, 1, 0};
        Vec up{0, 0, 1};
        Vec groundNormal{0, 0, 1};
        Vec waypoint{};
        double speed{};
        double prevSpeed{};
        double yawRate{};
        double scale{1.0};
        double stateTimer{};
        double howlCooldown{};
        double lookAtYaw{};
        double lookAtPitch{};
        double lookAtWeight{};
        double alertCrouch{};
        double howlWeight{};
        double moveBlend{};
        // Spring-damper secondary physics & terrain slope alignment
        double bodyPitch{};
        double pelvisOffsetZ{};
        double pelvisVelZ{};
        double tailYaw{};
        double tailYawVel{};
        double tailPitch{};
        double tailPitchVel{};
        double earBounce{};
        double earBounceVel{};
        int lod{};
        bool hasPrevFrame{};
        Vec prevOrigin{};
        Vec prevRight{1, 0, 0};
        Vec prevForward{0, 1, 0};
        Vec prevUp{0, 0, 1};
        double prevScale{1.0};
        std::vector<GpuSkinMatrix> prevBones;
        MannAgentState mann{};
        double desiredSpeed{};
        double desiredTurnCmd{};
        double turnSignHint{1.0};
        double sprintCadence{1.0};
        double actualWorldSpeed{};
        std::array<double, MannNetwork::kNumStyles> desiredStyles{1.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        std::array<FootState, 4> feet{};
        std::array<SnowTracks::Paw, 4> snowPaws{};
        bool snowActive{};
        WolfBehavior behavior{WolfBehavior::Idle};
    };

    void spawnPacksNear(const std::vector<Vec>& invokers);
    void despawnFar(const std::vector<Vec>& invokers);
    void stepBehavior(double dt, const std::vector<Vec>& spawnSources, const std::vector<Vec>& threatSources);
    void updateSnowPaws(SnowTracks& snow, WolfAgent& wolf, const AnimatedInstance& pose, double dt) const;
    bool isGrasslandHabitat(Vec dir, double& outElevation) const;
    bool isGrasslandBiomeAt(Vec dir, double elevation) const;
    Vec randomGrasslandPoint(Vec origin, double minDist, double maxDist);
    double nextRand();

    struct MannArena;
    const Planet& planet_;
    std::uint64_t baseSeed_{};
    std::uint64_t rngState_{};
    std::uint64_t nextWolfId_{1};
    std::uint64_t nextPackId_{1};
    WolfAsset asset_;
    struct SnowJoint { unsigned paw{}; double weight{}; };
    std::array<int,4> snowPawJoints_{};
    std::vector<SnowJoint> snowJoints_;
    AnimationSystem animation_;
    std::unique_ptr<MannArena> mannArena_;
    std::vector<std::size_t> batchWolfIdx_;
    std::vector<MannAgentState::StepContext> batchCtx_;
    std::vector<float> batchXIn_;
    std::vector<float> batchYOut_;
    std::vector<float> batchGating_;
    std::vector<WolfAgent> wolves_;
    std::vector<AnimatedInstance> instances_;
    WolfPlayerControl playerControl_{};
    double spawnCheckTimer_{};
};

}  // namespace voxel
