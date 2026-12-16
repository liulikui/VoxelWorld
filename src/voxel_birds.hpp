#pragma once

#include "render_coordinates.hpp"
#include "voxel_animation.hpp"
#include "world.hpp"

#include <array>
#include <cstdint>
#include <vector>

namespace voxel {

struct BirdFlockStats {
    std::size_t activeBirds{};
    std::size_t dormantBirds{};
    std::size_t activeFlocks{};
    std::array<std::size_t, 3> lodCounts{};
};

// High-precision 3-LOD watertight anatomical soaring raptor / Black Kite asset
// (seamless continuous wingtip-to-wingtip airfoil + sculpted torso/neck/head/beak/eyes +
// overlapping 3D slotted primaries + layered forked tail + 14-bone articulated wing rig).
struct BirdAsset {
    static constexpr std::size_t kJointCount = 14;
    Skeleton skeleton;
    std::array<SkinnedMesh, 3> meshLods;
};

BirdAsset makeBirdAsset();

// Ecological 3D soaring & flapping bird flocks (boids + thermal circling + flap/glide cycles)
// distributed across Grassland and Forest skies on the spherical planet, rendered via
// 3-LOD DX12 GPU Hardware Skinning (species slot 1).
class BirdFlockManager {
public:
    static constexpr std::uint32_t kSkinnedSpeciesId = 1u;

    BirdFlockManager(const Planet& planet, std::uint64_t seed);

    void reset();

    // Static bind-pose 3-LOD meshes uploaded once to VRAM via renderer->setSkinnedMeshes(..., 1).
    std::array<std::vector<GpuSkinnedVertex>, 3> gpuLodMeshes() const;

    // Appends GPU-skinned bird instances (species = 1) and 14-bone current/previous palettes
    // onto `outInstances` and `outBones` (preserving any existing entries such as wolves).
    BirdFlockStats updateGpu(const std::vector<Vec>& spawnSources, Vec focusPos, double dt,
                             std::vector<GpuSkinnedInstance>& outInstances,
                             std::vector<GpuSkinMatrix>& outBones);

    // CPU-skinned compatibility path (for headless verification tests).
    BirdFlockStats update(const std::vector<Vec>& spawnSources, double dt, std::vector<Vertex>& outVertices);

    const BirdAsset& asset() const { return asset_; }

private:
    struct SkyTileKey {
        int face{};
        int u{};
        int v{};
        bool operator==(const SkyTileKey& o) const { return face == o.face && u == o.u && v == o.v; }
    };

    struct Flock {
        std::uint64_t id{};
        SkyTileKey tileKey{};
        Vec homePos{};
        Vec homeUp{};
        Vec homeEast{};
        Vec homeNorth{};
        double orbitRadius{};
        double orbitPhase{};
        double orbitSpeed{};   // rad/s (signed: clockwise or counter-clockwise)
        double baseAltitude{}; // AGL meters
        double homeGroundR{};
        bool dormant{};
    };

    struct Bird {
        std::uint64_t id{};
        std::uint64_t flockId{};
        Vec position{};
        Vec velocity{};
        Vec up{0, 0, 1};
        double bank{};
        double scale{1.0};
        double cruiseSpeed{};
        double flapPhase{};
        double flapFreq{};
        double glideTimer{};
        double flapWeight{};
        double altOffset{};
        double slotAngle{};
        double slotRadius{};
        double cachedGroundR{};
        double cachedSlotGroundR{};
        int lod{};
        bool hasPrevFrame{};
        Vec prevOrigin{};
        Vec prevRight{1, 0, 0};
        Vec prevForward{0, 1, 0};
        Vec prevUp{0, 0, 1};
        double prevScale{1.0};
        std::array<GpuSkinMatrix, BirdAsset::kJointCount> curBones{};
        std::array<GpuSkinMatrix, BirdAsset::kJointCount> prevBones{};
    };

    bool isBirdHabitat(Vec dir, double& outElevation) const;
    void despawnFar(const std::vector<Vec>& sources);
    void spawnFlocksNear(const std::vector<Vec>& sources);
    void stepFlocks(const std::vector<Vec>& sources, double dt);
    void evaluateBirdBones(const Bird& bird, std::array<GpuSkinMatrix, BirdAsset::kJointCount>& outBones) const;
    void computeBirdFrame(const Bird& bird, Vec& outRight, Vec& outFwd, Vec& outUp) const;

    const Planet& planet_;
    std::uint64_t baseSeed_{};
    BirdAsset asset_;
    std::uint64_t nextFlockId_{1};
    std::uint64_t nextBirdId_{1};
    std::uint64_t stepTick_{};
    double spawnCheckTimer_{};
    std::vector<Flock> flocks_;
    std::vector<Bird> birds_;
};

}  // namespace voxel
