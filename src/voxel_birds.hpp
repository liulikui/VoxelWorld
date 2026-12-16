#pragma once

#include "render_coordinates.hpp"
#include "world.hpp"

#include <cstdint>
#include <vector>

namespace voxel {

struct BirdFlockStats {
    std::size_t activeBirds{};
    std::size_t dormantBirds{};
    std::size_t activeFlocks{};
};

// Ecological 3D soaring & flapping bird flocks (boids + thermal circling + flap/glide cycles)
// distributed across Grassland and Forest skies on the spherical planet.
class BirdFlockManager {
public:
    BirdFlockManager(const Planet& planet, std::uint64_t seed);

    void reset();

    // Updates sky flocks near active observers (Invokers + Free camera) and appends
    // double-precision articulated bird triangles into `outVertices` with unique per-bird
    // `motionId` values for crisp TAA motion vectors and CSM ground shadows.
    BirdFlockStats update(const std::vector<Vec>& spawnSources, double dt, std::vector<Vertex>& outVertices);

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
    };

    bool isBirdHabitat(Vec dir, double& outElevation) const;
    void despawnFar(const std::vector<Vec>& sources);
    void spawnFlocksNear(const std::vector<Vec>& sources);
    void stepFlocks(const std::vector<Vec>& sources, double dt);
    void emitBirdMesh(const Bird& bird, bool detailed, std::vector<Vertex>& outVertices) const;

    const Planet& planet_;
    std::uint64_t baseSeed_{};
    std::uint64_t nextFlockId_{1};
    std::uint64_t nextBirdId_{1};
    std::uint64_t stepTick_{};
    double spawnCheckTimer_{};
    std::vector<Flock> flocks_;
    std::vector<Bird> birds_;
};

}  // namespace voxel
