#include "voxel_birds.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>
#include <unordered_set>

namespace voxel {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTau = 2.0 * kPi;
constexpr std::uint32_t kPlumageMaterialCode = 250u;

std::uint64_t splitmix64(std::uint64_t& state) {
    std::uint64_t z = (state += 0x9e3779b97f4a7c15ull);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
    return z ^ (z >> 31);
}

double randUnit(std::uint64_t& state) {
    return double(splitmix64(state) >> 11) * (1.0 / 9007199254740992.0);
}

void tangentBasis(Vec up, Vec& outEast, Vec& outNorth) {
    const Vec ref = std::abs(up.z) < 0.9 ? Vec{0.0, 0.0, 1.0} : Vec{1.0, 0.0, 0.0};
    outEast = unit(cross(ref, up));
    outNorth = unit(cross(up, outEast));
}

std::uint32_t packPlumage(Vec rgb) {
    auto byte = [](double v) -> std::uint32_t {
        return std::uint32_t(std::lround(std::clamp(v, 0.0, 1.0) * 255.0));
    };
    return byte(rgb.x) | (byte(rgb.y) << 8) | (byte(rgb.z) << 16) | ((kPlumageMaterialCode & 0xffu) << 24);
}

}  // namespace

BirdFlockManager::BirdFlockManager(const Planet& planet, std::uint64_t seed)
    : planet_(planet), baseSeed_(seed ^ 0x42697264466c6f63ull) {}

void BirdFlockManager::reset() {
    flocks_.clear();
    birds_.clear();
    nextFlockId_ = 1;
    nextBirdId_ = 1;
    stepTick_ = 0;
    spawnCheckTimer_ = 0.0;
}

bool BirdFlockManager::isBirdHabitat(Vec dir, double& outElevation) const {
    if (planet_.preset() != TerrainPreset::Ecology) return false;
    const auto surface = planet_.sampleSurface(dir, 1.0, false);
    outElevation = surface.elevation;
    const auto climate = planet_.climate(dir, surface.elevation);
    const Biome biome = climate.biome();
    if (biome != Biome::Grassland && biome != Biome::Forest) return false;
    const auto bands = vegetationElevationBands(climate, surface.elevation);
    return bands.grass > 0.25;
}

void BirdFlockManager::despawnFar(const std::vector<Vec>& sources) {
    constexpr double kDespawnDist = 480.0;
    if (sources.empty()) {
        flocks_.clear();
        birds_.clear();
        return;
    }

    std::unordered_set<std::uint64_t> keepFlocks;
    std::size_t writeFlock = 0;
    for (std::size_t i = 0; i < flocks_.size(); ++i) {
        const Vec flockSkyCenter = flocks_[i].homePos + flocks_[i].homeUp * flocks_[i].baseAltitude;
        double minDist = 1e30;
        for (const Vec& src : sources) minDist = std::min(minDist, length(flockSkyCenter - src));
        if (minDist <= kDespawnDist) {
            keepFlocks.insert(flocks_[i].id);
            if (writeFlock != i) flocks_[writeFlock] = flocks_[i];
            ++writeFlock;
        }
    }
    flocks_.resize(writeFlock);

    std::size_t writeBird = 0;
    for (std::size_t i = 0; i < birds_.size(); ++i) {
        if (keepFlocks.find(birds_[i].flockId) != keepFlocks.end()) {
            if (writeBird != i) birds_[writeBird] = birds_[i];
            ++writeBird;
        }
    }
    birds_.resize(writeBird);
}

void BirdFlockManager::spawnFlocksNear(const std::vector<Vec>& sources) {
    constexpr double kFlockTileSize = 200.0;
    constexpr double kFlockSpawnRadius = 240.0;
    constexpr double kFlockOccupancy = 0.65;
    constexpr double kFlockSpacing = 110.0;
    constexpr std::size_t kMaxTotalBirds = 88u;

    if (sources.empty() || birds_.size() >= kMaxTotalBirds) return;

    struct TileHash {
        std::size_t operator()(const SkyTileKey& k) const {
            std::uint64_t h = (std::uint64_t(std::uint32_t(k.u)) << 32) | std::uint32_t(k.v);
            h ^= std::uint64_t(k.face) * 0xabc98388fb8fac03ull;
            return std::size_t(splitmix64(h));
        }
    };
    auto tileEdge = [kFlockTileSize](int index) {
        return std::clamp(double(index) * kFlockTileSize, -planetRadius, planetRadius);
    };
    auto tileIndexAt = [kFlockTileSize](double coord) {
        return int(std::floor(std::clamp(coord, -planetRadius, std::nextafter(planetRadius, 0.0)) / kFlockTileSize));
    };
    auto cubeFaceDir = [](int face, double uCoord, double vCoord) {
        Vec d{};
        const int axis = face / 2;
        d[axis] = (face & 1) ? -planetRadius : planetRadius;
        d[(axis + 1) % 3] = uCoord;
        d[(axis + 2) % 3] = vCoord;
        return unit(d);
    };

    std::unordered_set<SkyTileKey, TileHash> occupiedTiles;
    occupiedTiles.reserve(flocks_.size());
    for (const auto& f : flocks_) occupiedTiles.insert(f.tileKey);

    struct CandidateFlock {
        SkyTileKey key{};
        Vec dir{};
        std::uint64_t seed{};
        double approxDist{};
    };
    std::unordered_map<SkyTileKey, CandidateFlock, TileHash> candidates;

    const double maxSourceRadius = planetRadius + planet_.elevationRange().upper + kFlockSpawnRadius + 240.0;
    const double seamMargin = (kFlockSpawnRadius + 2.0 * kFlockTileSize) * 2.0 / planetRadius;
    const double uvExtent = 2.0 * (kFlockSpawnRadius + kFlockTileSize);

    for (const Vec& src : sources) {
        if (length(src) > maxSourceRadius) continue;
        const Vec dir = unit(src);
        const Vec absDir{std::abs(dir.x), std::abs(dir.y), std::abs(dir.z)};
        const double major = std::max({absDir.x, absDir.y, absDir.z});
        for (int axis = 0; axis < 3; ++axis) {
            const double proj = absDir[axis];
            if (proj < 1e-6 || major - proj > seamMargin) continue;
            const int face = axis * 2 + (dir[axis] < 0.0 ? 1 : 0);
            const double u = dir[(axis + 1) % 3] * planetRadius / proj;
            const double v = dir[(axis + 2) % 3] * planetRadius / proj;
            const int uMin = tileIndexAt(u - uvExtent), uMax = tileIndexAt(u + uvExtent);
            const int vMin = tileIndexAt(v - uvExtent), vMax = tileIndexAt(v + uvExtent);
            for (int ty = vMin; ty <= vMax; ++ty) {
                for (int tx = uMin; tx <= uMax; ++tx) {
                    const SkyTileKey key{face, tx, ty};
                    if (occupiedTiles.find(key) != occupiedTiles.end()) continue;

                    std::uint64_t h = baseSeed_ ^ 0x536b79466c6f636bull ^
                                      ((std::uint64_t(std::uint32_t(tx)) << 32) | std::uint32_t(ty)) ^
                                      (std::uint64_t(face) * 0x9e3779b97f4a7c15ull);
                    splitmix64(h);
                    if (randUnit(h) >= kFlockOccupancy) continue;

                    const double u0 = tileEdge(tx), u1 = tileEdge(tx + 1);
                    const double v0 = tileEdge(ty), v1 = tileEdge(ty + 1);
                    const double uPos = u0 + (u1 - u0) * (0.20 + 0.60 * randUnit(h));
                    const double vPos = v0 + (v1 - v0) * (0.20 + 0.60 * randUnit(h));
                    const Vec flockDir = cubeFaceDir(face, uPos, vPos);
                    const double approxDist = length(flockDir - dir) * planetRadius;
                    if (approxDist > kFlockSpawnRadius + 80.0) continue;

                    auto it = candidates.find(key);
                    if (it == candidates.end()) {
                        candidates.emplace(key, CandidateFlock{key, flockDir, h, approxDist});
                    } else if (approxDist < it->second.approxDist) {
                        it->second.approxDist = approxDist;
                    }
                }
            }
        }
    }

    if (candidates.empty()) return;
    std::vector<CandidateFlock> ordered;
    ordered.reserve(candidates.size());
    for (const auto& [k, cand] : candidates) ordered.push_back(cand);
    std::sort(ordered.begin(), ordered.end(), [](const CandidateFlock& a, const CandidateFlock& b) {
        return a.approxDist < b.approxDist;
    });

    for (auto& cand : ordered) {
        if (birds_.size() + 8u > kMaxTotalBirds) break;
        double elev = 0.0;
        if (!isBirdHabitat(cand.dir, elev)) continue;
        const Vec homePos = planet_.surface(cand.dir);
        const Vec homeUp = unit(homePos);

        std::uint64_t rng = cand.seed;
        const double baseAlt = 16.0 + randUnit(rng) * 24.0; // 16..40 m AGL soaring height
        const Vec skyCenter = homePos + homeUp * baseAlt;

        double minSrcDist = 1e30;
        for (const Vec& src : sources) minSrcDist = std::min(minSrcDist, length(skyCenter - src));
        if (minSrcDist > kFlockSpawnRadius) continue;

        bool tooClose = false;
        for (const auto& existing : flocks_) {
            if (length(existing.homePos - homePos) < kFlockSpacing) {
                tooClose = true;
                break;
            }
        }
        if (tooClose) continue;

        Flock flock;
        flock.id = nextFlockId_++;
        flock.tileKey = cand.key;
        flock.homePos = homePos;
        flock.homeUp = homeUp;
        tangentBasis(homeUp, flock.homeEast, flock.homeNorth);
        flock.orbitRadius = 34.0 + randUnit(rng) * 34.0; // 34..68 m graceful sky loop
        flock.orbitPhase = randUnit(rng) * kTau;
        const double angularSpeed = (7.5 + randUnit(rng) * 3.0) / flock.orbitRadius;
        flock.orbitSpeed = (randUnit(rng) < 0.5 ? 1.0 : -1.0) * angularSpeed;
        flock.baseAltitude = baseAlt;
        flock.homeGroundR = length(homePos);
        flock.dormant = false;
        flocks_.push_back(flock);
        occupiedTiles.insert(cand.key);

        const int count = std::min<int>(14 + int(randUnit(rng) * 8.0), int(kMaxTotalBirds - birds_.size()));
        const Vec centerDir = unit(flock.homeEast * std::cos(flock.orbitPhase) + flock.homeNorth * std::sin(flock.orbitPhase));
        const Vec tangentDir = unit(cross(flock.homeUp, centerDir)) * (flock.orbitSpeed >= 0.0 ? 1.0 : -1.0);
        const Vec focalPos = homePos + (flock.homeEast * std::cos(flock.orbitPhase) + flock.homeNorth * std::sin(flock.orbitPhase)) * flock.orbitRadius
                           + homeUp * baseAlt;

        for (int m = 0; m < count; ++m) {
            Bird b;
            b.id = nextBirdId_++;
            b.flockId = flock.id;
            b.slotAngle = (randUnit(rng) - 0.5) * 1.15; // elongated arc/ribbon spread along the sky loop
            b.slotRadius = (randUnit(rng) - 0.5) * 26.0;
            b.altOffset = (randUnit(rng) - 0.5) * 16.0;
            const double ang = flock.orbitPhase + b.slotAngle;
            const double rad = std::max(14.0, flock.orbitRadius + b.slotRadius);
            const Vec offset = (flock.homeEast * std::cos(ang) + flock.homeNorth * std::sin(ang)) * rad;
            const Vec groundUnder = planet_.surface(unit(homePos + offset));
            const double groundR = length(groundUnder);
            const double targetAlt = std::max(15.0, baseAlt + b.altOffset);
            b.position = unit(groundUnder) * (groundR + targetAlt);
            b.up = unit(b.position);
            b.cachedGroundR = groundR;
            b.cachedSlotGroundR = groundR;

            const Vec localRadial = unit(offset, centerDir);
            const Vec localTang = unit(cross(b.up, localRadial), tangentDir) * (flock.orbitSpeed >= 0.0 ? 1.0 : -1.0);
            b.cruiseSpeed = 8.2 + randUnit(rng) * 3.4;
            b.velocity = localTang * b.cruiseSpeed;
            b.bank = (flock.orbitSpeed >= 0.0 ? -0.32 : 0.32) * (0.6 + 0.8 * randUnit(rng));
            b.scale = 0.88 + randUnit(rng) * 0.42; // 1.75 .. 2.60 m soaring wingspan
            b.flapPhase = randUnit(rng) * kTau;
            b.flapFreq = 3.1 + randUnit(rng) * 1.2;
            // Half the birds start gliding, half start flapping for immediate natural variety.
            const bool startGliding = (randUnit(rng) < 0.52);
            b.glideTimer = startGliding ? (1.2 + randUnit(rng) * 3.6) : -(1.0 + randUnit(rng) * 2.4);
            b.flapWeight = startGliding ? 0.0 : 1.0;
            birds_.push_back(b);
            (void)focalPos;
        }
    }
}

void BirdFlockManager::stepFlocks(const std::vector<Vec>& sources, double dt) {
    constexpr double kSleepDist = 340.0;
    constexpr double kWakeDist = 300.0;

    std::unordered_map<std::uint64_t, Flock*> flockById;
    flockById.reserve(flocks_.size());
    for (auto& f : flocks_) {
        const Vec skyCenter = f.homePos + f.homeUp * f.baseAltitude;
        double minDist = 1e30;
        for (const Vec& src : sources) minDist = std::min(minDist, length(skyCenter - src));
        if (f.dormant) {
            if (minDist < kWakeDist) f.dormant = false;
        } else if (minDist > kSleepDist) {
            f.dormant = true;
        }
        if (!f.dormant && dt > 0.0) {
            f.orbitPhase = std::fmod(f.orbitPhase + f.orbitSpeed * dt, kTau);
        }
        flockById.emplace(f.id, &f);
    }

    if (dt <= 0.0) return;
    ++stepTick_;

    for (std::size_t i = 0; i < birds_.size(); ++i) {
        auto& b = birds_[i];
        const auto it = flockById.find(b.flockId);
        if (it == flockById.end() || it->second->dormant) continue;
        const Flock& f = *it->second;

        const Vec up = unit(b.position);
        b.up = up;

        // 1. Target soaring slot along the flock's sweeping thermal ribbon (slight figure-8 wobble)
        const double ang = f.orbitPhase + b.slotAngle;
        const double wobble = 1.0 + 0.16 * std::sin(2.0 * ang + double(b.id % 7));
        const double rad = std::max(14.0, (f.orbitRadius + b.slotRadius) * wobble);
        const Vec slotOffset = (f.homeEast * std::cos(ang) + f.homeNorth * std::sin(ang)) * rad;
        const Vec slotDir = unit(f.homePos + slotOffset);
        const bool refreshGround = ((b.id + stepTick_) % 12ull) == 0ull || b.cachedGroundR <= 0.0;
        if (refreshGround) {
            b.cachedSlotGroundR = planetRadius + planet_.elevation(slotDir);
            b.cachedGroundR = planetRadius + planet_.elevation(up);
        }
        const double thermalWave = 3.5 * std::sin(ang * 1.5 + double(b.id % 11) * 0.6);
        const double desiredAgl = std::max(14.0, f.baseAltitude + b.altOffset + thermalWave);
        const Vec slotTarget = slotDir * (b.cachedSlotGroundR + desiredAgl);

        Vec steer = (slotTarget - b.position) * 0.85;

        // 2. Boids separation + alignment with nearby flockmates
        Vec sep{};
        Vec align{};
        int neighbors = 0;
        for (std::size_t j = 0; j < birds_.size(); ++j) {
            if (j == i || birds_[j].flockId != b.flockId) continue;
            const Vec diff = b.position - birds_[j].position;
            const double d = length(diff);
            if (d > 1e-4 && d < 14.0) {
                align = align + birds_[j].velocity;
                ++neighbors;
                if (d < 4.2) {
                    sep = sep + diff * ((4.2 - d) / (4.2 * d)) * 9.5;
                }
            }
        }
        if (neighbors > 0) {
            align = align * (1.0 / double(neighbors));
            steer = steer + (align - b.velocity) * 0.55;
        }
        steer = steer + sep;

        // 3. Soft terrain clearance guard (refresh ground immediately if approaching low altitude)
        double curAgl = length(b.position) - b.cachedGroundR;
        if (curAgl < 16.0 && !refreshGround) {
            b.cachedGroundR = planetRadius + planet_.elevation(up);
            curAgl = length(b.position) - b.cachedGroundR;
        }
        if (curAgl < 12.0) {
            steer = steer + up * ((12.0 - curAgl) * 3.8);
        }

        // Limit acceleration for smooth, sweeping flight curves
        const double maxAccel = 14.0;
        const double steerMag = length(steer);
        if (steerMag > maxAccel) steer = steer * (maxAccel / steerMag);

        const Vec prevVel = b.velocity;
        b.velocity = b.velocity + steer * dt;
        const double spd = length(b.velocity);
        const double clampedSpd = std::clamp(spd, b.cruiseSpeed * 0.72, b.cruiseSpeed * 1.28);
        if (spd > 1e-4) b.velocity = b.velocity * (clampedSpd / spd);

        b.position = b.position + b.velocity * dt;
        b.up = unit(b.position);

        // 4. Aerodynamic banking roll into horizontal turns
        const Vec fwd = unit(b.velocity, {0, 1, 0});
        const Vec right0 = unit(cross(fwd, b.up), {1, 0, 0});
        const Vec accel = (b.velocity - prevVel) * (1.0 / std::max(dt, 1e-4));
        const double latAccel = dot(accel, right0);
        // Positive latAccel = turning right -> bank right wing down (+bank)
        const double targetBank = std::clamp(std::atan2(latAccel, 9.81) * 1.35, -0.92, 0.92);
        b.bank += (targetBank - b.bank) * (1.0 - std::exp(-5.0 * dt));

        // 5. Natural flap / soar-glide alternation (flaps more when climbing, glides when level/diving)
        const double climbRate = dot(b.velocity, b.up);
        const bool climbingHard = climbRate > 1.35;
        if (b.glideTimer > 0.0) {
            b.glideTimer -= dt * (climbingHard ? 2.4 : 1.0);
            if (b.glideTimer <= 0.0) {
                std::uint64_t h = baseSeed_ ^ (b.id * 0x9e3779b97f4a7c15ull) ^ std::uint64_t(b.flapPhase * 1000.0);
                b.glideTimer = -(1.4 + randUnit(h) * 2.2); // flap burst for 1.4..3.6 s
            }
        } else {
            b.glideTimer += dt;
            if (b.glideTimer >= 0.0 && !climbingHard) {
                std::uint64_t h = baseSeed_ ^ (b.id * 0xbf58476d1ce4e5b9ull) ^ std::uint64_t(b.flapPhase * 1000.0);
                b.glideTimer = 2.2 + randUnit(h) * 3.8; // soaring glide for 2.2..6.0 s
            }
        }
        const double targetFlap = (b.glideTimer <= 0.0 || climbingHard) ? 1.0 : 0.0;
        b.flapWeight += (targetFlap - b.flapWeight) * (1.0 - std::exp(-6.5 * dt));
        const double activeFreq = b.flapFreq * (climbingHard ? 1.15 : 1.0);
        b.flapPhase = std::fmod(b.flapPhase + kTau * activeFreq * dt * (0.25 + 0.75 * b.flapWeight), kTau);
    }
}

void BirdFlockManager::emitBirdMesh(const Bird& bird, bool detailed, std::vector<Vertex>& outVertices) const {
    const Vec fwd = unit(bird.velocity, {0, 1, 0});
    const Vec up0 = unit(bird.up, {0, 0, 1});
    const Vec right0 = unit(cross(fwd, up0), {1, 0, 0});
    const Vec up1 = unit(cross(right0, fwd), up0);

    // Positive bank dips the right wing DOWN into a right turn.
    const double cb = std::cos(bird.bank), sb = std::sin(bird.bank);
    const Vec right = right0 * cb - up1 * sb;
    const Vec up = up1 * cb + right0 * sb;
    const double sc = bird.scale;
    const std::uint64_t mid = (2ull << 62) | bird.id;

    auto toWorld = [&](Vec local) -> Vec {
        return bird.position + (right * local.x + fwd * local.y + up * local.z) * sc;
    };

    const std::uint32_t colUpper = packPlumage({0.048, 0.052, 0.062});
    const std::uint32_t colLower = packPlumage({0.078, 0.074, 0.070});
    const std::uint32_t colTip   = packPlumage({0.034, 0.036, 0.042});

    auto pushTri = [&](Vec a, Vec b, Vec c, std::uint32_t col) {
        const Vec wa = toWorld(a), wb = toWorld(b), wc = toWorld(c);
        const Vec n = unit(cross(wb - wa, wc - wa), up);
        outVertices.push_back(Vertex{wa, n, col, mid});
        outVertices.push_back(Vertex{wb, n, col, mid});
        outVertices.push_back(Vertex{wc, n, col, mid});
    };
    auto pushDoubleQuad = [&](Vec p0, Vec p1, Vec p2, Vec p3, std::uint32_t cTop, std::uint32_t cBot) {
        // Upper face (CCW from above) + lower face (CCW from below) so wings never back-face cull.
        pushTri(p0, p1, p2, cTop);
        pushTri(p0, p2, p3, cTop);
        pushTri(p0, p2, p1, cBot);
        pushTri(p0, p3, p2, cBot);
    };
    auto pushDoubleTri = [&](Vec p0, Vec p1, Vec p2, std::uint32_t cTop, std::uint32_t cBot) {
        pushTri(p0, p1, p2, cTop);
        pushTri(p0, p2, p1, cBot);
    };

    // 1. Sleek 3D torso + head/beak (closed diamond fuselage)
    const Vec beak{0.0, 0.36, 0.015};
    const Vec headTop{0.0, 0.22, 0.042};
    const Vec headBot{0.0, 0.22, -0.020};
    const Vec chestTop{0.0, 0.06, 0.056};
    const Vec chestBot{0.0, 0.06, -0.054};
    const Vec chestL{-0.062, 0.06, 0.005};
    const Vec chestR{ 0.062, 0.06, 0.005};
    const Vec rumpTop{0.0, -0.22, 0.022};
    const Vec rumpBot{0.0, -0.22, -0.022};
    const Vec rumpL{-0.036, -0.22, 0.0};
    const Vec rumpR{ 0.036, -0.22, 0.0};

    // Head & neck
    pushTri(beak, chestL, headTop, colUpper);
    pushTri(beak, headTop, chestR, colUpper);
    pushTri(beak, headBot, chestL, colLower);
    pushTri(beak, chestR, headBot, colLower);
    pushTri(headTop, chestL, chestTop, colUpper);
    pushTri(headTop, chestTop, chestR, colUpper);
    pushTri(headBot, chestBot, chestL, colLower);
    pushTri(headBot, chestR, chestBot, colLower);

    // Mid-body to rump
    pushTri(chestTop, chestL, rumpL, colUpper);
    pushTri(chestTop, rumpL, rumpTop, colUpper);
    pushTri(chestTop, rumpTop, rumpR, colUpper);
    pushTri(chestTop, rumpR, chestR, colUpper);
    pushTri(chestBot, rumpL, chestL, colLower);
    pushTri(chestBot, rumpBot, rumpL, colLower);
    pushTri(chestBot, rumpR, rumpBot, colLower);
    pushTri(chestBot, chestR, rumpR, colLower);

    // 2. Broad, slightly notched soaring tail fan
    const Vec tailRootL{-0.034, -0.21, 0.004};
    const Vec tailRootR{ 0.034, -0.21, 0.004};
    const Vec tailTipL{-0.145, -0.47, 0.012};
    const Vec tailTipM{ 0.000, -0.43, 0.010};
    const Vec tailTipR{ 0.145, -0.47, 0.012};
    pushDoubleQuad(tailRootL, tailTipL, tailTipM, tailRootR, colUpper, colLower);
    pushDoubleTri(tailRootR, tailTipM, tailTipR, colUpper, colLower);

    // 3. Articulated 2-segment wings (inner arm + lagged outer hand + 4 spread primary wingtip feathers)
    const double rawInner = std::sin(bird.flapPhase) - 0.18 * std::sin(2.0 * bird.flapPhase);
    const double rawOuter = std::sin(bird.flapPhase - 0.90) - 0.14 * std::sin(2.0 * (bird.flapPhase - 0.90));
    const double glideDihedral = 0.12 + 0.05 * std::sin(bird.flapPhase * 0.5);
    const double innerAngle = glideDihedral + (0.64 * rawInner + 0.06 - glideDihedral) * bird.flapWeight;
    const double outerAngle = innerAngle + (-0.18 + (0.62 * rawOuter + 0.12) * bird.flapWeight);

    const double c1 = std::cos(innerAngle), s1 = std::sin(innerAngle);
    const double c2 = std::cos(outerAngle), s2 = std::sin(outerAngle);

    for (double side : {-1.0, 1.0}) {
        const Vec shLead{side * 0.055,  0.11, 0.014};
        const Vec shTrail{side * 0.050, -0.15, 0.004};

        // Inner wing span = 0.38 m
        const double dx1 = side * 0.38 * c1;
        const double dz1 = 0.38 * s1;
        const Vec wrLead{shLead.x + dx1,  0.14, shLead.z + dz1};
        const Vec wrTrail{shTrail.x + dx1, -0.12, shTrail.z + dz1};
        pushDoubleQuad(shLead, wrLead, wrTrail, shTrail, colUpper, colLower);

        // Outer wing / hand span = 0.44 m, swept gracefully backward
        const double dx2 = side * 0.44 * c2;
        const double dz2 = 0.44 * s2;
        const Vec tipLead{wrLead.x + dx2,  -0.01, wrLead.z + dz2};
        const Vec tipTrail{wrTrail.x + dx2, -0.15, wrTrail.z + dz2};
        pushDoubleQuad(wrLead, tipLead, tipTrail, wrTrail, colUpper, colLower);

        // 4 fanned primary wingtip feathers for nearby birds (sub-pixel beyond ~115 m, where a clean swept tip reads crisper)
        if (detailed) {
            for (int f = 0; f < 4; ++f) {
                const double t0 = double(f) / 4.0;
                const double t1 = double(f + 1) / 4.0;
                const Vec baseA = tipLead + (tipTrail - tipLead) * t0;
                const Vec baseB = tipLead + (tipTrail - tipLead) * (t0 + (t1 - t0) * 0.72);
                const double featherLen = 0.21 - 0.035 * f;
                const double sweepBack = -0.03 - 0.055 * f;
                const double tipLift = 0.025 * (1.0 - 0.25 * f); // subtle aero wingtip curl
                const Vec fTip{
                    baseA.x + side * featherLen * c2,
                    baseA.y + sweepBack,
                    baseA.z + featherLen * s2 + tipLift
                };
                pushDoubleTri(baseA, fTip, baseB, colTip, colTip);
            }
        } else {
            const Vec fTip{tipLead.x + side * 0.16 * c2, tipLead.y - 0.07, tipLead.z + 0.16 * s2 + 0.02};
            pushDoubleTri(tipLead, fTip, tipTrail, colTip, colTip);
        }
    }
}

BirdFlockStats BirdFlockManager::update(const std::vector<Vec>& spawnSources, double dt, std::vector<Vertex>& outVertices) {
    BirdFlockStats stats{};
    if (planet_.preset() != TerrainPreset::Ecology) return stats;

    const double clampedDt = std::clamp(dt, 0.0, 0.05);
    spawnCheckTimer_ -= clampedDt;
    if (spawnCheckTimer_ <= 0.0) {
        despawnFar(spawnSources);
        spawnFlocksNear(spawnSources);
        spawnCheckTimer_ = 0.60;
    }

    if (birds_.empty()) return stats;
    stepFlocks(spawnSources, clampedDt);

    std::unordered_set<std::uint64_t> dormantFlocks;
    for (const auto& f : flocks_) {
        if (f.dormant) dormantFlocks.insert(f.id);
    }

    outVertices.reserve(outVertices.size() + birds_.size() * 144u);
    for (const auto& b : birds_) {
        if (dormantFlocks.find(b.flockId) != dormantFlocks.end()) ++stats.dormantBirds;
        double minDistSq = 1e30;
        for (const Vec& src : spawnSources) {
            const Vec d = b.position - src;
            minDistSq = std::min(minDistSq, dot(d, d));
        }
        emitBirdMesh(b, minDistSq < 115.0 * 115.0, outVertices);
    }
    stats.activeBirds = birds_.size();
    stats.activeFlocks = flocks_.size();
    return stats;
}

}  // namespace voxel
