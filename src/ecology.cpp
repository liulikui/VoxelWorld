#include "ecology.hpp"
#include "render_coordinates.hpp"

#include <limits>
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

namespace voxel {
namespace {

constexpr double tileSize = 80;
constexpr double cameraRadius = 372;
constexpr double tau = 6.283185307179586;
constexpr std::size_t maxResidentTiles = 768;

std::uint64_t mix(std::uint64_t x) {
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
    return x ^ (x >> 31);
}
double rand01(std::uint64_t seed) { return (mix(seed) >> 11) * 0x1p-53; }
double smooth(double lo, double hi, double x) {
    const double t = std::clamp((x - lo) / (hi - lo), 0.0, 1.0);
    return t * t * (3 - 2 * t);
}

Vec onFace(int face, double u, double v) {
    Vec direction;
    const int axis = face / 2;
    direction[axis] = (face & 1) ? -planetRadius : planetRadius;
    direction[(axis + 1) % 3] = u;
    direction[(axis + 2) % 3] = v;
    return unit(direction);
}

double edge(int index) { return std::clamp(index * tileSize, -planetRadius, planetRadius); }
int indexAt(double coordinate) {
    return int(std::floor(std::clamp(coordinate, -planetRadius, std::nextafter(planetRadius, 0.0)) / tileSize));
}

std::uint64_t tileHash(std::uint64_t seed, EcologyTileKey key) {
    return mix(seed ^ mix((std::uint64_t(std::uint32_t(key.u)) << 32) | std::uint32_t(key.v)) ^
               (std::uint64_t(key.face) * 0xabc98388fb8fac03ULL));
}

EcologyGpuInstance pack(Vec position, Vec up, PlantKind kind, double size, double angle, double shade) {
    EcologyGpuInstance instance{};
    for (int axis = 0; axis < 3; ++axis) {
        const auto [hi, lo] = splitDouble(position[axis]);
        instance.hi[axis] = hi;
        instance.lo[axis] = lo;
        instance.up[axis] = float(up[axis]);
    }
    instance.scale = float(size);
    instance.yaw = float(angle);
    instance.shade = float(shade);
    instance.kind = unsigned(kind);
    instance.to = 1;
    return instance;
}

struct NearbyTile { EcologyTileKey key; double distance; };
std::vector<NearbyTile> desiredTiles(const std::vector<Vec>& directions, double radius) {
    std::map<EcologyTileKey, double> closest;
    for (const Vec dir : directions) {
        const auto components = abs(dir);
        const double major = std::max({components.x, components.y, components.z});
        for (int axis = 0; axis < 3; ++axis) {
            const auto projection = components[axis];
            // A center can cross a cube seam inside this radius.
            if (major - projection > (radius + 2 * tileSize) * 2 / planetRadius) continue;
            const int face = axis * 2 + (dir[axis] < 0);
            const double u = dir[(axis + 1) % 3] * planetRadius / projection;
            const double v = dir[(axis + 2) % 3] * planetRadius / projection;
            const double extent = 3 * (radius + tileSize);
            for (int y = indexAt(v - extent); y <= indexAt(v + extent); ++y)
                for (int x = indexAt(u - extent); x <= indexAt(u + extent); ++x) {
                    const EcologyTileKey key{face, x, y};
                    const double distance = length(ecologyTileCenter(key) - dir) * planetRadius;
                    if (distance > radius + tileSize * 0.55) continue;
                    auto [it, inserted] = closest.try_emplace(key, distance);
                    if (!inserted) it->second = std::min(it->second, distance);
                }
        }
    }
    std::vector<NearbyTile> result;
    result.reserve(closest.size());
    for (const auto& [key, distance] : closest) result.push_back({key, distance});
    const auto nearer = [](const NearbyTile& a, const NearbyTile& b) {
        return a.distance == b.distance ? a.key < b.key : a.distance < b.distance;
    };
    if (result.size() > maxResidentTiles) {
        std::nth_element(result.begin(), result.begin() + maxResidentTiles, result.end(), nearer);
        result.resize(maxResidentTiles);
    }
    std::sort(result.begin(), result.end(), nearer);
    return result;
}

} // namespace

float ecologyTime() {
    static const auto start = Clock::now();
    return std::chrono::duration<float>(Clock::now() - start).count();
}

float ecologyVisibility(const EcologyGpuInstance& instance, float time) {
    const auto blend = float(smooth(0, ecologyFadeSeconds, time - instance.transition));
    return instance.from + (instance.to - instance.from) * blend;
}

EcologyTileKey ecologyTileAt(Vec d) {
    const auto weight = abs(d);
    const int axis = weight.x >= weight.y && weight.x >= weight.z ? 0 : weight.y >= weight.z ? 1 : 2;
    const auto scale = planetRadius / weight[axis];
    return {axis * 2 + (d[axis] < 0), indexAt(d[(axis + 1) % 3] * scale), indexAt(d[(axis + 2) % 3] * scale)};
}

Vec ecologyTileCenter(EcologyTileKey key) {
    return onFace(key.face, (edge(key.u) + edge(key.u + 1)) / 2, (edge(key.v) + edge(key.v + 1)) / 2);
}

std::vector<EcologyGpuInstance> generateEcologyTile(const Planet& planet, std::uint64_t seed, EcologyTileKey key) {
    std::vector<EcologyGpuInstance> result;
    if (planet.preset() != TerrainPreset::Ecology) return result;
    const auto root = tileHash(seed, key);
    const double u0 = edge(key.u), u1 = edge(key.u + 1), v0 = edge(key.v), v1 = edge(key.v + 1);
    const Vec center = ecologyTileCenter(key);
    const int axis = key.face / 2;
    const double areaScale = std::pow(std::abs(center[axis]), 3) * (u1 - u0) * (v1 - v0) / (tileSize * tileSize);
    constexpr int grids[]{8, 13, 39, 21};
    for (unsigned family = 0; family < std::size(grids); ++family) {
        const int n = grids[family];
        for (int y = 0; y < n; ++y) for (int x = 0; x < n; ++x) {
            const auto hash = mix(root ^ (std::uint64_t(family * 2048 + y * n + x) * 0x9e3779b97f4a7c15ULL));
            if (rand01(hash ^ 4369) > areaScale) continue;
            const Vec dir = onFace(key.face, u0 + (u1 - u0) * (x + 0.12 + 0.76 * rand01(hash ^ 93)) / n,
                                           v0 + (v1 - v0) * (y + 0.12 + 0.76 * rand01(hash ^ 113)) / n);
            const auto surface = planet.sampleSurface(dir, 0, false);
            const auto climate = planet.climate(dir, surface.elevation);
            const double patch = planet.vegetationClustering(dir);
            const double plant = smooth(-4, 6, climate.temperature);
            const double fertile = smooth(0.27, 0.62, climate.moisture);
            const double dry = 1 - smooth(0.25, 0.46, climate.moisture);
            const double rocky = smooth(0.43, 0.73, climate.rock);
            const double r = rand01(hash ^ 7907);
            PlantKind kind;
            double probability, size;
            if (family == 0) {
                const double canopy = smooth(0.48, 0.73, climate.moisture) * smooth(-7, 9, climate.temperature);
                probability = canopy * smooth(0.29, 0.81, patch) * 0.95;
                kind = climate.temperature < 10 + 6 * r ? PlantKind::Pine : PlantKind::Broadleaf;
                size = 0.64 + 0.86 * r;
            } else if (family == 1) {
                probability = (0.62 * fertile * plant + 0.27 * dry * (0.3 + 0.7 * plant)) * smooth(0.23, 0.70, patch);
                kind = dry > 0.6 ? PlantKind::DryScrub : fertile > 0.75 && r < 0.47 ? PlantKind::Fern : PlantKind::Shrub;
                size = 0.49 + 0.95 * r;
            } else if (family == 2) {
                probability = plant * fertile * (0.28 + 0.72 * smooth(0.12, 0.82, patch));
                kind = r < 0.16 ? PlantKind::Meadow : PlantKind::Grass;
                size = 0.55 + 0.82 * r;
            } else {
                probability = (0.025 + 0.78 * dry * rocky + 0.12 * (1 - plant) + 0.045 * dry) * (0.38 + 0.62 * patch);
                kind = r < 0.12 ? PlantKind::Boulder : r < 0.41 ? PlantKind::Shale : PlantKind::Pebbles;
                size = 0.48 + 1.10 * r;
            }
            if (rand01(hash ^ 12457) > probability) continue;
            const double sink = family == 0 ? 0.36 : family == 3 ? 0.07 : 0.085;
            const auto normal = family == 0 ? dir : planet.sampleSurface(dir).normal;
            if (family < 3 && dot(normal, dir) < 0.68) continue;
            const Vec up = family == 0 ? dir : unit(dir * 0.54 + normal * 0.46, dir);
            result.push_back(pack(dir * (planetRadius + surface.elevation - sink), up, kind, size,
                                  tau * rand01(hash ^ 7719), 0.78 + 0.38 * rand01(hash ^ 195)));
        }
    }
    return result;
}

struct EcologyStream::State {
    struct Tile {
        std::vector<EcologyGpuInstance> instances;
        float transition{}, from{}, to{1};
    };
    std::map<EcologyTileKey, Tile> tiles;
    std::vector<Vec> previousDirections;
    std::optional<Vec> previousCamera;

    std::shared_ptr<const EcologySnapshot> update(const Planet& planet, std::uint64_t seed,
                                                 const std::vector<Vec>& positions, std::optional<Vec> camera) {
        std::vector<Vec> directions;
        for (Vec p : positions) if (length(p) > planetRadius / 2) directions.push_back(unit(p));
        if (camera) *camera = unit(*camera);
        const auto begins = ecologyTime();
        const auto moved = [](Vec a, Vec b) { return length(a - b) * planetRadius > 4; };
        const bool cameraMoved = camera.has_value() != previousCamera.has_value() ||
                                 (camera && moved(*camera, *previousCamera));
        const bool expired = std::any_of(tiles.begin(), tiles.end(), [&](const auto& entry) {
            return !entry.second.to && begins - entry.second.transition >= ecologyFadeSeconds;
        });
        if (!cameraMoved && !expired && directions.size() == previousDirections.size() &&
            std::equal(directions.begin(), directions.end(), previousDirections.begin(),
                       [&](Vec a, Vec b) { return !moved(a, b); })) return {};
        previousDirections = directions;
        previousCamera = camera;
        const double radius = std::clamp(236.0 * std::sqrt(3.0 / std::max<std::size_t>(1, directions.size())), 76.0, 290.0);
        auto plan = desiredTiles(directions, radius);
        if (camera) {
            const auto focus = desiredTiles({*camera}, cameraRadius);
            plan.insert(plan.begin(), focus.begin(), focus.end());
        }
        std::set<EcologyTileKey> wanted;
        std::vector<EcologyTileKey> missing;
        for (const auto& t : plan) {
            if (wanted.size() >= maxResidentTiles) break;
            if (!wanted.insert(t.key).second) continue;
            if (!tiles.count(t.key)) missing.push_back(t.key);
        }
        bool changed = !missing.empty();
        std::vector<std::pair<EcologyTileKey, bool>> retarget;
        for (auto it = tiles.begin(); it != tiles.end();) {
            const auto key = it->first;
            auto& tile = it->second;
            const auto center = ecologyTileCenter(key);
            const bool insideGuard = tiles.size() + missing.size() <= maxResidentTiles + 96 &&
                ((camera && length(*camera - center) * planetRadius <= cameraRadius + 0.95 * tileSize) ||
                 std::any_of(directions.begin(), directions.end(), [&](Vec source) {
                    return length(source - center) * planetRadius <= radius + 0.95 * tileSize;
                 }));
            const bool target = wanted.count(key) || (tile.to > 0 && insideGuard);
            if (target != bool(tile.to)) {
                retarget.emplace_back(key, target);
                changed = true;
            }
            if (!target && !tile.to && begins - tile.transition >= ecologyFadeSeconds) {
                it = tiles.erase(it);
                changed = true;
            } else ++it;
        }
        if (!changed) return {};
        std::vector<Tile> generated(missing.size());
        if (!missing.empty()) {
            tbb::task_arena arena(4);
            arena.execute([&] {
                tbb::parallel_for(std::size_t(0), missing.size(), [&](std::size_t i) {
                    generated[i].instances = generateEcologyTile(planet, seed, missing[i]);
                });
            });
        }
        const auto ready = ecologyTime();
        for (const auto& [key, target] : retarget) {
            auto& tile = tiles.at(key);
            const auto blend = float(smooth(0, ecologyFadeSeconds, ready - tile.transition));
            tile.from += (tile.to - tile.from) * blend;
            tile.transition = ready;
            tile.to = target ? 1.0f : 0.0f;
        }
        for (std::size_t i = 0; i < missing.size(); ++i) {
            generated[i].transition = ready + float(.22 * rand01(tileHash(seed, missing[i])));
            tiles.emplace(missing[i], std::move(generated[i]));
        }
        auto result = std::make_shared<EcologySnapshot>();
        for (const auto& [key, tile] : tiles) {
            if (tile.to) ++result->activeTiles;
            else ++result->fadingTiles;
            for (const auto& item : tile.instances) ++result->counts[item.kind];
        }
        std::array<std::size_t, plantKinds> offsets{};
        std::size_t total = 0;
        for (unsigned i = 0; i < plantKinds; ++i) {
            offsets[i] = total;
            total += result->counts[i];
        }
        result->instances.resize(total);
        for (const auto& [key, tile] : tiles) for (auto item : tile.instances) {
            item.transition = tile.transition;
            item.from = tile.from;
            item.to = tile.to;
            result->instances[offsets[item.kind]++] = item;
        }
        return result;
    }
};

EcologyStream::EcologyStream(const Planet& planet, std::uint64_t seed)
    : planet_(planet), seed_(seed), state_(std::make_unique<State>()) {}
EcologyStream::~EcologyStream() = default;

std::shared_ptr<const EcologySnapshot> EcologyStream::update(const std::vector<Vec>& invokers, std::optional<Vec> cameraSurface) {
    std::shared_ptr<const EcologySnapshot> result;
    if (work_.valid() && work_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        result = work_.get();
        if (result) published_ = result;
    }
    const auto now = ecologyTime();
    if (!work_.valid() && now >= nextRequest_) {
        nextRequest_ = now + 0.28f;
        work_ = std::async(std::launch::async, [this, positions = invokers, cameraSurface] {
            return state_->update(planet_, seed_, positions, cameraSurface);
        });
    }
    return result;
}

} // namespace voxel
