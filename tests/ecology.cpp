#include "ecology.hpp"

#include <cstring>
#include <iostream>
#include <stdexcept>
#include <thread>

using namespace voxel;

namespace {
void check(bool condition, const char* error) {
    if (!condition) throw std::runtime_error(error);
}
Vec position(const EcologyGpuInstance& p) {
    return {double(p.hi[0]) + p.lo[0], double(p.hi[1]) + p.lo[1], double(p.hi[2]) + p.lo[2]};
}
}

int main() {
    try {
        const Planet first(42, TerrainPreset::Ecology), repeat(42, TerrainPreset::Ecology);
        const Planet classic(42), mars(42, TerrainPreset::Mars), volcanic(42, TerrainPreset::Volcanic);
        check(parseTerrainPreset("ecology") == TerrainPreset::Ecology, "ecology is independently selectable");
        for (const auto biome : biomes) {
            const auto site = first.ecologySite(biome);
            check(length(site) > .99999 && length(site - repeat.ecologySite(biome)) < 1e-12, "seeded biome site");
            const auto height = first.elevation(site);
            check(std::abs(length(first.surface(site)) - planetRadius - height) < 1e-7, "shared planet radius");
            check(first.climate(site, height).biome() == biome, "all five biomes reachable");
            const auto low = first.climate(site, 0), high = first.climate(site, 2400);
            check(low.temperature - high.temperature > 15 && high.moisture <= low.moisture, "altitude cools and dries");
            const auto tile = ecologyTileAt(site);
            const auto points = generateEcologyTile(first, 42, tile);
            const auto again = generateEcologyTile(repeat, 42, tile);
            check(points.size() == again.size() && (points.empty() ||
                std::memcmp(points.data(), again.data(), points.size() * sizeof(EcologyGpuInstance)) == 0),
                "tile placements repeat byte for byte");
            for (const auto& p : points) {
                check(ecologyTileAt(unit(position(p))) == tile && std::abs(first.sdf(position(p))) < .5,
                      "unique tile ownership and radial ground placement");
            }
        }
        check(first.climate({1,0,0}, 0).temperature - first.climate({0,0,1}, 0).temperature > 44,
              "pole is substantially colder than equator");
        for (std::uint64_t seed : {0ULL, 1ULL, 742359ULL, 18446744073709551615ULL}) {
            const Planet variation(seed, TerrainPreset::Ecology);
            for (const auto biome : biomes) {
                const auto site = variation.ecologySite(biome);
                check(length(site) > .99999 && variation.climate(site, variation.elevation(site)).biome() == biome,
                      "all five biomes reachable with alternate seeds");
            }
        }
        for (const auto* planet : {&classic, &mars, &volcanic})
            check(generateEcologyTile(*planet, 42, ecologyTileAt({1,0,0})).empty(), "existing planets contain no ecology instances");
        const Vec right = unit(Vec{1.000001,1,0}), left = unit(Vec{1,1.000001,0});
        check(ecologyTileAt(right).face != ecologyTileAt(left).face, "cube face ownership is canonical");

        EcologyStream stream(first, 42);
        const auto firstSite = first.surface(first.ecologySite(Biome::Forest));
        const auto nextSite = first.surface(first.ecologySite(Biome::Gobi));
        const auto wait = [&](Vec p, auto accepted) {
            const auto deadline = Clock::now() + std::chrono::seconds(10);
            do {
                if (const auto snapshot = stream.update({p}); snapshot && accepted(*snapshot)) return snapshot;
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            } while (Clock::now() < deadline);
            throw std::runtime_error("Ecology stream did not reach the expected state");
        };
        const auto initial = wait(firstSite, [](const auto& s) { return !s.instances.empty(); });
        const auto& appearing = initial->instances.front();
        check(ecologyVisibility(appearing, appearing.transition) == 0 &&
              std::abs(ecologyVisibility(appearing, appearing.transition + ecologyFadeSeconds / 2) - .5f) < .001f &&
              ecologyVisibility(appearing, appearing.transition + 2) == 1, "continuous smooth entry");
        // Let the arrival complete so the retiring set begins from full coverage.
        std::this_thread::sleep_for(std::chrono::milliseconds(1550));
        const auto transitional = wait(nextSite, [](const auto& s) { return s.fadingTiles && s.activeTiles; });
        const auto fading = std::find_if(transitional->instances.begin(), transitional->instances.end(),
                                        [](const auto& p) { return p.to == 0; });
        check(fading != transitional->instances.end() && ecologyVisibility(*fading, fading->transition) > .99 &&
              ecologyVisibility(*fading, fading->transition + 2) == 0, "smooth retirement preserves coverage");
        const auto final = wait(nextSite, [](const auto& s) { return s.activeTiles && !s.fadingTiles; });
        for (const auto& p : final->instances)
            check(length(position(p) - nextSite) < 450, "departed region no longer occupies the instance snapshot");
        std::cout << "Ecology: five biomes, elevation and latitude, deterministic tiles, streaming retirement and fades passed.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
