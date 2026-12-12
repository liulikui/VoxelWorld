#include "world.hpp"
#include "invoker_navigation.hpp"

#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>

using namespace voxel;

void verifyMarsNarrowBand() {
    const Planet planet(42, TerrainPreset::Mars);
    const Vec center = planet.surface(initialInvokerDirection(0, 42));
    constexpr int shift = -4;
    std::size_t visits = 0;
    const AdaptiveLayout layout(planet, {{center, 0, false}}, shift, 128, visits);
    const Vec up = unit(center);
    std::size_t deferred = 0;
    int checked = 0;
    for (const auto& [key, lod] : layout.leaves()) {
        if (lod > 1 || length(bounds(key).center() - center) > 8) continue;
        BuildStats fullStats, sparseStats;
        auto full = buildChunk(planet, layout.leaves(), key, Method::Dag, false, fullStats);
        auto sparse = buildChunk(planet, layout.leaves(), key, Method::Dag, false, sparseStats, nullptr, 0, &layout);
        if (!sparseStats.deferredSamples) continue;
        BuildStats scomStats;
        auto scom = buildChunk(planet, layout.leaves(), key, Method::Dag, false, scomStats, nullptr, 0, &layout,
                               nullptr, DagEncoding::Scomdag);
        if (scom->mesh.size() != sparse->mesh.size()) throw std::runtime_error("SCom changed the Mars mesh topology");
        for (int z = 0; z <= sparse->cells; ++z) for (int y = 0; y <= sparse->cells; ++y)
            for (int x = 0; x <= sparse->cells; ++x) {
                const bool face = x == 0 || y == 0 || z == 0 || x == sparse->cells || y == sparse->cells || z == sparse->cells;
                const float a = sparse->field->get(x, y, z), b = scom->field->get(x, y, z);
                if (std::abs(a - b) > scomDistanceStep + 1e-7f || (a < 0) != (b < 0) || (face && a != b))
                    throw std::runtime_error("SCom exceeded the SDF error bound or changed a face sample");
            }
        deferred += sparseStats.deferredSamples;
        if (full->mesh.size() != sparse->mesh.size() ||
            (!full->mesh.empty() && std::memcmp(full->mesh.data(), sparse->mesh.data(), full->mesh.size() * sizeof(Triangle))))
            throw std::runtime_error("Narrow-band sampling changed a Mars mesh or its seams");
        for (int z = 0; z < full->cells; ++z) for (int y = 0; y < full->cells; ++y) {
            if (full->row(y, z).surface != sparse->row(y, z).surface ||
                full->row(y, z).solid != sparse->row(y, z).solid)
                throw std::runtime_error("Narrow-band sampling changed active or solid cells");
            for (int x = 0; x < full->cells; ++x)
                if (full->field->corners({x, y, z}) != sparse->field->corners({x, y, z}))
                    throw std::runtime_error("Deferred Mars samples changed exact cell corners");
        }
        Chunks denseTerrain, sparseTerrain;
        denseTerrain.emplace(key, std::move(full));
        sparseTerrain.emplace(key, std::move(sparse));
        const Vec point = bounds(key).center(), from = point + up * 3, to = point - up * 3;
        for (int kind : {1, 2, 3}) for (const Vec start : {from, to}) {
            const auto shape = sampleShape(kind, up);
            const auto a = fieldSweep(denseTerrain, shape, start, point);
            const auto b = fieldSweep(sparseTerrain, shape, start, point);
            if (a.state != b.state || a.initial != b.initial || a.fraction != b.fraction)
                throw std::runtime_error("Narrow-band Mars data changed a shape sweep");
        }
        if (++checked == 8) break;
    }
    if (checked < 8 || deferred == 0) throw std::runtime_error("Missing deferred Mars coverage");
}

void verifyMirrorDag() {
    const Planet planet(42, TerrainPreset::Mars);
    const Vec origin = planet.surface(initialInvokerDirection(0, 42));
    constexpr double spacing = 0.0625;
    const float infinity = std::numeric_limits<float>::infinity();
    for (int count : {16, 17}) {
        const Planet* deferred = count == 17 ? &planet : nullptr;
        std::vector<float> samples;
        for (int z = 0; z < count; ++z) for (int y = 0; y < count; ++y) for (int x = 0; x < count; ++x) {
            const auto local = [](int coord) { return (coord & 7) ^ (coord & 8 ? 7 : 0); };
            const int u = local(x), v = local(y), w = local(z);
            const int code = u * 67 + v * 23 + w * 13 + u * v * w;
            samples.push_back(deferred && code % 5 ? (code % 2 ? infinity : -infinity) : float(code - 400) / 32);
        }
        const auto plain = makeStorage(Method::Dag, count, samples, false, spacing, origin, deferred);
        const auto symmetric = makeStorage(Method::Dag, count, samples, false, spacing, origin, deferred, DagEncoding::Ssvdag);
        if (symmetric->bytes() >= plain->bytes()) throw std::runtime_error("Mirrored octants did not share storage");
        for (int z = 0; z < count; ++z) for (int y = 0; y < count; ++y) for (int x = 0; x < count; ++x) {
            if (plain->cachedSample(x,y,z) != symmetric->cachedSample(x,y,z) ||
                plain->get(x,y,z) != symmetric->get(x,y,z))
                throw std::runtime_error("SSVDAG changed a sample or its deferred world coordinates");
            if (x + 1 < count && y + 1 < count && z + 1 < count &&
                plain->corners({x,y,z}) != symmetric->corners({x,y,z}))
                throw std::runtime_error("SSVDAG changed corner order across a mirrored node");
        }
    }
}

void verifyMirrorWorldIndex() {
    const Planet planet(42, TerrainPreset::Mars);
    const Vec point = planet.surface(initialInvokerDirection(0, 42));
    std::size_t visits = 0;
    const AdaptiveLayout layout(planet, {{point, 0, false}}, -1, 32, visits, false);
    std::array<std::shared_ptr<const Storage>, 4> fields;
    for (std::size_t i = 0; i < fields.size(); ++i) {
        fields[i] = makeStorage(Method::Dag, 2, {float(i), 4, 5, 6, 7, 8, 9, 10}, false, 1, {});
    }
    Chunks live, staged;
    for (const auto& [key, lod] : layout.leaves()) {
        auto chunk = std::make_unique<Chunk>();
        const int step = 1 << key.level;
        const auto parity = [step](int coordinate) { return (coordinate < 0 ? -coordinate - step : coordinate) / step; };
        chunk->field = fields[(parity(key.x) ^ (parity(key.y) << 1) ^ parity(key.z)) & 3];
        live.emplace(key, std::move(chunk));
    }
    std::size_t bytes = 0;
    const TerrainDag plain(layout, live, staged, bytes);
    const TerrainDag symmetric(layout, live, staged, bytes, DagEncoding::Ssvdag);
    const TerrainDag scom(layout, live, staged, bytes, DagEncoding::Scomdag);
    if (symmetric.branchCount() >= plain.branchCount()) throw std::runtime_error("Mirrored world branches did not merge");
    for (int i = 0; i < 16; ++i) {
        const Vec up = initialInvokerDirection(std::size_t(i), 42);
        const Vec from = up * (planetRadius + 20000), to = up * -(planetRadius + 20000);
        std::vector<Key> expected, actual;
        plain.trace(from, to, {}, [&](Key key, const Storage&) { expected.push_back(key); });
        symmetric.trace(from, to, {}, [&](Key key, const Storage& field) {
            if (&field != live.at(key)->field.get()) throw std::runtime_error("Reflection changed a world field binding");
            actual.push_back(key);
        });
        if (expected.empty() || expected != actual) throw std::runtime_error("Reflection changed world leaf traversal");
        actual.clear();
        scom.trace(from, to, {}, [&](Key key, const Storage& field) {
            if (&field != live.at(key)->field.get()) throw std::runtime_error("Cube transform changed a world field binding");
            actual.push_back(key);
        });
        if (expected != actual) throw std::runtime_error("Cube transform changed world leaf traversal");
    }
}

void verifyScomTiles() {
    for (unsigned a = 0; a < 48; ++a) for (unsigned b = 0; b < 48; ++b) for (unsigned i = 0; i < 8; ++i)
        if (dag::cube.octant[dag::cube.compose[a][b]][i] != dag::cube.octant[a][dag::cube.octant[b][i]])
            throw std::runtime_error("Invalid composition for SCom transforms");

    const Planet planet(42, TerrainPreset::Mars);
    const Vec origin = planet.surface(initialInvokerDirection(0, 42));
    constexpr int count = 16;
    std::vector<float> values;
    for (int z = 0; z < count; ++z) for (int y = 0; y < count; ++y) for (int x = 0; x < count; ++x) {
        const int octant = (x & 1) + 2 * (y & 1) + 4 * (z & 1);
        const int tile = (x / 2) + 8 * (y / 2) + 64 * (z / 2);
        const int i = dag::cube.octant[tile % 48][octant];
        const float infinity = std::numeric_limits<float>::infinity();
        const auto code = (i * i + 7 * i) + (tile % 89) - 90;
        values.push_back(i == 0 ? infinity : i == 2 ? -infinity : code * scomDistanceStep);
    }
    const auto plain = makeStorage(Method::Dag, count, values, false, 0.0625, origin, &planet);
    const auto scom = makeStorage(Method::Dag, count, values, false, 0.0625, origin, &planet, DagEncoding::Scomdag);
    if (scom->relativeTileCount() != 1 || scom->bytes() >= plain->bytes())
        throw std::runtime_error("Offset and orientation equivalents did not share a terminal SCom tile");
    for (int z = 0; z < count; ++z) for (int y = 0; y < count; ++y) for (int x = 0; x < count; ++x) {
        if (scom->get(x,y,z) != plain->get(x,y,z)) throw std::runtime_error("SCom changed the reconstructed sample");
        if (x + 1 < count && y + 1 < count && z + 1 < count &&
            scom->corners({x,y,z}) != plain->corners({x,y,z}))
            throw std::runtime_error("SCom changed sample order across rotated nodes");
    }
}

int main(int argc, char** argv) {
    try {
        std::ofstream dump;
        if (argc > 1) dump.open(argv[1], std::ios::binary);
        std::size_t compared = 0, reusedTriangles = 0, compactMeshes = 0;
        double referenceMs = 0, reusedMs = 0;
        std::size_t rawMeshBytes = 0, indexedMeshBytes = 0;
        for (auto preset : terrainPresets) for (int shift : {-1, 0, 1}) {
            const Planet planet(42, preset);
            const Vec start = planet.surface(initialInvokerDirection(0, 42));
            Clipmap oldPlan(shift, planet.elevationRange(), &planet);
            std::size_t visits = 0;
            oldPlan.update({start}, true, visits, 64);
            const auto before = oldPlan.layout();
            const Vec moved = planet.surface(unit(start + frameAt(unit(start))[0] * (48 * gridSpacing(shift))));
            oldPlan.update({moved}, true, visits, 64);
            const auto& after = oldPlan.layout();
            const auto epoch = newTerrainSamplingEpoch();
            std::size_t checked = 0;
            for (const auto& [key, lod] : after) {
                if (key.level > 3 || !before.count(key) || before.at(key) != lod ||
                    neighborhood(before, key) == neighborhood(after, key)) continue;
                BuildStats priorStats;
                const auto previous = buildChunk(planet, before, key, Method::Grid, false, priorStats);
                if (previous->mesh.empty() || previous->interiorMesh.empty()) continue;
                const auto original = previous->mesh;
                rawMeshBytes += previous->meshMemoryBytes();
                previous->indexMesh(shift < 1);
                if (previous->indexedMesh && !previous->indexedMesh->packedVertices.empty() &&
                    !previous->indexedMesh->smallIndices.empty()) ++compactMeshes;
                indexedMeshBytes += previous->meshMemoryBytes();
                if (previous->triangleCount() != original.size()) throw std::runtime_error("Indexed mesh changed triangle count");
                for (std::size_t i = 0; i < original.size(); ++i) {
                    const auto decoded = previous->triangleAt(i);
                    if (std::memcmp(&decoded, &original[i], sizeof(Triangle))) throw std::runtime_error("Indexed mesh changed double coordinates");
                }
                for (Method method : {Method::Grid, Method::Dag}) {
                    // Both backends use identical immutable samples; exercise
                    // Dense and HashDAG corner reads during boundary rebuilds.
                    BuildStats fullStats, cachedStats;
                    const auto full = buildChunk(planet, after, key, method, false, fullStats, nullptr, epoch);
                    const auto cached = buildChunk(planet, after, key, method, false, cachedStats, previous.get(), epoch);
                    if (dump.is_open()) {
                        const auto triangles = std::uint64_t(full->mesh.size());
                        dump.write(reinterpret_cast<const char*>(&triangles), sizeof(triangles));
                        dump.write(reinterpret_cast<const char*>(full->mesh.data()), std::streamsize(full->mesh.size() * sizeof(Triangle)));
                    }
                    if (full->mesh.size() != cached->mesh.size() ||
                        std::memcmp(full->mesh.data(), cached->mesh.data(), full->mesh.size() * sizeof(Triangle)) ||
                        full->rows.size() != cached->rows.size() ||
                        std::memcmp(full->rows.data(), cached->rows.data(), full->rows.size() * sizeof(CellRow)))
                        throw std::runtime_error("Interior reuse changed mesh vertices or cell classification");
                    if (bool(full->surfaceBounds) != bool(cached->surfaceBounds) ||
                        (full->surfaceBounds && (length(full->surfaceBounds->lo - cached->surfaceBounds->lo) ||
                                                length(full->surfaceBounds->hi - cached->surfaceBounds->hi))))
                        throw std::runtime_error("Interior reuse changed collision bounds");
                    for (int z = 0; z <= full->cells; ++z) for (int y = 0; y <= full->cells; ++y)
                        for (int x = 0; x <= full->cells; ++x)
                            if (full->field->get(x,y,z) != cached->field->get(x,y,z))
                                throw std::runtime_error("Interior reuse changed SDF samples");
                    referenceMs += fullStats.meshMs; reusedMs += cachedStats.meshMs;
                    for (const auto& span : previous->interiorMesh) reusedTriangles += span.count;
                    ++compared;
                }
                if (++checked == 4) break;
            }
            if (!checked) throw std::runtime_error("Missing transition-brick reuse coverage");
        }
        if (!compactMeshes) throw std::runtime_error("Missing compact mesh coverage");
        std::cout << "compared=" << compared << " reused_triangles=" << reusedTriangles
                  << " full_mesh_ms=" << referenceMs << " reused_mesh_ms=" << reusedMs
                  << " raw_mesh_bytes=" << rawMeshBytes << " indexed_mesh_bytes=" << indexedMeshBytes << " bit_exact=1\n";
        verifyMarsNarrowBand();
        verifyMirrorDag();
        verifyMirrorWorldIndex();
        verifyScomTiles();
        return 0;
    } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
