#include "world.hpp"
#include "invoker_navigation.hpp"
#include "terrain_visibility.hpp"

#include <iostream>
#include <stdexcept>
#include <thread>

using namespace voxel;

int main(int argc, char** argv) {
    try {
        const int count = argc > 1 ? parseInvokerCount(std::string(argv[1])) : 6;
        const auto cells = argc > 2 ? parseLod0Cells(std::string(argv[2])) : 32;
        bool centersOnly = false, dag = false;
        double density = 1;
        int steadyBatches = 0;
        for (int i = 3; i < argc; ++i) {
            const std::string arg = argv[i];
            const auto next = [&] {
                if (++i == argc) throw std::invalid_argument("Missing value for " + arg);
                return std::string(argv[i]);
            };
            if (arg == "--centers-only") centersOnly = true;
            else if (arg == "--dag") dag = true;
            else if (arg == "--voxel-density") density = parseVoxelDensity(next());
            else if (arg == "--steady-batches") steadyBatches = parseInvokerCount(next());
            else throw std::invalid_argument("Unknown argument: " + arg);
        }
        const int shift = voxelDensityShift(density);
        // Verify the paging cull against actual segment/sphere intersections.
        for (double altitude : {2.0, 100.0, 10000.0, planetRadius}) {
            const double inner = planetRadius - 4700;
            const Vec eye{0, 0, inner + altitude};
            for (int i = 0; i < 4096; ++i) {
                const Vec point = initialInvokerDirection(std::size_t(i), 42) * (planetRadius + 3400);
                const Box box{point - splat(8), point + splat(8)};
                if (!occludedByPlanet(box, eye, inner)) continue;
                for (int corner = 0; corner < 8; ++corner) {
                    const Vec end{corner & 1 ? box.hi.x : box.lo.x, corner & 2 ? box.hi.y : box.lo.y,
                                  corner & 4 ? box.hi.z : box.lo.z};
                    const Vec delta = end - eye;
                    const double t = std::clamp(-dot(eye, delta) / dot(delta, delta), 0.0, 1.0);
                    if (length(eye + delta * t) >= inner) throw std::runtime_error("GPU paging culled visible terrain");
                }
            }
        }
        const Planet planet(42, TerrainPreset::Mars);
        World world(planet, Method::Grid, false, density);
        world.setClipmapEnabled(!dag);
        world.setLod0Cells(cells);
        world.setProgressiveStreaming(true);
        std::vector<Vec> actors;
        for (int i = 0; i < std::min(count, 2); ++i) actors.push_back(planet.surface(initialInvokerDirection(i, 42)));
        const Vec camera = actors[0] + unit(actors[0]) * 6;
        world.update(actors, true, camera);
        if (!world.requestUpdate(actors, true, camera)) throw std::runtime_error("Stationary request rejected");
        bool stationaryReady = false;
        while (!stationaryReady) {
            world.pollUpdate([&] { stationaryReady = true; return false; });
            std::this_thread::yield();
        }
        if (world.terrainUpdateProgress()) throw std::runtime_error("Stationary check reported active terrain work");
        world.pollUpdate();
        // Exercise the real 2 -> N growth path. The old camera at source 2
        // must not be mistaken for the third actor's published streaming state.
        for (int i = 2; i < count; ++i) actors.push_back(planet.surface(initialInvokerDirection(i, 42)));
        const auto start = Clock::now();
        std::size_t batches = 0;
        bool allCentersSeen = false;
        int steady = 0;
        auto motionStart = start;
        for (;;) {
            ClipmapForecast forecast;
            forecast.minimumLod.assign(actors.size() + 1, 0);
            forecast.primary = actors.size(); // Detached camera for the entire test.
            const auto before = world.streamingStatus();
            if (!world.requestUpdate(actors, true, camera, true, forecast)) throw std::runtime_error("Request rejected");
            bool uploadReached = false;
            while (!uploadReached) {
                if (world.pollUpdate([&] { uploadReached = true; return false; }))
                    throw std::runtime_error("Terrain published before its upload fence");
                std::this_thread::yield();
            }
            if (world.streamingStatus().centers != before.centers || world.streamingStatus().fullRanges != before.fullRanges)
                throw std::runtime_error("Streaming state advanced before terrain publication");
            const auto progress = world.terrainUpdateProgress();
            ++batches;
            std::optional<WorldStats> published;
            while (!(published = world.pollUpdate())) std::this_thread::yield();
            if ((published->build.built || published->build.removed) &&
                (!progress || !progress->uploading || progress->elapsedMs > published->updateMs))
                throw std::runtime_error("Terrain update timer did not cover the upload phase");
            if (world.terrainUpdateProgress()) throw std::runtime_error("Terrain update timer did not return to idle");
            const auto status = world.streamingStatus();
            for (const auto& window : world.clipmapWindows()) if (window.lod == 0 &&
                window.box.hi.x - window.box.lo.x < lodSideLength(cells, shift))
                throw std::runtime_error("Streaming reduced the requested LOD0 footprint");
            std::size_t ready = 0;
            for (Vec actor : actors) ready += world.hasFinestLod(actor);
            std::cout << "batch=" << batches << " steady=" << steady << " centers=" << status.centers << " fine=" << ready
                      << " full=" << status.fullRanges << '/' << count << " built=" << published->build.built
                      << " ms=" << published->updateMs << " select_ms=" << published->selectMs << " dag_index_ms=" << published->dagIndexMs
                      << " sample_cpu_ms=" << published->build.sampleMs << " mesh_cpu_ms=" << published->build.meshMs
                      << " storage_cpu_ms=" << published->build.storageMs
                      << " deferred_samples=" << published->build.deferredSamples
                      << " moved_sources=" << published->movedSources << " pending_sources=" << published->pendingSources
                      << " retire_ms=" << published->retireMs << " build_ms=" << published->buildMs
                      << " prepare_ms=" << published->prepareMs
                      << " resident_mib=" << world.terrainMemory().total() / 1048576.0 << std::endl;
            if (status.centers == actors.size() && !published->pendingSources) {
                allCentersSeen = true;
                if (ready != actors.size()) throw std::runtime_error("A published center is not actually LOD0");
                for (std::size_t i = 0; i < actors.size(); ++i) {
                    const Vec point = actors[i], up = unit(point);
                    Key owner;
                    const auto hit = meshRay(world.chunks, point + up * 2, point - up * 2, nullptr, &owner);
                    if (hit.state != Hit::State::Contact || owner.level != 0 || length(hit.position - point) > 0.03)
                        throw std::runtime_error("Invoker " + std::to_string(i + 1) + " has no actual fine ground mesh");
                    const auto field = world.physics.ray(point + up * 2, point - up * 2);
                    if (field.state != Hit::State::Contact) throw std::runtime_error("Fine mesh and collision were not published together");
                    if (dag) {
                        Vec reference = point, indexed = point;
                        InvokerGround referenceSupport, indexedSupport;
                        const auto range = planet.elevationRange();
                        if (!groundInvoker(reference, world.chunks, range, referenceSupport) ||
                            !groundInvoker(indexed, world.chunks, range, indexedSupport, world.terrainDag()) ||
                            !(indexedSupport.owner == referenceSupport.owner) || length(indexed - reference) != 0)
                            throw std::runtime_error("HashDAG mesh traversal changed the ground hit");
                    }
                }
                if (centersOnly || !status.pending()) {
                    if (steady) std::cout << "settled_move=" << steady << " ms=" << milliseconds(motionStart) << std::endl;
                    if (steady >= steadyBatches) break;
                    ++steady;
                    motionStart = Clock::now();
                }
            }
            if (batches > (actors.size() * 2 + 4) * std::size_t(steadyBatches + 1))
                throw std::runtime_error("Streaming did not finish without attach");
            // One simultaneous move remains fixed while the publisher catches
            // up. Measure the entire catch-up and each constituent batch.
            if (published->pendingSources && (steady || status.centers == actors.size())) continue;
            // Every actor advances, including actors whose fine center is queued.
            const double motion = steady ? std::max(0.5, lodSideLength(cells, shift) * 0.75) : 0.5;
            for (Vec& actor : actors) actor = planet.surface(unit(actor + frameAt(unit(actor))[0] * motion));
        }
        if (!allCentersSeen) throw std::runtime_error("Not all centers became resident");
        // Published intermediate and final layouts must both be balanced and
        // exactly match their published windows (no overlapping parent mesh).
        Layout ideal, oracle, actual;
        std::size_t visits = 0;
        for (const auto& entry : world.chunks) actual.emplace(entry.first, entry.second->lod);
        if (dag) {
            for (const auto& [key, lod] : actual)
                for (Key neighbor : intersectingLeaves(actual, bounds(key)))
                    if (std::abs(neighbor.level - lod) > 1) throw std::runtime_error("DAG streaming published an unbalanced seam");
        } else {
            updatePlanetLayout(ideal, oracle, world.clipmapWindows(), {}, shift, true, visits, planet.elevationRange(), &planet);
            if (actual != oracle) throw std::runtime_error("Published streaming layout differs from the balanced oracle");
        }
        if (!centersOnly && !dag) {
            const int levels = lodWindowCount(cells, shift);
            for (std::size_t i = 0; i < actors.size(); ++i) for (int lod = 0; lod < levels; ++lod) {
                bool found = false;
                for (const auto& window : world.clipmapWindows()) if (window.invoker == i && window.lod == lod) {
                    found = true;
                    if (lod < 8 && window.box.hi.x - window.box.lo.x < lodSideLength(cells, shift, lod))
                        throw std::runtime_error("A completed range retained the smaller center footprint");
                }
                if (!found) throw std::runtime_error("A completed Invoker is missing a LOD ring");
            }
        }
        std::cout << "moving_invokers=" << count << " attached=0 actual_fine_meshes=" << count
                  << " balanced=1 full_ranges=" << world.streamingStatus().fullRanges
                  << " elapsed_ms=" << milliseconds(start) << " scenarios=passed" << std::endl;
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
