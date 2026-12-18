#pragma once

#include "render_coordinates.hpp"
#include "render_settings.hpp"
#include "ecology.hpp"
#include "voxel_animation.hpp"

#include <windows.h>

#include <filesystem>

namespace voxel {

class SnowTracks;
#if VOXEL_PROFILING
namespace perf { struct Frame; struct Header; }
using TerrainLodHistogram=std::array<std::uint32_t,lodCount>;
#endif
struct AlpineAtmosphereRegion {
    Vec up, across, along;
    double phase, span, floor, bend;
};

struct Camera {
    static constexpr double projectionScale=1.92;
    Vec eye, right, up, forward;
    double nearPlane, farPlane;
    bool lodTint, wireframe;
    Vec planetCenter{};
    RenderSettings settings{};
    TerrainPreset terrain{TerrainPreset::Classic};
    std::uint32_t terrainSeed{};
    double timeSeconds{};
    Vec sunDirection{0.45, 0.25, 0.86};
    std::optional<float> foliageTime;
    std::optional<AlpineAtmosphereRegion> alpineRegion;
    std::optional<std::uint32_t> selectedEcologyIndex;
    std::optional<unsigned> ecologyPreviewLod;
    std::uint64_t cloudWeatherSeed{};
    std::uint32_t meadowSeed{};
    const SnowTracks* snowTracks{};
    std::optional<Vec> snowFocus;
    double skyLightWeight{1};
};

struct EcologyDrawStats {
    std::size_t candidates{}, nearInstances{}, middleInstances{}, farInstances{}, shadowInstances{}, distanceCasters{};
    std::size_t poseJobs{}, poseBytes{};
};

struct RenderDiagnostics {
    double maxHdrComponent{};
    std::size_t geometryPixels{}, invalidValues{};
    std::array<std::size_t, 4> shadowPixels{};
    unsigned shadowResolution{};
    bool debugLayer{};
    std::size_t cloudPixels{};
    double maxCloudOpacity{};
    std::size_t taaHistoryPixels{}, cloudTracedPixels{}, cloudSkippedPixels{}, cloudFallbackPixels{};
    std::uint64_t cloudRaySteps{};
    bool temporalHistoryValid{};
    std::size_t movingObjectPixels{};
    double maxObjectMotionPixels{};
};

struct CloudGpuTiming {
    double integrationMs{}, reconstructionMs{};
    double stormCacheMs{};
    unsigned stormCacheUpdates{};
};
struct CloudWeatherInfo {
    Vec denseRegion;
    double generationMs{};
    double visibility{};
};
struct MaterialGpuTiming {
    // Historical comparison scope: GBuffer through tone mapping/readback.
    double geometryMs{}, atlasMs{}, materialMs{}, lightingMs{}, frameMs{};
    // Full rendering scope includes GPU uploads and CSM, excludes capture copies and Present.
    double totalMs{}, uploadMs{}, shadowMs{};
    // Per-pass breakdown summing to totalMs for the graphical GPU profiler.
    double terrainMs{}, ecologyMs{}, cloudsMs{}, deferredMs{}, postMs{};
    // Per-queue hardware GPU timings (Direct / Compute / Copy).
    double directQueueMs{}, computeQueueMs{}, copyQueueMs{};
    bool copyQueueTimingSupported{};
    double presentMs{}, fenceWaitMs{};
    bool vsyncEnabled{true}, tearingEnabled{};
    unsigned charts{}, graphErrors{}, packFailures{}, packingFeatures{};
    double atlasScale{1};
    std::uint64_t atlasBytes{}, materialBytes{};
};
struct RendererCpuTiming {
    double fenceWaitMs{};
    double objectUploadMs{};
    double dx12RecordMs{};
    double presentMs{};
    std::size_t visiblePages{};
};
struct GpuMemoryInfo {
    std::uint64_t usage{}, budget{};
    bool available{}, shared{};
};
// Planet-local volumetric paint; independent of triangles, LOD and camera origin.
struct SurfaceMaterialEdit { Vec center; double radius{3}; unsigned layer{}; double strength{1}; };
// Dynamic grass-bending interactor (Invoker, wolf, or trailing wake sphere).
struct GrassInteractor {
    Vec position{};
    Vec prevPosition{};
    Vec velocity{};
    double radius{1.0};
    double strength{1.0};
};

class Dx12Renderer {
public:
    enum class Mode { Planet, Studio };
    Dx12Renderer(HWND window, bool forceWarp, bool debug = false, Mode mode = Mode::Planet);
    ~Dx12Renderer();
    void setTerrain(const std::vector<Vertex>& terrain);
    bool usingTerrainPages() const;
    void clearTerrain();
    void stageTerrainPage(Key page, Box bounds, const std::vector<GpuVertex>& vertices, bool snow = false);
    // Recreate a visible page from the already published CPU generation. This
    // must not publish any pending replacement terrain/collision generation.
    void setResidentTerrainPage(Key page, Box bounds, const std::vector<GpuVertex>& vertices, bool snow = false);
    void setResidentModel(std::uint64_t instance, Box bounds, const std::vector<GpuVertex>& vertices);
    void setEcology(const EcologySnapshot* ecology);
    // Hardware GPU skinning: upload static bind-pose LOD meshes per species (0=Wolf, 1=Bird), then update only bone palettes per frame.
    void setSkinnedMeshes(const std::array<std::vector<GpuSkinnedVertex>, 3>& lodMeshes, std::uint32_t species = 0);
    void setSkinnedInstances(const std::vector<GpuSkinnedInstance>& instances, const std::vector<GpuSkinMatrix>& bones);
    void setGrassInteractors(const std::vector<GrassInteractor>& interactors);
    std::optional<std::uint32_t> pickEcology(int x, int y);
    EcologyDrawStats ecologyDrawStats() const;
    bool terrainUploadsReady() const;
    void publishTerrainPages(const std::vector<Key>& removals, bool smooth);
    bool terrainTransitionActive() const;
    std::size_t terrainTransitionPages() const;
    void setClipmapLines(const std::vector<Vertex>& lines);
    void setShadowResolution(int resolution);
    void resetTemporalHistory();
#if VOXEL_PROFILING
    void describePerfDevice(perf::Header& header) const;
    void setTerrainPerfLods(Key page,const TerrainLodHistogram& triangles,bool staged);
    void setPerfFrame(perf::Frame* frame);
    void drainPerfFrame();
#endif
    void enableCloudGpuTiming();
    void prepareCloudWeather(TerrainPreset terrain, std::uint64_t seed);
    std::optional<CloudWeatherInfo> cloudWeatherInfo(TerrainPreset terrain, std::uint64_t seed) const;
    void setMaterialEdits(const std::vector<SurfaceMaterialEdit>& edits);
    void setFramePipelining(bool enabled);
    void setCaptureResolution(unsigned width, unsigned height);
    void draw(const Camera& camera, const std::vector<Vertex>& objects, const std::filesystem::path& capture = {}, bool inspectPipeline = false);
    float readSceneCenterDepth();
    std::size_t snowDrawVertices() const;
    std::size_t snowPowderQuads() const;
    RenderDiagnostics diagnostics() const;
    CloudGpuTiming cloudGpuTiming() const;
    MaterialGpuTiming materialGpuTiming() const;
    RendererCpuTiming cpuTiming() const;
    GpuMemoryInfo gpuMemoryInfo() const;
    bool isWarp() const;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace voxel
