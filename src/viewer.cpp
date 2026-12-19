#include "dx12_renderer.hpp"
#include "perf_capture.hpp"
#if VOXEL_PROFILING
#include "cpu_profiler_window.hpp"
#include "gpu_profiler_window.hpp"
#endif
#include "voxel_wildlife.hpp"
#include "voxel_birds.hpp"
#include "cloud_noise.hpp"
#include "ecology_mesh.hpp"
#include "terrain_material_data.hpp"
#include "lod_range_dialog.hpp"
#include "render_settings_dialog.hpp"
#include "world.hpp"
#include "free_camera.hpp"
#include "invoker_navigation.hpp"
#include "invoker_settings_dialog.hpp"
#include "trajectory_dialog.hpp"
#include "terrain_visibility.hpp"
#include "voxel_navigation.hpp"
#include "snow_tracks.hpp"

#include <commdlg.h>
#include <shellapi.h>
#include <psapi.h>
#include <windowsx.h>
#include <imm.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <fstream>
#include <cstring>
#include <iomanip>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace voxel {
namespace {

constexpr wchar_t windowClass[] = L"VoxelWorldWindow";
constexpr wchar_t viewportClass[] = L"VoxelWorldViewport";
constexpr int footerHeight = 152;
constexpr int cameraPanelWidth = 340;
constexpr int cameraPanelHeight = 108;
#if VOXEL_PROFILING
enum FooterPage { FooterOverview, FooterLod, FooterMemory, FooterRendering, FooterControls, FooterPageCount };
constexpr int footerCommandFirst = 400;
constexpr std::array<const wchar_t*, FooterPageCount> footerPageLabels{
    L"Overview", L"LOD", L"Memory", L"Rendering", L"Controls"};
constexpr std::array<int, FooterPageCount> footerPageWidths{88, 52, 82, 100, 88};
#else
enum FooterPage { FooterOverview, FooterLod, FooterRendering, FooterControls, FooterPageCount };
constexpr int footerCommandFirst = 400;
constexpr std::array<const wchar_t*, FooterPageCount> footerPageLabels{L"Overview", L"LOD", L"Rendering", L"Controls"};
constexpr std::array<int, FooterPageCount> footerPageWidths{88,52,100,88};
#endif
constexpr double pi = 3.14159265358979323846;
constexpr double dt = 1.0 / 60.0;
constexpr double defaultSurfaceDistance = 12.0;
constexpr double defaultFollowDistance = 6.0;
constexpr std::array<Method, 4> methods{Method::Mesh, Method::Grid, Method::Dag, Method::Vdb};
constexpr std::array<const wchar_t*, 4> methodLabels{L"Mesh BVH", L"VoxelField", L"HashDAG", L"OpenVDB"};
constexpr std::array terrainLabels{L"Classic", L"Mars Craters", L"Volcanic Highlands", L"Ecology"};
static_assert(terrainLabels.size() == terrainPresets.size());

bool snowSupportsLod(Key chunk) {
    return chunk.level<=1 && std::ldexp(gridSpacing(chunk.densityShift),chunk.level)<=2;
}

Key terrainPage(Key chunk,bool trackSnow) {
    // Group adjacent chunks of the same scale to limit both uploads and draw calls.
    // Snow replaces a page's draw stream. Keep the fine pages small enough
    // that the unchanged terrain leaves room for the subdivided footprints.
    const int grouping=trackSnow ? (chunk.densityShift<=-2 ? 0 : 1) :
                                  (chunk.level==0 && chunk.densityShift<=-2 ? 2 : 3);
    const int level=chunk.level+grouping;
    const int span = 1 << level;
    const auto align = [span](int coordinate) { return coordinate - (coordinate % span + span) % span; };
    return {align(chunk.x), align(chunk.y), align(chunk.z), level, chunk.densityShift};
}

enum Command { Mesh = 1, Grid, Dag, Vdb, View, Tint, Pause, Drop, Reset, Ranges, Wireframe, Atmosphere, FreeView, SurfaceFree, Shadows, Clouds,
               RangeSettings, GraphicsSettings, InvokerOptions, UseClipmap,
#if VOXEL_PROFILING
               CpuStats, GpuStats, PerfCapture,
#endif
               Trajectories, Density = 100, CameraTarget, TerrainStyle };

struct ToolbarButton { const wchar_t* label; int width; };
constexpr std::array<ToolbarButton, Trajectories> toolbarButtons{{
    {L"1  Mesh BVH", 100}, {L"2  VoxelField", 100}, {L"3  HashDAG", 100}, {L"4  OpenVDB", 100},
    {L"Surface [F]", 104}, {L"LOD [L]", 72}, {L"Pause", 68}, {L"Drop [B]", 76}, {L"Reset", 56},
    {L"Ranges [K]", 84}, {L"Wireframe [F2]", 116}, {L"Atmosphere [H]", 128}, {L"Free [C]", 92}, {L"Planet Free [U]", 124}, {L"Shadows [J]", 108},
    {L"Clouds [V]", 100},
    {L"LOD ranges...", 112}, {L"Render settings...", 136}, {L"Invoker settings...", 144}, {L"3D Clipmap", 108},
#if VOXEL_PROFILING
    {L"CPU stats", 82}, {L"GPU stats", 82}, {L"Perf capture", 112},
#endif
    {L"Trajectories...", 112}
}};

enum class FlightRoute { Forest, Alpine, Cloud };
constexpr std::array<const char*,3> flightRouteNames{"forest","alpine","cloud"};
struct FlightExport {
    bool enabled{};
    FlightRoute route{FlightRoute::Forest};
    unsigned width{1920},height{1080};
    double fps{30},seconds{8};
    std::filesystem::path trajectory;
};

struct Options {
    int method{1};
    std::uint64_t seed{42};
    InvokerSettings invoker;
    bool clipmap{true}, showRanges{};
    bool warp{}, d3dDebug{}, morton{}, cloudCaptures{}, stormCaptures{}, stormFormCaptures{}, temporalCaptures{}, stabilityCaptures{}, lodRangeCaptures{}, shadowCaptures{}, materialCaptures{},surfaceCaptures{},cloudGrazingCaptures{};
    bool cloudFlight{}, cloudFlightCaptures{}, invokerCaptures{}, clipmapCaptures{}, clipmapLoadingCaptures{}, invokerStressCaptures{}, invokerContractCaptures{}, invokerMovingLoadCaptures{};
    bool cloudSeaCaptures{}, renderDebugCaptures{};
    bool invokerLod0Captures{};
    bool ecologyCaptures{}, meadowCaptures{}, snowCapture{}, invokerSnowCapture{}, ecologyPoseCapture{};
    bool liveSnowCapture{};
    std::optional<Vec> snowCaptureDirection;
    bool alpineCaptures{}, alpineFlightCaptures{}, alpineCliffCapture{}, ecologyObjects{true};
    bool alpineLookoutCapture{};
    bool alpineNativeCapture{};
    bool ecologyPickCaptures{};
    int clipmapCaptureCount{};
    double voxelDensity{1};
    std::uint32_t lod0Cells{defaultLod0Cells};
    TerrainPreset terrain{TerrainPreset::Classic};
    DagEncoding dagEncoding{DagEncoding::Svdag};
    int sdfThreads{};
    std::optional<std::uint64_t> cloudWeatherSeed;
    RenderSettings render;
    std::filesystem::path captures;
    FlightExport flightExport;
#if VOXEL_PROFILING
    std::filesystem::path perfPath;
    std::uint64_t perfFrames{}, perfInvoker{};
    bool perfMarkers{};
    std::filesystem::path streamProfile;
    std::filesystem::path gorgeProfile;
#endif
    std::filesystem::path birdCloseupCapture;
    std::filesystem::path saveOrbitToCtrl6;
    std::filesystem::path replayTrajectory;
    std::filesystem::path modelScene;
    std::filesystem::path stressModel;
    bool stressModelBaseline{};
    double modelSpacing{0.0625}, modelCoarsestSpacing{0.25};
};

constexpr std::array terrainRenderFields{&RenderSettings::atmosphereHeightKm,
    &RenderSettings::cloudBaseKm, &RenderSettings::cloudThicknessKm, &RenderSettings::cloudCoverage,
    &RenderSettings::cloudDensity, &RenderSettings::cloudFormationKm,
    &RenderSettings::cloudStormStrength, &RenderSettings::cloudSeaStrength};

constexpr RenderSettings defaultRenderSettings(TerrainPreset preset) {
    RenderSettings settings;
    settings.cloudSeaStrength=.82;
    if (preset == TerrainPreset::Mars) {
        settings.atmosphereHeightKm = 300;
        settings.cloudThicknessKm = 24;
        settings.cloudCoverage = 0.35;
        settings.cloudSeaStrength=.64;
    }
    if (preset==TerrainPreset::Volcanic) settings.cloudSeaStrength=.76;
    if (preset == TerrainPreset::Ecology) {
        // Monumental low-hanging RDR2-style alpine cumulus & storm slabs with bright valley breaks
        // and clean continental/ocean balance from orbit.
        settings.cloudBaseKm = 2.1;
        settings.cloudThicknessKm = 4.6;
        settings.cloudCoverage = 0.48;
        settings.cloudDensity = 1.75;
        settings.cloudFormationKm = 18.0;
        settings.cloudStormStrength = 1;
        settings.cloudSeaStrength = 0.72;
        settings.shadowResolution = 4096;
    }
    return settings;
}

Options readOptions() {
    int count = 0;
    const std::unique_ptr<wchar_t*, decltype(&LocalFree)> args(CommandLineToArgvW(GetCommandLineW(), &count), LocalFree);
    if (!args) throw std::runtime_error("Could not read the command line");
    Options result;
    std::array<bool, terrainRenderFields.size()> renderOverrides{};
    bool shadowResolutionOverride = false, terrainOverride = false;
    for (int i = 1; i < count; ++i) {
        const std::wstring option = args.get()[i];
        auto next = [&] {
            if (++i >= count) throw std::invalid_argument("Missing option value");
            return std::wstring(args.get()[i]);
        };
        auto integer = [&] {
            const std::wstring text = next();
            if (text.empty() || text.find_first_not_of(L"0123456789") != std::wstring::npos) {
                throw std::invalid_argument("Expected a nonnegative integer");
            }
            return std::stoull(text);
        };
        const auto flightNumber=[&](double low,double high) {
            const auto value=next();
            std::size_t parsed{};
            const auto number=std::stod(value,&parsed);
            if (parsed!=value.size() || !(number>=low && number<=high))
                throw std::invalid_argument("Invalid flight FPS or duration");
            return number;
        };
        const auto renderOption = [&](const auto& parameters) {
            for (const auto& parameter : parameters) if (option == parameter.option) {
                const auto value = readRenderParameter(next(), parameter);
                if (!value) {
                    std::string flag(option.size(), ' ');
                    std::transform(option.begin(), option.end(), flag.begin(), [](wchar_t c) { return static_cast<char>(c); });
                    throw std::invalid_argument(flag + " requires a finite value within the supported range");
                }
                result.render.*parameter.value = *value;
                for (std::size_t field = 0; field < terrainRenderFields.size(); ++field)
                    if (parameter.value == terrainRenderFields[field]) renderOverrides[field] = true;
                return true;
            }
            return false;
        };
        if (option == L"--ecology-depth-prepass") {
            const auto mode=next();
            if (mode==L"off") result.render.ecologyDepthPrepass=false;
            else if (mode==L"all") result.render.ecologyDepthPrepass=true;
            else throw std::invalid_argument("--ecology-depth-prepass requires off or all");
            continue;
        }
        if (option == L"--no-cloud-short-ray-sampling") {
            result.render.cloudShortRaySampling=false;
            continue;
        }
        if (option == L"--snow-capture-location") {
            const double latitude=flightNumber(-90,90)*pi/180;
            const double longitude=flightNumber(-180,180)*pi/180;
            result.snowCaptureDirection=Vec{std::cos(latitude)*std::cos(longitude),
                                             std::cos(latitude)*std::sin(longitude),std::sin(latitude)};
            continue;
        }
        if (option == L"--warp") result.warp = true;
        else if (option == L"--d3d-debug") result.d3dDebug = true;
        else if (option == L"--vsync") result.render.vsyncEnabled = true;
        else if (option == L"--no-vsync") result.render.vsyncEnabled = false;
        else if (option == L"--free-camera-ground") result.render.freeCameraGroundGuard=true;
        else if (option == L"--no-free-camera-ground") result.render.freeCameraGroundGuard=false;
        else if (option == L"--free-camera-surface") result.render.freeCameraSurfaceMode=true;
        else if (option == L"--no-free-camera-surface") result.render.freeCameraSurfaceMode=false;
        else if (option == L"--grass-interaction") result.render.grassInteractionEnabled = true;
        else if (option == L"--no-grass-interaction") result.render.grassInteractionEnabled = false;
        else if (option == L"--no-ecology-deformation-cache") result.render.ecologyDeformationCache = false;
        else if (option == L"--surface") result.render.surfaceEnabled=true;
        else if (option == L"--no-surface") result.render.surfaceEnabled=false;
        else if (option == L"--surface-layers") result.render.surfaceLayers=true;
        else if (option == L"--no-surface-layers") result.render.surfaceLayers=false;
        else if (option == L"--surface-height-blend") result.render.surfaceHeightBlend=true;
        else if (option == L"--no-surface-height-blend") result.render.surfaceHeightBlend=false;
        else if (option == L"--surface-macro") result.render.surfaceMacro=true;
        else if (option == L"--no-surface-macro") result.render.surfaceMacro=false;
        else if (option == L"--surface-lod") result.render.surfaceDistanceLod=true;
        else if (option == L"--no-surface-lod") result.render.surfaceDistanceLod=false;
        else if (option == L"--surface-detiling") {
            const auto value=next();bool found=false;
            for(int mode=0;mode<3;++mode){const std::string name=detilingNames[mode];if(value==std::wstring(name.begin(),name.end())){result.render.surfaceDetiling=mode;found=true;}}
            if(!found)throw std::invalid_argument("--surface-detiling requires off, random or histogram");
        } else if (option == L"--surface-layer-limit") {
            const auto value=integer();if(value!=1 && value!=2 && value!=4)throw std::invalid_argument("--surface-layer-limit requires 1, 2 or 4");
            result.render.surfaceLayerLimit=int(value);
        } else if (option == L"--surface-paint-layer") {
            const auto value=integer();if(value>3)throw std::invalid_argument("--surface-paint-layer requires 0..3");result.render.surfacePaintLayer=int(value);
        }
        else if (option == L"--no-shadows") result.render.shadowsEnabled = false;
        else if (option == L"--no-atmosphere") result.render.atmosphereEnabled = false;
        else if (option == L"--clouds") result.render.cloudsEnabled = true;
        else if (option == L"--no-clouds") result.render.cloudsEnabled = false;
        else if (option == L"--taa") result.render.taaEnabled = true;
        else if (option == L"--no-taa") result.render.taaEnabled = false;
        else if (option == L"--tsr") result.render.tsrEnabled = true;
        else if (option == L"--no-tsr") result.render.tsrEnabled = false;
        else if (option == L"--cloud-temporal") result.render.cloudTemporalEnabled = true;
        else if (option == L"--no-cloud-temporal") result.render.cloudTemporalEnabled = false;
        else if (option == L"--taa-samples") {
            const auto samples = integer();
            if (std::find(taaSampleCounts.begin(), taaSampleCounts.end(), samples) == taaSampleCounts.end())
                throw std::invalid_argument("--taa-samples requires 8, 16, 32 or 64");
            result.render.taaSamples = int(samples);
        } else if (option == L"--cloud-sampling") {
            const auto value = next();
            if (value == L"full") result.render.cloudSampling = 0;
            else if (value == L"checkerboard") result.render.cloudSampling = 1;
            else if (value == L"quarter") result.render.cloudSampling = 2;
            else throw std::invalid_argument("--cloud-sampling requires full, checkerboard or quarter");
        }
        else if (option == L"--cloud-steps") {
            const auto steps = integer();
            if (std::find(cloudStepCounts.begin(), cloudStepCounts.end(), steps) == cloudStepCounts.end())
                throw std::invalid_argument("--cloud-steps requires 32, 64 or 96");
            result.render.cloudSteps = int(steps);
        }
        else if (option == L"--shadow-resolution") {
            const auto resolution = integer();
            if (resolution > shadowResolutions.back() || !validShadowResolution(int(resolution)))
                throw std::invalid_argument("--shadow-resolution requires 1024, 2048 or 4096");
            result.render.shadowResolution = int(resolution);
            shadowResolutionOverride = true;
        } else if (option == L"--tone-map") {
            const auto value = next();
            if (value == L"aces") result.render.toneMapping = ToneMapping::Aces;
            else if (value == L"reinhard") result.render.toneMapping = ToneMapping::Reinhard;
            else if (value == L"linear") result.render.toneMapping = ToneMapping::Linear;
            else throw std::invalid_argument("--tone-map requires aces, reinhard or linear");
        } else if (option == L"--morton") result.morton = true;
        else if (option == L"--capture-dir") result.captures = next();
        else if (option == L"--capture-clouds") { result.captures = next(); result.cloudCaptures = true; }
        else if (option == L"--capture-cloud-storm") { result.captures = next(); result.stormCaptures = true; }
        else if (option == L"--capture-cloud-forms") { result.captures = next(); result.stormFormCaptures = true; }
        else if (option == L"--capture-cloud-seas") { result.captures = next(); result.cloudSeaCaptures=true; }
        else if (option == L"--capture-render-debug") { result.captures=next(); result.renderDebugCaptures=true; }
        else if (option == L"--sky-light") result.render.skyLightEnabled=true;
        else if (option == L"--no-sky-light") result.render.skyLightEnabled=false;
        else if (option == L"--no-tall-clouds") result.render.tallCloudsEnabled=false;
        else if (option == L"--render-debug") {
            const auto value=next();
            const auto mode=std::find_if(renderDebugNames.begin(),renderDebugNames.end(),[&](const auto* name) {return value==name;});
            if (mode==renderDebugNames.end()) throw std::invalid_argument("Unknown render debug view");
            result.render.renderDebug=RenderDebug(mode-renderDebugNames.begin());
        }
        else if (option == L"--cloud-seed") {
            const auto value=next();
            if (value==L"random") {
                std::random_device random;
                const std::uint64_t high=random();
                result.cloudWeatherSeed=(high<<32)|std::uint64_t(random());
            } else {
                if (value.empty() || value.find_first_not_of(L"0123456789")!=std::wstring::npos)
                    throw std::invalid_argument("--cloud-seed requires an unsigned integer or random");
                result.cloudWeatherSeed=std::stoull(value);
            }
        }
        else if (option == L"--capture-cloud-grazing") {result.captures=next();result.cloudGrazingCaptures=true;}
        else if (option == L"--capture-temporal") { result.captures = next(); result.temporalCaptures = true; }
        else if (option == L"--capture-stability") { result.captures = next(); result.stabilityCaptures = true; }
        else if (option == L"--capture-shadows") { result.captures = next(); result.shadowCaptures = true; }
        else if (option == L"--capture-surfaces") {result.captures=next();result.surfaceCaptures=true;}
        else if (option == L"--capture-materials") {result.captures=next();result.materialCaptures=true;}
        else if (option == L"--replay-cloud-flight") result.cloudFlight = true;
        else if (option == L"--save-orbit-to-ctrl6") result.saveOrbitToCtrl6 = next();
        else if (option == L"--replay-trajectory") result.replayTrajectory = next();
        else if (option == L"--export-flight") { result.captures=next(); result.flightExport.enabled=true; }
        else if (option == L"--flight-trajectory") result.flightExport.trajectory=next();
        else if (option == L"--flight-route") {
            const auto route=next();
            if (route==L"forest") result.flightExport.route=FlightRoute::Forest;
            else if (route==L"alpine") result.flightExport.route=FlightRoute::Alpine;
            else if (route==L"cloud") result.flightExport.route=FlightRoute::Cloud;
            else throw std::invalid_argument("--flight-route requires forest, alpine or cloud");
        } else if (option == L"--flight-resolution") {
            const auto size=next();
            const auto x=size.find_first_of(L"xX");
            if (x==std::wstring::npos || size.find_first_not_of(L"0123456789",0)!=x ||
                x==0 || x+1==size.size() || size.find_first_not_of(L"0123456789",x+1)!=std::wstring::npos)
                throw std::invalid_argument("--flight-resolution requires WIDTHxHEIGHT");
            const auto width=std::stoull(size.substr(0,x)),height=std::stoull(size.substr(x+1));
            if (width<16 || width>8192 || height<16 || height>8192)
                throw std::invalid_argument("Flight dimensions require 16 to 8192 pixels per axis");
            result.flightExport.width=unsigned(width);
            result.flightExport.height=unsigned(height);
        } else if (option == L"--flight-fps") result.flightExport.fps=flightNumber(1,240);
        else if (option == L"--flight-seconds") result.flightExport.seconds=flightNumber(.01,3600);
        else if (option == L"--capture-cloud-flight") { result.captures = next(); result.cloudFlightCaptures = true; }
        else if (option == L"--capture-lod-ranges") { result.captures = next(); result.lodRangeCaptures = true; }
        else if (option == L"--capture-invokers") { result.captures = next(); result.invokerCaptures = true; }
        else if (option == L"--capture-ecology") {
            result.captures = next();
            result.ecologyCaptures = true;
        }
        else if (option == L"--capture-ecology-pick") { result.captures = next(); result.ecologyPickCaptures = true; }
        else if (option == L"--capture-snow" || option == L"--capture-live-snow") {
            result.captures=next();
            result.snowCapture=option==L"--capture-snow";
            result.liveSnowCapture=option==L"--capture-live-snow";
        }
        else if (option == L"--capture-invoker-snow") { result.captures=next(); result.invokerSnowCapture=true; }
        else if (option == L"--capture-ecology-deformation") { result.captures=next(); result.ecologyPoseCapture=true; }
        else if (option == L"--capture-meadow") {
            result.captures = next();
            result.meadowCaptures = true;
        }
        else if (option == L"--capture-alpine") { result.captures=next(); result.alpineCaptures=true; }
        else if (option == L"--capture-alpine-lookout" || option == L"--capture-alpine-native") {
            result.captures=next();
            result.alpineLookoutCapture=option==L"--capture-alpine-lookout";
            result.alpineNativeCapture=option==L"--capture-alpine-native";
        }
        else if (option == L"--capture-alpine-flight") { result.captures=next(); result.alpineFlightCaptures=true; }
        else if (option == L"--capture-alpine-cliff") { result.captures=next(); result.alpineCliffCapture=true; }
        else if (option == L"--no-ecology-objects") result.ecologyObjects = false;
        else if (option == L"--no-ecology-wind") result.render.ecologyWind = false;
        else if (option == L"--no-ecology-distance-shadows") result.render.ecologyDistanceShadows = false;
        else if (option == L"--no-ecology-contact-shadows") result.render.ecologyContactShadows = false;
        else if (option == L"--no-ecology-valley-fog") result.render.ecologyValleyFog = false;
        else if (option == L"--capture-invoker-stress") {
            result.captures = next(); result.clipmapCaptures = result.invokerStressCaptures = true;
        }
        else if (option == L"--capture-invoker-lod0") {
            result.captures = next(); result.clipmapCaptures = result.invokerStressCaptures = result.invokerLod0Captures = true;
        }
        else if (option == L"--capture-invoker-moving-load") {
            result.captures = next(); result.clipmapCaptures = result.invokerStressCaptures = result.invokerMovingLoadCaptures = true;
        }
        else if (option == L"--capture-invoker-contract") {
            result.captures = next(); result.clipmapCaptures = result.invokerStressCaptures = result.invokerContractCaptures = true;
        }
        else if (option == L"--capture-clipmaps") { result.captures = next(); result.clipmapCaptures = true; }
        else if (option == L"--capture-clipmap-loading") {
            result.captures = next(); result.clipmapCaptures = result.clipmapLoadingCaptures = true;
        }
        else if (option == L"--clipmap") {
            const auto mode = next();
            if (mode != L"on" && mode != L"off") throw std::invalid_argument("--clipmap requires on or off");
            result.clipmap = mode == L"on";
        }
        else if (option == L"--sdf-threads") {
            const auto threads = integer();
            if (threads > std::numeric_limits<int>::max()) throw std::invalid_argument("--sdf-threads is out of range");
            result.sdfThreads = static_cast<int>(threads);
        }
        else if (option == L"--dag-encoding") {
            const auto mode = next();
            if (mode == L"ssvdag") result.dagEncoding = DagEncoding::Ssvdag;
            else if (mode == L"scomdag") result.dagEncoding = DagEncoding::Scomdag;
            else if (mode != L"svdag") throw std::invalid_argument("--dag-encoding requires svdag, ssvdag or scomdag");
        }
        else if (option == L"--show-ranges") result.showRanges = true;
#if VOXEL_PROFILING
        else if (option == L"--perf-capture") result.perfPath = next();
        else if (option == L"--perf-frames") {
            result.perfFrames=integer();
            if (!result.perfFrames) throw std::invalid_argument("Expected a positive frame count");
        }
        else if (option == L"--perf-invoker") {
            result.perfInvoker=integer();
            if (!result.perfInvoker) throw std::invalid_argument("Invoker numbers start at 1");
        }
        else if (option == L"--perf-markers") result.perfMarkers=true;
        else if (option == L"--profile-stream") result.streamProfile = next();
        else if (option == L"--profile-gorge") result.gorgeProfile = next();
#endif
        else if (option == L"--capture-bird-closeup") result.birdCloseupCapture = next();
        else if (option == L"--model-scene") result.modelScene = next();
        else if (option == L"--model-spacing") result.modelSpacing = parseVoxelDensity(next());
        else if (option == L"--model-coarsest-spacing") result.modelCoarsestSpacing = parseVoxelDensity(next());
        else if (option == L"--stress-model") result.stressModel = next();
        else if (option == L"--stress-model-baseline") result.stressModelBaseline = true;
        else if (option == L"--voxel-density" || option == L"--density") result.voxelDensity = parseVoxelDensity(next());
        else if (option == L"--lod0-range") result.lod0Cells = parseLod0Cells(next());
        else if (option == L"--seed") result.seed = integer();
        else if (option == L"--terrain") {
            terrainOverride=true;
            const auto value = next();
            std::string ascii(value.size(), ' ');
            std::transform(value.begin(), value.end(), ascii.begin(), [](wchar_t c) {
                return c >= L'a' && c <= L'z' ? static_cast<char>(c) : ' ';
            });
            result.terrain = parseTerrainPreset(ascii);
        }
        else if (option == L"--invokers") {
            result.invoker.count = parseInvokerCount(next());
        } else if (option == L"--invoker-cruise") {
            const auto mode = next();
            if (mode == L"area") result.invoker.mode = InvokerCruiseMode::Area;
            else if (mode == L"great-circle") result.invoker.mode = InvokerCruiseMode::GreatCircle;
            else throw std::invalid_argument("--invoker-cruise requires area or great-circle");
        } else if (option == L"--invoker-patrol-radius-m") result.invoker.patrolRadius = parseInvokerNumber(next());
        else if (option == L"--invoker-cruise-speed") result.invoker.cruiseSpeed = parseInvokerNumber(next());
        else if (option == L"--invoker-return-speed") result.invoker.returnSpeed = parseInvokerNumber(next());
        else if (option == L"--invoker-control-speed") result.invoker.controlSpeed = parseInvokerNumber(next());
        else if (option == L"--scheme") {
            const auto value = next();
            if (value == L"mesh" || value == L"1") result.method = 0;
            else if (value == L"grid" || value == L"2") result.method = 1;
            else if (value == L"dag" || value == L"3") result.method = 2;
            else if (value == L"vdb" || value == L"4") result.method = 3;
            else throw std::invalid_argument("Choose mesh, grid, dag or vdb");
        } else if (option == L"--terrain-material") {
            const auto text=next(); bool found=false;
            for(std::size_t mode=0;mode<terrainMaterialNames.size();++mode) {
                const std::string name=terrainMaterialNames[mode];
                if(text==std::wstring(name.begin(),name.end())) {result.render.terrainMaterial=TerrainMaterial(mode);found=true;break;}
            }
            if(!found)throw std::invalid_argument("Choose legacy, triplanar, biplanar, stochastic or solid");
        } else if (option == L"--material-atlas") {
            const auto text=next();bool found=false;
            for(std::size_t mode=0;mode<materialAtlasNames.size();++mode) {
                const std::string name=materialAtlasNames[mode];
                if(text==std::wstring(name.begin(),name.end())) {result.render.materialAtlas=MaterialAtlas(mode);found=true;break;}
            }
            if(!found)throw std::invalid_argument("Choose off, grid, fastatlas or tabi");
        } else if (option == L"--material-atlas-resolution") {
            const auto value=integer();
            if(value!=1024 && value!=2048 && value!=4096)throw std::invalid_argument("Atlas resolution must be 1024, 2048 or 4096");
            result.render.materialAtlasResolution=int(value);
        } else if (!renderOption(cameraParameters) && !renderOption(grassInteractionParameters) && !renderOption(surfaceParameters) && !renderOption(terrainMaterialParameters) && !renderOption(shadowParameters) && !renderOption(atmosphereParameters) &&
                   !renderOption(cloudParameters) && !renderOption(taaParameters) && !renderOption(tsrParameters) &&
                   !renderOption(cloudTemporalParameters) && !renderOption(hdrParameters))
            throw std::invalid_argument("Unknown viewer option");
    }
#if VOXEL_PROFILING
    if (result.perfInvoker>std::uint64_t(result.invoker.count))
        throw std::invalid_argument("--perf-invoker exceeds the invoker count");
    if (result.perfPath.empty() && (result.perfFrames || result.perfMarkers || result.perfInvoker))
        throw std::invalid_argument("Performance options require --perf-capture FILE");
    if (!result.perfPath.empty() && ((!result.captures.empty() && !result.ecologyPoseCapture && !result.liveSnowCapture) || result.flightExport.enabled ||
        !result.birdCloseupCapture.empty() || !result.saveOrbitToCtrl6.empty() || result.cloudFlight))
        throw std::invalid_argument("Use performance capture in interactive mode");
#endif
    // Resolve terrain defaults after parsing so explicit flags win regardless
    // of whether they appear before or after --terrain.
    if (result.ecologyCaptures || result.meadowCaptures) {
        result.terrain = TerrainPreset::Ecology;
        result.invoker.count = std::max(int(biomes.size()), result.invoker.count);
    }
    if (result.alpineCaptures || result.alpineFlightCaptures || result.alpineCliffCapture || !result.saveOrbitToCtrl6.empty())
        result.terrain=TerrainPreset::Ecology;
    if (result.snowCapture || result.invokerSnowCapture || result.ecologyPoseCapture || result.alpineLookoutCapture) {
        result.terrain=TerrainPreset::Ecology;
        result.warp=true;
        result.render.cloudsEnabled=false;
    }
    if (result.alpineNativeCapture) {
        result.terrain=TerrainPreset::Ecology;
        result.render.vsyncEnabled=false;
        if (result.warp || result.d3dDebug) throw std::invalid_argument("Native alpine capture requires hardware DX12 without the debug layer");
    }
    if (result.liveSnowCapture) {
        result.terrain=TerrainPreset::Ecology;
        result.render.vsyncEnabled=false;
    }
    if (result.snowCaptureDirection && !result.liveSnowCapture && !result.snowCapture)
        throw std::invalid_argument("--snow-capture-location requires --capture-snow or --capture-live-snow");
    if (!result.replayTrajectory.empty() && !terrainOverride) result.terrain=TerrainPreset::Ecology;
    if (result.flightExport.enabled && result.flightExport.route!=FlightRoute::Cloud) {
        if (terrainOverride && result.terrain!=TerrainPreset::Ecology)
            throw std::invalid_argument("Forest and alpine flights require the ecology planet");
        result.terrain=TerrainPreset::Ecology;
    }
    const auto defaults = defaultRenderSettings(result.terrain);
    if (!shadowResolutionOverride) result.render.shadowResolution = defaults.shadowResolution;
    for (std::size_t field = 0; field < terrainRenderFields.size(); ++field)
        if (!renderOverrides[field]) result.render.*terrainRenderFields[field] = defaults.*terrainRenderFields[field];
    if (!renderOverrides.back() && (result.cloudFlightCaptures || result.cloudCaptures || result.stormCaptures ||
         result.stormFormCaptures || result.temporalCaptures || result.cloudGrazingCaptures))
        result.render.cloudSeaStrength=0;
    if (!validInvokerSettings(result.invoker)) throw std::invalid_argument("Invalid Invoker settings");
    if(result.render.surfaceLodEnd<=result.render.surfaceLodStart)throw std::invalid_argument("Surface LOD fade end must be greater than start");
    if ((!result.stressModel.empty() || result.stressModelBaseline) &&
        (!result.invokerStressCaptures || result.invokerContractCaptures || result.stressModel.empty() || !result.modelScene.empty()))
        throw std::invalid_argument("Model stress requires --capture-invoker-stress and --stress-model OBJ");
    if (result.clipmapCaptures) {
        if (!result.clipmap && !result.invokerStressCaptures)
            throw std::invalid_argument("Clipmap-specific captures require --clipmap on");
        result.clipmapCaptureCount = result.invoker.count;
        result.invoker.count = std::min(2, result.invoker.count);
    }
    return result;
}

std::uint32_t color(Vec rgb, int code) {
    auto byte = [](double value) { return std::uint32_t(std::lround(std::clamp(value, 0.0, 1.0) * 255)); };
    return byte(rgb.x) | (byte(rgb.y) << 8) | (byte(rgb.z) << 16) | (std::uint32_t(code) << 24);
}

Vertex vertex(Vec p, Vec normal, std::uint32_t material) {
    return {p, normal, material};
}

void flatTriangle(std::vector<Vertex>& batch, Vec a, Vec b, Vec c, Vec outward, std::uint32_t material) {
    Vec n = unit(cross(b - a, c - a), outward);
    if (dot(n, outward) < 0) {
        n = n * -1;
        std::swap(b, c);
    }
    for (const Vec p : {a, b, c}) batch.push_back(vertex(p, n, material));
}

void appendBox(std::vector<Vertex>& batch, const Shape& shape, Vec p, std::uint32_t material) {
    const auto transform = [&](Vec v) { return p + shape.direction(v); };
    for (int axis = 0; axis < 3; ++axis) for (int side : {-1, 1}) {
        const int u = (axis + 1) % 3, v = (axis + 2) % 3;
        Vec a = shape.size * -1, b = a, c = a, d = a;
        a[axis] = b[axis] = c[axis] = d[axis] = side * shape.size[axis];
        b[u] = c[u] = shape.size[u];
        c[v] = d[v] = shape.size[v];
        const Vec normal = shape.axes[axis] * side;
        flatTriangle(batch, transform(a), transform(b), transform(c), normal, material);
        flatTriangle(batch, transform(a), transform(c), transform(d), normal, material);
    }
}

void appendRound(std::vector<Vertex>& batch, const Shape& shape, Vec p, std::uint32_t material) {
    constexpr int rings = 5;
    constexpr int slices = 12;
    const double segment = shape.kind == ShapeKind::Capsule ? shape.size.z : 0;
    // Two hemispheres with an optional cylindrical band between their equators.
    const int rows = 2 * (rings + 1);
    auto at = [&](int row, int column) {
        const bool bottom = row <= rings;
        const double latitude = (bottom ? row - rings : row - rings - 1) * (pi * 0.5 / rings);
        const double angle = column * (2 * pi / slices);
        const Vec n{std::cos(latitude) * std::cos(angle), std::cos(latitude) * std::sin(angle), std::sin(latitude)};
        const Vec offset = n * shape.size.x + Vec{0, 0, bottom ? -segment : segment};
        return vertex(p + shape.direction(offset), shape.direction(n), material);
    };
    for (int row = 0; row + 1 < rows; ++row) {
        if (row == rings && segment == 0) continue;
        for (int i = 0; i < slices; ++i) {
            const auto a = at(row, i), b = at(row, i + 1), c = at(row + 1, i + 1), d = at(row + 1, i);
            if (row > 0) batch.insert(batch.end(), {a, b, c});
            if (row < rows - 2) batch.insert(batch.end(), {a, c, d});
        }
    }
}

void appendBeacon(std::vector<Vertex>& batch, Vec surface, double size, bool selected) {
    const Vec up = unit(surface);
    const auto axes = frameAt(up);
    const auto shell = color(selected ? Vec{0.07, 0.56, 0.77} : Vec{0.8, 0.32, 0.10}, 253);
    const auto belt = color(selected ? Vec{0.39, 0.88, 1.0} : Vec{1.0, 0.72, 0.34}, 253);
    constexpr int sides = 8;
    std::array<Vec, sides> directions;
    for (int i = 0; i < sides; ++i) {
        const double angle = 2 * pi * i / sides;
        directions[i] = axes[0] * std::cos(angle) + axes[1] * std::sin(angle);
    }
    const Vec bottom = surface + up * (size * 0.89), top = surface + up * (size * 1.11);
    const Vec tip = surface + up * (size * 2);
    for (int i = 0; i < sides; ++i) {
        const Vec x = directions[i] * (size * 0.5), y = directions[(i + 1) % sides] * (size * 0.5);
        const Vec normal = unit(x + y);
        flatTriangle(batch, surface, bottom + x, bottom + y, normal, shell);
        flatTriangle(batch, bottom + x, top + x, top + y, normal, belt);
        flatTriangle(batch, bottom + x, top + y, bottom + y, normal, belt);
        flatTriangle(batch, tip, top + x, top + y, normal, shell);
    }
}

Vec moveOnPlanet(const Planet& planet, Vec position, Vec tangent, double meters) {
    const double angle = meters / length(position);
    return planet.surface(unit(unit(position) * std::cos(angle) + tangent * std::sin(angle)));
}

#include "snow_trail.inl"

class App {
public:
    explicit App(Options options) : opts_(std::move(options)), planet_(opts_.seed, opts_.terrain), method_(opts_.method),
                                    lod0Cells_(opts_.lod0Cells) {
        if (opts_.terrain == TerrainPreset::Ecology) surface_ = true;
        else standardShadowResolution_ = opts_.render.shadowResolution;
        flight_.setSurfaceMode(opts_.render.freeCameraSurfaceMode);
        if (opts_.modelSpacing > opts_.modelCoarsestSpacing) throw std::invalid_argument("Invalid model voxel LOD range");
        if (!opts_.modelScene.empty() && std::filesystem::exists(opts_.modelScene)) {
            modelInstances_ = loadModelScene(opts_.modelScene);
            for (const auto& instance : modelInstances_) nextModelId_ = std::max(nextModelId_, instance.id + 1);
        }
    }
    ~App() {
#if VOXEL_PROFILING
        gpuProfiler_.reset();
        cpuProfiler_.reset();
#endif
        birds_.reset();
        wildlife_.reset();
        ecology_.reset();
        world_.reset();
        renderer_.reset();
        if (IsWindow(window_)) DestroyWindow(window_);
        if (font_) DeleteObject(font_);
        if (background_) DeleteObject(background_);
    }

    void create(HINSTANCE instance, int show) {
        background_ = CreateSolidBrush(RGB(17, 23, 33));
        font_ = CreateFontW(-16, 0, 0, 0, FW_MEDIUM, FALSE, FALSE, FALSE, DEFAULT_CHARSET, OUT_DEFAULT_PRECIS,
                            CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY, DEFAULT_PITCH | FF_DONTCARE, L"Segoe UI");
        WNDCLASSEXW parent{};
        parent.cbSize = sizeof(parent);
        parent.hInstance = instance;
        parent.lpfnWndProc = windowProcedure;
        parent.lpszClassName = windowClass;
        parent.hCursor = LoadCursorW(nullptr, IDC_ARROW);
        parent.hIcon = LoadIconW(nullptr, IDI_APPLICATION);
        parent.hbrBackground = background_;
        if (!RegisterClassExW(&parent)) throw std::runtime_error("Register the viewer window failed");
        WNDCLASSEXW viewport = parent;
        viewport.lpfnWndProc = viewportProcedure;
        viewport.lpszClassName = viewportClass;
        viewport.hbrBackground = nullptr;
        viewport.hCursor = LoadCursorW(nullptr, IDC_SIZEALL);
        if (!RegisterClassExW(&viewport)) throw std::runtime_error("Register the Direct3D viewport failed");

        RECT screen{};
        SystemParametersInfoW(SPI_GETWORKAREA, 0, &screen, 0);
        const int width = std::min(1340L, screen.right - screen.left);
        const int height = std::min(850L, screen.bottom - screen.top);
        const auto wideAscii = [](const char* text) {
            std::wstring out;
            if (text) for (const char* p = text; *p; ++p) out.push_back(wchar_t(*p));
            return out;
        };
        const std::wstring title = L"VoxelWorld v" + wideAscii(VOXEL_APP_VERSION) + L" (" + wideAscii(VOXEL_GIT_SHA) +
                                   L")  |  Planet collision viewer";
#if VOXEL_PROFILING
        normalTitle=title;
#endif
        window_ = CreateWindowExW(0, windowClass, title.c_str(), WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN,
                                   screen.left + (screen.right - screen.left - width) / 2,
                                   screen.top + (screen.bottom - screen.top - height) / 2,
                                   width, height, nullptr, nullptr, instance, this);
        if (!window_) throw std::runtime_error("Create the viewer window failed");
        viewport_ = CreateWindowExW(0, viewportClass, nullptr, WS_CHILD | WS_VISIBLE, 0, 0, 1, 1, window_, nullptr, instance, this);
        // Game hotkeys must receive VK_P/WASD rather than IME composition.
        // Settings controls keep their own default input contexts.
        ImmAssociateContext(window_, nullptr);
        ImmAssociateContext(viewport_, nullptr);
        if (!viewport_) throw std::runtime_error("Create the Direct3D viewport failed");
        for (int i = 0; i < int(toolbarButtons.size()); ++i) {
            buttons_[i] = CreateWindowExW(0, L"BUTTON", toolbarButtons[i].label, WS_VISIBLE | WS_CHILD | WS_TABSTOP | BS_OWNERDRAW,
                                           0, 0, 1, 1, window_, reinterpret_cast<HMENU>(INT_PTR(i + 1)), instance, nullptr);
            if (!buttons_[i]) throw std::runtime_error("Create viewer toolbar failed");
            SendMessageW(buttons_[i], WM_SETFONT, reinterpret_cast<WPARAM>(font_), FALSE);
        }
        createCombo(instance, Density, L"Voxel step", 80, 156);
        createCombo(instance, CameraTarget, L"Camera", 66, 125);
        createCombo(instance, TerrainStyle, L"Terrain", 65, 177);
        for (const auto* label : terrainLabels) addComboItem(TerrainStyle, label);
        SendMessageW(combo(TerrainStyle), CB_SETCURSEL, WPARAM(opts_.terrain), 0);
        for (int i = 0; i < int(voxelDensities.size()); ++i) {
            std::wostringstream label;
            label << voxelDensities[i] << L"x (" << voxelDensities[i] << L" m)";
            addComboItem(Density, label.str());
            if (voxelDensities[i] == opts_.voxelDensity) SendMessageW(combo(Density), CB_SETCURSEL, WPARAM(i), 0);
        }
        createFooter(instance);
        arrange();
        ShowWindow(window_, show);
        UpdateWindow(window_);
        renderer_ = std::make_unique<Dx12Renderer>(viewport_, opts_.warp,
            opts_.d3dDebug || (!opts_.captures.empty() && !opts_.alpineNativeCapture && !opts_.liveSnowCapture));
        if (opts_.alpineNativeCapture && renderer_->isWarp())
            throw std::runtime_error("Native alpine capture could not initialize a hardware adapter");
#if VOXEL_PROFILING
        gpuProfiler_ = std::make_unique<GpuProfilerWindow>(window_);
        cpuProfiler_ = std::make_unique<CpuProfilerWindow>(window_);
#endif
        if (opts_.render.cloudsEnabled && opts_.render.cloudSeaStrength>0)
            renderer_->prepareCloudWeather(opts_.terrain,opts_.cloudWeatherSeed.value_or(opts_.seed));
        renderer_->setShadowResolution(opts_.render.shadowResolution);
        showRanges_ = opts_.showRanges;
        if (opts_.snowCapture || opts_.invokerSnowCapture || opts_.ecologyPoseCapture || opts_.alpineLookoutCapture) return;
        rebuild();
    }

    int run() {
        const int code=runLoop();
#if VOXEL_PROFILING
        stopPerf();
#endif
        return code;
    }

private:
#if VOXEL_PROFILING
    void startPerf(const std::filesystem::path& path) {
        recording=std::make_unique<perf::Recorder>(path,*renderer_,opts_.seed,opts_.perfMarkers);
        SetWindowTextW(buttons_[PerfCapture-1],L"Stop capture");
        SetWindowTextW(window_,(L"REC  |  "+path.wstring()+L"  |  Ctrl+Shift+P to stop").c_str());
        repaintButtons();
    }
    void stopPerf() {
        if (!recording) return;
        trace=nullptr;
        recording->finish(*renderer_);
        recording.reset();
        SetWindowTextW(buttons_[PerfCapture-1],L"Perf capture");
        SetWindowTextW(window_,normalTitle.c_str());
        repaintButtons();
    }
    void togglePerf() {
        if (recording) { stopPerf(); return; }
        wchar_t path[MAX_PATH]=L"VoxelWorld.vperf";
        OPENFILENAMEW dialog{};
        dialog.lStructSize=sizeof(dialog);
        dialog.hwndOwner=window_;
        dialog.lpstrFilter=L"Voxel performance (*.vperf)\0*.vperf\0";
        dialog.lpstrFile=path;
        dialog.nMaxFile=MAX_PATH;
        dialog.lpstrDefExt=L"vperf";
        dialog.Flags=OFN_OVERWRITEPROMPT|OFN_PATHMUSTEXIST|OFN_NOCHANGEDIR;
        if (GetSaveFileNameW(&dialog)) {
            try { startPerf(path); }
            catch (const std::exception& e) { MessageBoxA(window_,e.what(),"Cannot start capture",MB_ICONERROR); }
        }
    }
#endif
    int runLoop() {
        if (opts_.flightExport.enabled) return exportFlight();
        if (opts_.alpineFlightCaptures) return captureAlpineFlight();
        if (opts_.alpineCliffCapture) return captureAlpineCliff();
        if (opts_.alpineNativeCapture) return captureAlpineNative();
        if (opts_.alpineLookoutCapture) return captureAlpineLookout();
        if (opts_.alpineCaptures) return captureAlpine();
        if (opts_.meadowCaptures) return captureMeadow();
        if (opts_.snowCapture) return captureSnow();
        if (opts_.invokerSnowCapture) return captureInvokerSnow();
        if (opts_.liveSnowCapture) return captureLiveSnow();
        if (opts_.ecologyPoseCapture) return captureEcologyDeformation();
        if (opts_.renderDebugCaptures) return captureRenderDebug();
        if (opts_.ecologyPickCaptures) return captureEcologyPick();
        if (opts_.ecologyCaptures) return captureEcology();
        if(opts_.cloudGrazingCaptures)return captureCloudGrazing();
        if(opts_.surfaceCaptures)return captureSurfaces();
        if(opts_.materialCaptures)return captureMaterials();
        if (opts_.shadowCaptures) return captureShadows();
        if (opts_.invokerStressCaptures) return captureInvokerStress();
        if (opts_.clipmapLoadingCaptures) return captureInvokerLoading();
        if (opts_.clipmapCaptures) return captureClipmaps();
        if (opts_.invokerCaptures) {
            const auto original = opts_.invoker;
            captureInvokerControls();
            std::ofstream report(opts_.captures / "invoker-validation.txt");
            report << "mode=" << (original.mode == InvokerCruiseMode::Area ? "area" : "great-circle")
                   << "\ncount=" << original.count << "\npatrol_radius_m=" << original.patrolRadius
                   << "\ncruise_speed_mps=" << original.cruiseSpeed << "\nreturn_speed_mps=" << original.returnSpeed
                   << "\ncontrol_speed_mps=" << original.controlSpeed
                   << "\nspeed_limits=passed\ncontrol_pauses_route=passed\nnumpad_speed_keys=passed"
                   << "\nreturn_to_frozen_route=passed\nmode_change_preserves_positions=passed"
                   << "\ncount_change_preserves_bodies=passed\ncount_10000_navigation_and_last_target=passed"
                   << "\ncount_10000_terrain_stress=not_run\nglobal_surface_placement=passed"
                   << "\ncamera_follow_keeps_cruising=passed\ncruise_while_terrain_pending=passed\nscenarios=passed\n";
            return 0;
        }
        if (!opts_.saveOrbitToCtrl6.empty()) {
            const auto poses = orbitToCtrl6Trajectory(60.0, 30.0);
            saveFlightPoses(opts_.saveOrbitToCtrl6, poses);
            return 0;
        }
        if (opts_.cloudFlightCaptures) return captureCloudFlight();
        if (opts_.cloudSeaCaptures) return captureCloudSeas();
        if (opts_.cloudFlight) return replayCloudFlight();
        if (opts_.lodRangeCaptures) return captureLodRanges();
        if (opts_.stabilityCaptures) return captureStability();
        if (opts_.temporalCaptures) return captureTemporal();
        if (opts_.cloudCaptures) return captureClouds();
        if (opts_.stormCaptures || opts_.stormFormCaptures) return captureCloudStorm();
        if (!opts_.captures.empty()) return captureAll();
        renderer_->setFramePipelining(true);
#if VOXEL_PROFILING
        std::ofstream profile, gorgeProfile;
        int profileFrame = 0;
        double profileSeconds = 0;
        if (!opts_.streamProfile.empty()) {
            profile.open(opts_.streamProfile);
            profile.exceptions(std::ios::badbit | std::ios::failbit);
            profile << "frame,frame_ms,physics_ms,publication_ms,terrain_ms,status_ms,draw_ms,built_chunks,"
                       "lod0_covered,lod_update_ms,plan_ms,sample_cpu_ms,lod0_headroom_m,rolled_invoker,rolled_lod\n";
            selectCameraTarget(1);
        }
#endif
        if (!opts_.birdCloseupCapture.empty() && opts_.terrain == TerrainPreset::Ecology && birds_) {
            renderer_->setFramePipelining(false);
            const Vec site = planet_.surface(planet_.ecologySite(Biome::Grassland));
            const Vec up = unit(site);
            const auto basis = frameAt(up);
            const Vec birdPos = site + up * 12.0;
            // Place a single LOD0 soaring bird right in front of the camera for close-up mesh & plumage inspection!
            const auto lodMeshes = birds_->gpuLodMeshes();
            renderer_->setSkinnedMeshes(lodMeshes, BirdFlockManager::kSkinnedSpeciesId);
            std::vector<GpuSkinnedInstance> insts;
            std::vector<GpuSkinMatrix> bones;
            birds_->updateGpu({site}, birdPos, 1.0 / 60.0, insts, bones);
            if (!insts.empty()) {
                // Re-anchor the first bird cleanly at `birdPos` in full LOD0 with mid-flap soaring pose.
                auto b = insts.front();
                auto splitVec = [](Vec v, float hi[4], float lo[4], float wHi, float wLo) {
                    hi[0] = float(v.x); lo[0] = float(v.x - double(hi[0]));
                    hi[1] = float(v.y); lo[1] = float(v.y - double(hi[1]));
                    hi[2] = float(v.z); lo[2] = float(v.z - double(hi[2]));
                    hi[3] = wHi;        lo[3] = wLo;
                };
                splitVec(birdPos, b.originHi, b.originLo, 1.15f, 0.0f);
                splitVec(birdPos, b.prevOriginHi, b.prevOriginLo, 1.15f, 0.0f);
                const Vec r = basis[0], f = basis[1], u = up;
                for (int c = 0; c < 3; ++c) {
                    b.right[c] = b.prevRight[c] = float(r[c]);
                    b.forward[c] = b.prevForward[c] = float(f[c]);
                    b.up[c] = b.prevUp[c] = float(u[c]);
                }
                b.lod = 0;
                renderer_->setSkinnedInstances({b}, bones);
            }
            Camera view = camera();
            view.eye = birdPos + basis[0] * 1.15 + basis[1] * 0.95 + up * 1.10;
            view.forward = unit(birdPos - view.eye);
            view.right = unit(cross(view.forward, up));
            view.up = unit(cross(view.right, view.forward));
            view.nearPlane = 0.05;
            updateTerrain(false);
            for (int warm = 0; warm < 4; ++warm) drawTerrain(view, {});
            drawTerrain(view, {}, opts_.birdCloseupCapture);
            return 0;
        }
#if VOXEL_PROFILING
        if (!opts_.gorgeProfile.empty() && opts_.terrain == TerrainPreset::Ecology) {
            const auto [view, ground] = alpineView(0);
            moveEcologyView(view, ground);
            updateTerrain(false);
            gorgeProfile.open(opts_.gorgeProfile);
            gorgeProfile.exceptions(std::ios::badbit | std::ios::failbit);
            gorgeProfile << "frame,wall_ms,cpu_work_ms,gpu_total_ms,fence_wait_ms,present_ms,physics_ms,"
                            "terrain_stream_ms,ecology_stream_ms,wildlife_ms,birds_ms,obj_upload_ms,"
                            "dx12_record_ms,ui_status_ms,other_cpu_ms,wolves,birds,dyn_verts,vis_pages\n";
        }
#endif
        if (!opts_.replayTrajectory.empty()) {
            const auto poses = readFlightPoses(opts_.replayTrajectory);
            const Vec anchor = planet_.surface(unit(poses.back().eye));
            startTrajectory(poses, anchor, opts_.replayTrajectory.filename().wstring());
        }
#if VOXEL_PROFILING
        if (opts_.perfInvoker) selectCameraTarget(std::size_t(opts_.perfInvoker));
        if (!opts_.perfPath.empty()) startPerf(opts_.perfPath);
        std::vector<ClipmapWindow> profiledWindows;
#endif
        MSG message{};
        auto previous = Clock::now();
        auto lastFooterRefresh = previous;
        double accumulator = 0, streamElapsed = 0;
        while (!closed_) {
#if VOXEL_PROFILING
            const auto captureStart=recording ? perf::now() : 0;
            const auto frameStart = Clock::now();
            const auto msgStart = frameStart;
#endif
            while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE)) {
                if (message.message == WM_QUIT) return int(message.wParam);
                if ((message.message == WM_KEYDOWN || (message.message == WM_SYSKEYDOWN && message.wParam == VK_F10)) &&
                    (message.wParam == VK_F11 || !comboOwnsKeyboard(message.hwnd)) &&
                    key(message.wParam, (message.lParam & (1L << 30)) == 0)) continue;
                TranslateMessage(&message);
                DispatchMessageW(&message);
            }
#if VOXEL_PROFILING
            const double msgMs = milliseconds(msgStart);
#endif
            if (closed_) break;
            if (pending_) {
                const int value = std::exchange(pending_, 0);
                action(value);
            }
            if (IsIconic(window_)) {
                WaitMessage();
                previous = Clock::now();
                continue;
            }
            const auto now = Clock::now();
            const double elapsed = std::clamp(std::chrono::duration<double>(now - previous).count(), 0.0, 0.1);
            previous = now;
#if VOXEL_PROFILING
            if (recording) {
                trace=recording->begin(captureStart ? captureStart : perf::now());
                renderer_->setPerfFrame(trace);
                trace->cpu[perf::Messages]={trace->wall.start,perf::now()};
            }
            PERF_STAMP(cpu[perf::Physics].start);
            const auto physicsStart = Clock::now();
#endif
            if (trajectory_.active) advanceTrajectory(elapsed);
#if VOXEL_PROFILING
            else if (profile.is_open()) moveInvoker(1, 0.25, elapsed, true);
#endif
            else moveControlled(elapsed);
            if (!paused_) {
                accumulator += elapsed;
                while (accumulator >= dt) {
                    tick();
                    accumulator -= dt;
                }
            }
            // The camera keeps moving while simulation is paused.
#if VOXEL_PROFILING
            PERF_STAMP(cpu[perf::Physics].end);
            PERF_STAMP(cpu[perf::Terrain].start);
            const double physicsMs = milliseconds(physicsStart);
            const auto publishStart = Clock::now();
            double uploadMs = 0;
#endif
            const auto published = world_->pollUpdate([&] {
#if VOXEL_PROFILING
                const auto start = Clock::now();
#endif
                const bool ready = stagePreparedTerrain(false);
#if VOXEL_PROFILING
                uploadMs = milliseconds(start);
#endif
                return ready;
            });
#if VOXEL_PROFILING
            const double publicationMs = milliseconds(publishStart) - uploadMs;
            const auto terrainStart = Clock::now();
#endif
            if (published) applyTerrain(*published, false);
            const Camera frameCamera = camera();
            if (recorder_.active) recordTrajectorySample(frameCamera, elapsed);
            trackClipmapMotion(frameCamera.eye, elapsed);
            streamElapsed += elapsed;
#if VOXEL_PROFILING
            if ((streamElapsed >= dt || profile.is_open()) &&
#else
            if (streamElapsed >= dt &&
#endif
                requestTerrainUpdate(frameCamera.eye)) {
                streamElapsed = 0;
            }
#if VOXEL_PROFILING
            PERF_STAMP(cpu[perf::Terrain].end);
            PERF_STAMP(cpu[perf::Status].start);
            const double terrainMs = milliseconds(terrainStart) + uploadMs;
#endif
            const auto statusStart = Clock::now();
#if VOXEL_PROFILING
            fps_ = fps_ * 0.94 + 0.06 / std::max(0.001, elapsed);
#endif
            if (statusStart - lastFooterRefresh >= std::chrono::milliseconds(250)) {
                updateFooter();
                lastFooterRefresh = statusStart;
            }
            updateCameraInfo(frameCamera);
#if VOXEL_PROFILING
            PERF_STAMP(cpu[perf::Status].end);
            PERF_STAMP(cpu[perf::Objects].start);
            const double statusMs = milliseconds(statusStart);
            const auto buildObjStart = Clock::now();
#endif
            buildObjects(elapsed);
#if VOXEL_PROFILING
            PERF_STAMP(cpu[perf::Objects].end);
            const double buildObjMs = milliseconds(buildObjStart);
#endif
            const Camera drawCamera = controllingWolf_ ? camera() : frameCamera;
#if VOXEL_PROFILING
            const auto drawStart = Clock::now();
#endif
            drawTerrain(drawCamera, objects_);
#if VOXEL_PROFILING
            PERF_STAMP(wall.end);
            const double drawMs = milliseconds(drawStart);
            const double wallFrameMs = milliseconds(frameStart);
            const auto rCpu = renderer_->cpuTiming();
            const auto gpuT = renderer_->materialGpuTiming();
            const double terrainStageMs = std::max(0.0, publicationMs + terrainMs);
            const double uiStageMs = msgMs + statusMs;
            const double buildOtherMs = std::max(0.0, buildObjMs - lastWildlifeMs_ - lastBirdsMs_);
            const double drawHostOtherMs = std::max(0.0, drawMs - lastEcologyStreamMs_ - rCpu.fenceWaitMs - rCpu.objectUploadMs - rCpu.dx12RecordMs - rCpu.presentMs);
            const double otherCpuMs = buildOtherMs + drawHostOtherMs;
            const double cpuWorkMs = physicsMs + terrainStageMs + lastEcologyStreamMs_ + lastWildlifeMs_ +
                                     lastBirdsMs_ + rCpu.objectUploadMs + rCpu.dx12RecordMs + uiStageMs + otherCpuMs;
            cpuLastMs_ = cpuLastMs_ > 0.0 ? (cpuLastMs_ * 0.85 + cpuWorkMs * 0.15) : cpuWorkMs;
            CpuFrameTiming cpuFrame{};
            cpuFrame.physicsInputMs = physicsMs;
            cpuFrame.terrainStreamMs = terrainStageMs;
            cpuFrame.ecologyStreamMs = lastEcologyStreamMs_;
            cpuFrame.wildlifeMs = lastWildlifeMs_;
            cpuFrame.birdsMs = lastBirdsMs_;
            cpuFrame.objectUploadMs = rCpu.objectUploadMs;
            cpuFrame.dx12RecordMs = rCpu.dx12RecordMs;
            cpuFrame.uiStatusMs = uiStageMs;
            cpuFrame.otherCpuMs = otherCpuMs;
            cpuFrame.cpuWorkMs = cpuWorkMs;
            cpuFrame.fenceWaitMs = rCpu.fenceWaitMs;
            cpuFrame.presentMs = rCpu.presentMs;
            cpuFrame.wallFrameMs = wallFrameMs;
            cpuFrame.activeWolves = wildlifeStats_.activeWolves;
            cpuFrame.activeBirds = birdStats_.activeBirds;
            cpuFrame.dynamicVertices = objects_.size();
            cpuFrame.visiblePages = rCpu.visiblePages;
            cpuFrame.vsyncEnabled = opts_.render.vsyncEnabled;
            if (trace) {
                trace->terrain=std::uint64_t(opts_.terrain);
                trace->invokers=invokers_.size();
                trace->selected=controlling_ ? selected_+1 : 0;
                trace->wolves=cpuFrame.activeWolves;
                trace->birds=cpuFrame.activeBirds;
                trace->vertices=cpuFrame.dynamicVertices;
                trace->pages=cpuFrame.visiblePages;
                trace->vsync=cpuFrame.vsyncEnabled;
                trace=nullptr;
                const auto saved=recording->submit(*renderer_);
                if (opts_.perfFrames && saved==opts_.perfFrames) return 0;
            }
            if (cpuProfiler_) cpuProfiler_->push(cpuFrame, fps_);
            if (gpuProfiler_) gpuProfiler_->push(gpuT, fps_);
            if (gorgeProfile.is_open()) {
                gorgeProfile << profileFrame++ << ',' << wallFrameMs << ',' << cpuWorkMs << ',' << gpuT.totalMs << ','
                             << rCpu.fenceWaitMs << ',' << rCpu.presentMs << ',' << physicsMs << ','
                             << terrainStageMs << ',' << lastEcologyStreamMs_ << ',' << lastWildlifeMs_ << ','
                             << lastBirdsMs_ << ',' << rCpu.objectUploadMs << ',' << rCpu.dx12RecordMs << ','
                             << uiStageMs << ',' << otherCpuMs << ',' << wildlifeStats_.activeWolves << ','
                             << birdStats_.activeBirds << ',' << objects_.size() << ',' << rCpu.visiblePages << '\n';
                if (profileFrame >= 150) return 0;
            }
            if (profile.is_open()) {
                const auto& windows = world_->clipmapWindows();
                const auto point = invokers_[selected_];
                int rolledInvoker = -1, rolledLod = -1;
                double headroom = 0;
                for (std::size_t i = 0; i < windows.size(); ++i) {
                    const auto& w = windows[i];
                    if (w.invoker == selected_ && w.lod == 0) {
                        const auto gap = min(point - w.box.lo, w.box.hi - point);
                        headroom = std::min({gap.x, gap.y, gap.z});
                    }
                    if (published && windows.size() == profiledWindows.size() &&
                        length(w.box.center() - profiledWindows[i].box.center()) > 0) {
                        rolledInvoker = int(w.invoker);
                        rolledLod = w.lod;
                    }
                }
                if (published || profiledWindows.empty()) profiledWindows = windows;
                profile << profileFrame++ << ',' << milliseconds(frameStart) << ',' << physicsMs << ',' << publicationMs << ','
                        << terrainMs << ',' << statusMs << ',' << milliseconds(drawStart) << ','
                        << (published ? published->build.built : 0) << ',' << world_->hasFinestLod(invokers_[selected_]) << ','
                        << (published ? published->updateMs : 0) << ',' << (published ? published->selectMs : 0) << ','
                        << (published ? published->build.sampleMs : 0) << ',' << headroom << ',' << rolledInvoker << ',' << rolledLod << '\n';
                profileSeconds += elapsed;
                if (profileSeconds >= 8) return 0;
            }
#endif
        }
        return 0;
    }

private:
    struct VisibleBody { std::size_t index; Shape shape; std::uint32_t material; };
    struct TerrainPage { std::set<Key> chunks; std::size_t triangles{}; Box bounds{}; };
    struct PreparedTerrainPage {
        Key key;
        TerrainPage page;
        Box bounds;
        std::vector<GpuVertex> vertices;
        bool resident{};
#if VOXEL_PROFILING
        TerrainLodHistogram lodTriangles{};
#endif
    };
    struct ToolbarCombo { HWND label{}, field{}; int labelWidth{}, fieldWidth{}; };
    struct ModelRenderPage {
        std::weak_ptr<const ModelVoxelLod> voxels;
        ModelTransform transform;
        bool selected{};
    };

    HWND combo(int command) const { return combos_[command - Density].field; }

    void createCombo(HINSTANCE instance, int command, const wchar_t* label, int labelWidth, int fieldWidth) {
        auto& control = combos_[command - Density];
        control.labelWidth = labelWidth;
        control.fieldWidth = fieldWidth;
        control.label = CreateWindowExW(0, L"STATIC", label, WS_VISIBLE | WS_CHILD,
                                       0, 0, 1, 1, window_, nullptr, instance, nullptr);
        control.field = CreateWindowExW(0, L"COMBOBOX", nullptr,
            WS_VISIBLE | WS_CHILD | WS_TABSTOP | CBS_DROPDOWNLIST | WS_VSCROLL,
            0, 0, 1, 220, window_, reinterpret_cast<HMENU>(INT_PTR(command)), instance, nullptr);
        if (!control.label || !control.field) throw std::runtime_error("Create viewer dropdown failed");
        SendMessageW(control.label, WM_SETFONT, reinterpret_cast<WPARAM>(font_), FALSE);
        SendMessageW(control.field, WM_SETFONT, reinterpret_cast<WPARAM>(font_), FALSE);
    }

    void addComboItem(int command, const std::wstring& text) {
        SendMessageW(combo(command), CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(text.c_str()));
    }

    bool comboOwnsKeyboard(HWND window) const {
        if (window == footerText_) return true;
        for (const auto& control : combos_)
            if (window == control.field || SendMessageW(control.field, CB_GETDROPPEDSTATE, 0, 0)) return true;
        return false;
    }

    void refreshCameraTargets() {
        SendMessageW(combo(CameraTarget), WM_SETREDRAW, FALSE, 0);
        SendMessageW(combo(CameraTarget), CB_RESETCONTENT, 0, 0);
        SendMessageW(combo(CameraTarget), CB_INITSTORAGE, opts_.invoker.count + 1,
                     LPARAM((opts_.invoker.count + 1) * 16 * sizeof(wchar_t)));
        addComboItem(CameraTarget, L"Detached");
        for (int i = 1; i <= opts_.invoker.count; ++i) addComboItem(CameraTarget, L"Invoker " + std::to_wstring(i));
        syncCameraTarget();
        SendMessageW(combo(CameraTarget), WM_SETREDRAW, TRUE, 0);
        InvalidateRect(combo(CameraTarget), nullptr, TRUE);
    }

    void syncCameraTarget() {
        SendMessageW(combo(CameraTarget), CB_SETCURSEL, controlling_ ? WPARAM(selected_ + 1) : 0, 0);
    }

    bool groundOnTerrain(Vec& position, InvokerGround& ground) const {
        return groundInvoker(position, world_->chunks, planet_.elevationRange(), ground, world_->terrainDag());
    }

    double snowTravelScale(std::size_t invoker) const {
        if (invoker>=invokerSnow_.size()) return 1;
        const double t=std::clamp((invokerSnow_[invoker].sink-.10)/.43,0.0,1.0);
        return 1-.28*t*t*(3-2*t);
    }

    void detachInvoker() {
        if (controlling_ && manualControl_) returning_[selected_] = true;
        controlling_ = false;
        manualControl_ = false;
    }

    void detachWolf(bool enterFreeAtWolf = false) {
        if (!controllingWolf_) return;
        if (enterFreeAtWolf) {
            const Camera current = camera();
            controllingWolf_ = false;
            if (wildlife_) wildlife_->setPlayerControl({});
            freeView_ = true;
            flight_.setSurfaceMode(opts_.render.freeCameraSurfaceMode);
            flight_.reset(current.eye, current.forward, current.up);
            flightSpeed_ = 12.0;
            constrainFreeCamera();
            return;
        }
        controllingWolf_ = false;
        if (wildlife_) wildlife_->setPlayerControl({});
    }

    bool attachToWolf(std::uint64_t wolfId) {
        if (!wildlife_ || wolfId == 0) return false;
        const auto wolf = wildlife_->findWolf(wolfId);
        if (!wolf) return false;
        trajectory_.active = false;
        trajectory_.paused = false;
        detachInvoker();
        freeView_ = false;
        surface_ = true;
        selectedWolf_ = wolf->id;
        controllingWolf_ = true;
        const Vec radial = unit(wolf->position);
        const auto basis = frameAt(radial);
        const Vec behind = unit(wolf->forward * -1.0 - radial * dot(wolf->forward * -1.0, radial), basis[0]);
        wolfCamBearing_ = std::atan2(dot(behind, basis[1]), dot(behind, basis[0]));
        wolfCamElevation_ = 0.24;
        wolfCamDistance_ = std::clamp(wolfCamDistance_, 2.2, 16.0);
        wildlife_->setPlayerControl({wolf->id, true, {}, 0.0, false, false});
        modelStatus_ = L"Controlling Wolf #" + std::to_wstring(wolf->id) +
            (wolf->isAlpha ? L" (Alpha)" : L"") +
            L" | WASD: move | Shift: gallop | Alt: walk | E: howl | G/Esc: detach";
        syncCameraTarget();
        repaintButtons();
        updateFooter();
        SetFocus(viewport_);
        return true;
    }

    void toggleWolfControl() {
        if (controllingWolf_) {
            const std::uint64_t id = selectedWolf_;
            detachWolf(true);
            modelStatus_ = L"Detached from Wolf #" + std::to_wstring(id) + L" | Press G to re-attach";
            repaintButtons();
            updateFooter();
            return;
        }
        if (!wildlife_) {
            modelStatus_ = L"Switch Terrain to Ecology to select and control wolves";
            updateFooter();
            return;
        }
        std::uint64_t targetId = selectedWolf_;
        if (targetId == 0 || !wildlife_->findWolf(targetId)) {
            if (const auto nearest = wildlife_->nearestWolf(camera().eye, 260.0)) targetId = *nearest;
        }
        if (targetId != 0 && attachToWolf(targetId)) return;
        modelStatus_ = L"No wolf nearby to attach (move to Grassland/Forest or press Ctrl+1/2/6)";
        updateFooter();
    }

    void selectCameraTarget(std::size_t item) {
        detachWolf(false);
        if (item == 0) {
            if (controlling_) {
                detachInvoker();
                surface_ = false;
            }
        } else if (item <= invokers_.size()) {
            detachInvoker();
            selected_ = item - 1;
            manualControl_ = false;
            controlling_ = true;
            freeView_ = false;
            surface_ = true;
        }
        syncCameraTarget();
    }

    void setInvokerCount(int count) {
        if (count < 1 || count > maxInvokerCount) throw std::invalid_argument("Invoker count must be from 1 to 10000");
        const auto previous = invokers_.size();
        if (count == int(previous)) return;
        if (selected_ >= std::size_t(count)) {
            if (controlling_) selectCameraTarget(0);
            selected_ = std::size_t(count - 1);
        }
        opts_.invoker.count = count;
        invokers_.resize(std::size_t(count));
        returning_.resize(std::size_t(count), 0);
        invokerRoutes_.resize(std::size_t(count));
        invokerLodSources_.resize(std::size_t(count));
        invokerGround_.resize(std::size_t(count));
        for (std::size_t i = previous; i < invokers_.size(); ++i) {
            const Vec direction = spawnDirection(i);
            invokers_[i] = direction * planetRadius;
            invokerLodSources_[i] = planet_.surface(direction);
            invokerGround_[i] = {};
            invokerRoutes_[i].reset(invokers_[i], int(i));
            returning_[i] = false;
            if (world_) groundOnTerrain(invokers_[i], invokerGround_[i]);
        }
        refreshCameraTargets();
    }

    void applyInvokerSettings(const InvokerSettings& settings) {
        if (!validInvokerSettings(settings)) throw std::invalid_argument("Invalid Invoker settings");
        const auto previous = opts_.invoker;
        setInvokerCount(settings.count);
        if (settings.mode != previous.mode || settings.patrolRadius != previous.patrolRadius) {
            manualControl_ = false; // Applying a new autonomous route resumes camera-follow cruise.
            for (std::size_t i = 0; i < invokers_.size(); ++i) {
                const Vec heading = invokerRoutes_[i].heading(previous);
                invokerRoutes_[i].reset(invokers_[i], int(i), heading);
                returning_[i] = false;
            }
        }
        opts_.invoker = settings;
        updateFooter();
    }

    Vec spawnDirection(std::size_t index) const {
        if (opts_.snowCapture && index==0) return planet_.ecologySite(Biome::Snow);
        return opts_.terrain == TerrainPreset::Ecology ? planet_.invokerDirection(int(index), 0)
                                                      : initialInvokerDirection(index, opts_.seed);
    }

    void rebuild() {
        world_.reset();
        cameraTerrain_={};++cameraTerrainRevision_;
        if (selectedEcology_ || selectedWolf_) modelStatus_.clear();
        selectedEcology_ = 0;
        selectedWolf_ = 0;
        controllingWolf_ = false;
        prevInvokerPos_.clear();
        invokerSnow_.clear();
        snowTrail_.reset();
        snowScenery_.reset();
        if (opts_.terrain==TerrainPreset::Ecology) {
            snowTrail_.emplace(planet_);
            snowScenery_=snowTrailScenery(planet_,*snowTrail_);
        }
        snowTracks_.reset();
        invokerWakePos_.clear();
        grassInteractors_.clear();
        ecology_.reset();
        wildlife_.reset();
        birds_.reset();
        renderer_->setEcology(nullptr);
        renderer_->setGrassInteractors({});
        if (opts_.terrain == TerrainPreset::Ecology && opts_.ecologyObjects) {
            ecology_ = std::make_unique<EcologyStream>(planet_, opts_.seed);
            wildlife_ = std::make_unique<WildlifeManager>(planet_, opts_.seed);
            birds_ = std::make_unique<BirdFlockManager>(planet_, opts_.seed);
            renderer_->setSkinnedMeshes(wildlife_->gpuLodMeshes(), 0);
            renderer_->setSkinnedMeshes(birds_->gpuLodMeshes(), BirdFlockManager::kSkinnedSpeciesId);
        } else {
            renderer_->setSkinnedInstances({}, {});
        }
        clipmapPositions_.clear();
        clipmapForecast_ = {};
        preparedTerrain_.clear();
        terrainPages_.clear();
        residentTerrainPages_.clear();
        nextTerrainUpload_ = 0;
        simulationTime_ = 0;
        shapes_.clear();
        controlling_ = manualControl_ = false;
        cameraGround_ = {};
        returning_.assign(std::size_t(opts_.invoker.count), 0);
        invokerRoutes_.assign(std::size_t(opts_.invoker.count), InvokerRoute{});
        invokers_.resize(std::size_t(opts_.invoker.count));
        invokerLodSources_.resize(invokers_.size());
        invokerGround_.assign(invokers_.size(), InvokerGround{});
        movingInvokerCount_ = 0;
        for (std::size_t i = 0; i < invokers_.size(); ++i) {
            const Vec direction = spawnDirection(i);
            invokers_[i] = direction * planetRadius;
            invokerLodSources_[i] = planet_.surface(direction);
            invokerRoutes_[i].reset(invokers_[i], int(i));
        }
        refreshCameraTargets();
        world_ = std::make_unique<World>(planet_, methods[method_], opts_.morton, opts_.voxelDensity,
            [this](const Chunks& live, const Chunks& staged, const std::vector<Key>& removed) {
                prepareTerrainPages(live, staged, removed);
            }, opts_.dagEncoding, opts_.sdfThreads, opts_.ecologyObjects);
        world_->setClipmapEnabled(opts_.clipmap);
        world_->setLod0Cells(lod0Cells_);
        world_->setProgressiveStreaming(true);
        if (!modelInstances_.empty()) world_->setModelInstances(modelInstances_);
        if (opts_.alpineNativeCapture) {
            const auto [view,ground]=alpineView(0);
            moveEcologyView(view,ground);
        }
        if (opts_.liveSnowCapture) {
            if (opts_.snowCaptureDirection) {
                const Vec up=*opts_.snowCaptureDirection;
                auto view=camera();
                const Vec ground=planet_.surface(up);
                const auto axes=frameAt(up);
                view.eye=ground+up*3.3;
                view.forward=axes[0];
                view.right=unit(cross(view.forward,up));
                view.up=up;
                moveEcologyView(view,ground);
                attachGroundInvoker(view.forward);
            } else {
                moveEcologyView(ecologyView(Biome::Snow),snowTrail_->origin);
                attachGroundInvoker(snowTrail_->forward);
            }
        }
        updateTerrain(true);
        for (int i = 0; i < opts_.invoker.count; ++i) spawn(i);
        updateFooter();
        repaintButtons();
    }

    void spawn(int index) {
        if (shapes_.size() > 347) return;
        const Vec point = invokers_.at(std::size_t(index));
        const auto basis = frameAt(unit(point));
        constexpr Vec palette[] = {{0.98, 0.61, 0.27}, {0.33, 0.84, 0.95}, {0.77, 0.68, 0.99}};
        for (int i = 0; i < 9; ++i) {
            const double angle = i * 2.3999632;
            const double distance = 3 * std::sqrt(double(i));
            const Vec up = unit(point + (basis[0] * std::cos(angle) + basis[1] * std::sin(angle)) * distance);
            Shape shape = sampleShape(i % 3 + 1, up);
            const auto id = world_->physics.addBody(shape, planet_.surface(up) + up * (2.5 + 0.35 * i), up * -1.5);
            shapes_.push_back({id, shape, color(palette[i % 3], 254)});
        }
    }

    void tick(double* physicsMs = nullptr) {
        const auto physicsStart = physicsMs ? Clock::now() : Clock::time_point{};
        world_->physics.step(dt, true);
        if (physicsMs) *physicsMs += milliseconds(physicsStart);
        simulationTime_ += dt;
        movingInvokerCount_ = 0;
        for (std::size_t i = 0; i < invokers_.size(); ++i) {
            if (controlling_ && manualControl_ && i == selected_) continue;
            auto nextRoute = invokerRoutes_[i];
            if (!returning_[i]) nextRoute.advance(dt, opts_.invoker);
            const Vec route = planet_.surface(nextRoute.direction(opts_.invoker));
            const double speed = (returning_[i] ? opts_.invoker.returnSpeed : opts_.invoker.cruiseSpeed)*snowTravelScale(i);
            if (speed <= 0) continue;
            // Navigation uses the analytical surface, independently of render
            // residency. Missing LOD0 must not silently reduce the stress load.
            const auto step = advanceInvokerOnSurface(planet_, invokerLodSources_[i], route, speed * dt);
            movingInvokerCount_ += length(step.position - invokerLodSources_[i]) > 1e-9;
            invokerRoutes_[i] = nextRoute;
            invokers_[i] = step.position;
            invokerLodSources_[i] = step.position;
            groundOnTerrain(invokers_[i], invokerGround_[i]);
            if (step.arrived) returning_[i] = false;
        }
    }

    void moveControlled(double elapsed) {
        // Poll current state so held keys move smoothly and focus changes cannot
        // leave a movement key stuck.
        if (controllingWolf_ && wildlife_) {
            const auto wolf = wildlife_->findWolf(selectedWolf_);
            if (!wolf) {
                detachWolf(true);
                updateFooter();
                return;
            }
            if (GetForegroundWindow() != window_ || GetFocus() != viewport_) {
                wildlife_->setPlayerControl({selectedWolf_, true, {}, 0.0, false, false});
                return;
            }
            auto down = [](int keyCode) { return (GetAsyncKeyState(keyCode) & 0x8000) != 0; };
            const double ahead = double(down('W')) - double(down('S'));
            const double sideways = double(down('D')) - double(down('A'));
            const bool sprint = down(VK_SHIFT) || down(VK_LSHIFT) || down(VK_RSHIFT);
            const bool walk = down(VK_MENU) || down(VK_LMENU) || down(VK_RMENU);
            const bool wantHowl = down('E');
            const Vec up = unit(wolf->position);
            const Camera view = camera();
            const Vec camFwd = unit(view.forward - up * dot(view.forward, up), wolf->forward);
            const Vec camRight = unit(cross(camFwd, up));
            Vec moveDir = camFwd * ahead + camRight * sideways;
            double speed = 0.0;
            if (length(moveDir) > 1e-4) {
                moveDir = unit(moveDir);
                speed = sprint ? 7.2 : (walk ? 1.65 : 3.4);
            }
            wildlife_->setPlayerControl({selectedWolf_, true, moveDir, speed, wantHowl && speed < 0.05, sprint && speed > 0.05});
            return;
        }
        if ((!freeView_ && !controlling_) || GetForegroundWindow() != window_ || GetFocus() != viewport_) return;
        auto down = [](int keyCode) { return (GetAsyncKeyState(keyCode) & 0x8000) != 0; };
        const double ahead = double(down('W')) - double(down('S'));
        const double sideways = double(down('D')) - double(down('A'));
        if (controlling_) {
            moveInvoker(ahead, sideways, elapsed, down(VK_SHIFT));
        } else {
            const double vertical = double(down('E')) - double(down('Q'));
            const Vec before=flight_.position();
            flight_.move(ahead, sideways, vertical, elapsed, flightSpeed_ * (down(VK_SHIFT) ? 5 : 1));
            resolveFreeCameraMovement(before);
        }
    }

    void moveInvoker(double ahead, double sideways, double elapsed, bool faster) {
        if ((!ahead && !sideways) || elapsed <= 0) return;
        manualControl_ = true;
        returning_[selected_] = false;
        Vec& position = invokers_[selected_];
        const Vec up = unit(position), view = camera().forward;
        const Vec forward = unit(view - up * dot(view, up), frameAt(up)[0]);
        const Vec right = cross(forward, up);
        const Vec direction = unit(forward * ahead + right * sideways);
        const double distance=opts_.invoker.controlSpeed*elapsed*(faster ? 3 : 1)*snowTravelScale(selected_);
        const Vec desired=moveOnPlanet(planet_,position,direction,distance);
        double travel=distance;
        if (snowScenery_ && length(position-snowTrail_->origin)<185) {
            const double fraction=snowScenery_->hitFraction(position+up*.48,desired+up*.48);
            if (fraction<1) travel=std::max(0.0,distance*fraction-.24);
        }
        position=travel==distance ? desired : moveOnPlanet(planet_,position,direction,travel);
        invokerLodSources_[selected_] = position;
        groundOnTerrain(position, invokerGround_[selected_]);
    }

    void trackClipmapMotion(Vec cameraEye, double elapsed) {
        const std::size_t count = invokers_.size() + 1;
        clipmapForecast_.primary = controlling_ ? selected_ : count - 1;
        const auto positionAt = [&](std::size_t i) { return i < invokers_.size() ? invokerLodSources_[i] : cameraEye; };
        if (clipmapPositions_.size() != count || elapsed <= 0) {
            clipmapPositions_.resize(count);
            for (std::size_t i = 0; i < count; ++i) clipmapPositions_[i] = positionAt(i);
            clipmapForecast_.displacement.assign(count, {});
            return;
        }
        const double blend = std::min(1.0, elapsed / 0.10);
        const double lookAhead = std::clamp(0.70 + streamMs_ * 0.0015, 0.70, 30.0);
        const double jump = lodSideLength(world_->lod0Cells(), voxelDensityShift(world_->voxelDensity()));
        for (std::size_t i = 0; i < count; ++i) {
            const Vec current = positionAt(i), delta = current - clipmapPositions_[i];
            clipmapPositions_[i] = current;
            auto& forecast = clipmapForecast_.displacement[i];
            forecast = length(delta) > jump ? Vec{} : forecast * (1 - blend) + delta * (lookAhead * blend / elapsed);
        }
    }

    ClipmapForecast terrainForecast() const {
        auto forecast = clipmapForecast_;
        // All configured Invokers always request the full LOD hierarchy.
        // Attaching a camera changes the view, never source admission/quality.
        forecast.minimumLod.assign(invokers_.size() + 1, 0);
        const auto view = camera();
        RECT client{};
        if (opts_.terrain==TerrainPreset::Ecology && GetClientRect(viewport_,&client) && client.right>0 && client.bottom>0) {
            const double tangent=1/Camera::projectionScale;
            const double height=opts_.alpineNativeCapture ? opts_.flightExport.height : client.bottom;
            const double width=opts_.alpineNativeCapture ? opts_.flightExport.width : client.right;
            forecast.renderCamera=RenderCameraHint{view.eye,view.forward,view.right,view.up,
                tangent*width/height,tangent,.5*height/tangent};
        }
        return forecast;
    }

    bool requestTerrainUpdate(Vec eye) {
        if (world_->updatePending()) return false;
        terrainBakeCamera_ = camera();
        return world_->requestUpdate(invokerLodSources_, true, eye, true, terrainForecast());
    }

    void updateTerrain(bool force) {
        fullTerrainBuild_ = force;
        for (std::size_t i = 0; i < invokers_.size(); ++i)
            invokerLodSources_[i] = planet_.surface(unit(invokers_[i]));
        terrainBakeCamera_ = camera();
        const auto stats = world_->update(invokerLodSources_, true, camera().eye, terrainForecast());
        fullTerrainBuild_ = false;
        finishTerrainUpdate(stats, force);
    }

    void finishTerrainUpdate(const WorldStats& stats, bool force) {
        if (force) {
            renderer_->clearTerrain();
            modelRenderPages_.clear();
            snowSceneryResident_=false;
        }
        stagePreparedTerrain(true);
        applyTerrain(stats, force);
    }

    void prepareTerrainPages(const Chunks& live, const Chunks& staged, const std::vector<Key>& removed) {
        std::map<Key, TerrainPage> dirty;
        const auto edit = [&](Key key) -> TerrainPage& {
            const auto page=renderPage(key);
            const auto found = terrainPages_.find(page);
            if (found != terrainPages_.end()) return dirty.try_emplace(page, found->second).first->second;
            return dirty[page];
        };
        if (fullTerrainBuild_) dirty = terrainPages_;
        for (const auto key : removed) if (!live.at(key)->meshEmpty()) edit(key).chunks.erase(key);
        for (const auto& [key, chunk] : staged) if (!chunk->meshEmpty()) edit(key).chunks.insert(key);
        preparedTerrain_.clear();
        preparedTerrain_.reserve(dirty.size());
        for (auto& [key, page] : dirty) preparedTerrain_.push_back({key, std::move(page), {}, {}});
        if (preparedTerrain_.empty()) return;
        tbb::task_arena arena(6);
        arena.execute([&] {
            tbb::parallel_for(std::size_t{0}, preparedTerrain_.size(), [&](std::size_t index) {
                auto& prepared = preparedTerrain_[index];
                describeTerrainPage(prepared, live, staged);
                prepared.resident = needsTerrainPage(prepared.page, terrainBakeCamera_);
                if (prepared.resident) bakeTerrainPage(prepared, live, staged);
            });
        });
    }

    Key renderPage(Key chunk) const {
        const bool trackSnow=opts_.terrain==TerrainPreset::Ecology && snowSupportsLod(chunk) &&
                             planet_.mayHaveSnow(bounds(chunk));
        return terrainPage(chunk,trackSnow);
    }

    bool needsTerrainPage(const TerrainPage& page, const Camera& view) const {
        if (!page.triangles) return false;
        const double innerRadius = planetRadius + planet_.elevationRange().lower;
        if (!occludedByPlanet(page.bounds, view.eye, innerRadius)) return true;
        // Keep all nearby potential shadow casters, including those just over
        // the horizon. Neither frustum direction nor attach controls CPU LOD.
        const double radius = length((page.bounds.hi - page.bounds.lo) * 0.5);
        return view.settings.shadowsEnabled && length(page.bounds.center() - view.eye) - radius <
            view.settings.shadowDistanceKm * 1000 + 2 * (planet_.elevationRange().upper - planet_.elevationRange().lower);
    }

    void describeTerrainPage(PreparedTerrainPage& prepared, const Chunks& live, const Chunks& staged) const {
        const double infinity = std::numeric_limits<double>::infinity();
        prepared.bounds = {splat(infinity), splat(-infinity)};
        prepared.page.triangles = 0;
        for (Key key : prepared.page.chunks) {
            const auto candidate = staged.find(key);
            const auto& chunk = *(candidate != staged.end() ? candidate->second : live.at(key));
            prepared.page.triangles += chunk.triangleCount();
#if VOXEL_PROFILING
            if (chunk.lod>=0 && chunk.lod<lodCount)
                prepared.lodTriangles[chunk.lod]+=std::uint32_t(chunk.triangleCount());
#endif
            if (chunk.meshEmpty()) continue;
            const auto box = chunk.box.expanded(splat(2 * chunk.spacing));
            prepared.bounds.lo = min(prepared.bounds.lo, box.lo);
            prepared.bounds.hi = max(prepared.bounds.hi, box.hi);
        }
        prepared.page.bounds = prepared.bounds;
    }

    void drawTerrain(const Camera& view, const std::vector<Vertex>& objects,
                     const std::filesystem::path& capture = {}, bool inspectPipeline = false) {
        Camera scene=view;
        if (view.terrain==TerrainPreset::Ecology) scene.snowTracks=&snowTracks_;
        if (controlling_ && selected_<invokers_.size()) scene.snowFocus=invokers_[selected_];
        if (controllingWolf_ && wildlife_) {
            if (const auto wolf=wildlife_->findWolf(selectedWolf_)) scene.snowFocus=wolf->position;
        }
        if (snowTrail_) {
            const double distance=length(view.eye-snowTrail_->origin);
            if (distance<90.0) {
                double t=std::clamp((distance-45)/45,0.0,1.0);
                t=t*t*(3-2*t);
                const double nearShadow=24+(scene.settings.shadowNearDistanceM-24)*t;
                scene.settings.shadowNearDistanceM=std::min(scene.settings.shadowNearDistanceM,nearShadow);
                scene.settings.materialNormalStrength*=.68+.32*t;
                scene.skyLightWeight=.43*(1-t)+(scene.settings.skyLightEnabled ? view.skyLightWeight*t : 0);
                scene.settings.skyLightEnabled=true;
            }
            if (!snowSceneryResident_ && distance<185) {
                renderer_->setResidentModel(SnowTrailScenery::id,snowScenery_->bounds,snowScenery_->vertices);
                snowSceneryResident_=true;
            } else if (snowSceneryResident_ && distance>250) {
                renderer_->setResidentModel(SnowTrailScenery::id,{},{});
                snowSceneryResident_=false;
            }
        }
        if (view.terrain==TerrainPreset::Ecology &&
            std::abs(length(view.eye)-planetRadius)<24000) {
            if (const auto* region=planet_.alpineRegionNear(unit(view.eye),119000))
                scene.alpineRegion=AlpineAtmosphereRegion{region->up,region->across,region->along,region->phase,
                                                         region->span,region->floor,region->bend};
        }
#if VOXEL_PROFILING
        PERF_STAMP(cpu[perf::Ecology].start);
        const auto ecoStart = Clock::now();
#endif
        if (ecology_) {
            std::optional<Vec> cameraSurface;
            const auto bounds=planet_.elevationRange();
            const double height=length(view.eye)-planetRadius;
            if (height>bounds.lower-30 && height<bounds.upper+480 && planet_.sdf(view.eye)<480)
                cameraSurface = view.eye;
            if (const auto next = ecology_->update(invokerLodSources_, cameraSurface))
                renderer_->setEcology(next.get());
            if (selectedEcology_) if (const auto* snapshot = ecology_->snapshot()) {
                const auto object = std::find_if(snapshot->objects.begin(), snapshot->objects.end(),
                    [&](EcologyObject o) { return o.id == selectedEcology_; });
                if (object != snapshot->objects.end()) scene.selectedEcologyIndex = object->index;
                else {
                    selectedEcology_ = 0;
                    modelStatus_.clear();
                }
            }
        }
#if VOXEL_PROFILING
        PERF_STAMP(cpu[perf::Ecology].end);
        lastEcologyStreamMs_ = milliseconds(ecoStart);
#endif
        // World workers only read terrainPages_/chunks. Residency changes the
        // renderer and this separate set, so camera teleport works even while
        // the next CPU generation is still building.
        if (renderer_->usingTerrainPages()) for (const auto& [key, page] : terrainPages_) {
            const bool needed = needsTerrainPage(page, view);
            const bool resident = residentTerrainPages_.count(key) != 0;
            if (needed == resident) continue;
            if (needed) {
                PreparedTerrainPage prepared{key, page, page.bounds, {}, true};
                bakeTerrainPage(prepared, world_->chunks, {});
                renderer_->setResidentTerrainPage(key,prepared.bounds,prepared.vertices,snowTerrainPage(prepared));
#if VOXEL_PROFILING
                renderer_->setTerrainPerfLods(key,prepared.lodTriangles,false);
#endif
                residentTerrainPages_.insert(key);
            } else {
                renderer_->setResidentTerrainPage(key, {}, {});
                residentTerrainPages_.erase(key);
            }
        }
        if (!modelInstances_.empty() || !modelRenderPages_.empty()) refreshModelRenderPages(view);
        if (navPreview_.empty()) {
            renderer_->draw(scene, objects, capture, inspectPipeline);
            return;
        }
        modelDrawObjects_ = objects;
        for (const auto point : navPreview_) {
            const auto up = unit(point);
            appendBox(modelDrawObjects_, {ShapeKind::Box, {0.1, 0.1, 0.08}, frameAt(up)},
                      point + up * 0.16, color({0.1, 0.95, 0.65}, 254));
        }
        renderer_->draw(scene, modelDrawObjects_, capture, inspectPipeline);
    }

    void refreshModelRenderPages(const Camera& view) {
        const auto samePose = [](const ModelTransform& a, const ModelTransform& b) {
            if (a.scale != b.scale || length(a.position - b.position) != 0) return false;
            for (int i = 0; i < 3; ++i) if (length(a.axes[i] - b.axes[i]) != 0) return false;
            return true;
        };
        std::set<InstanceId> resident;
        if (const auto* models = world_->models()) for (const auto& model : models->instances()) {
            if (model.instance.ecology) break; // Imported models precede the procedural entries.
            if (!model.voxels) continue;
            const auto delta = model.bounds.center() - view.eye;
            const double radius = length(model.bounds.hi - model.bounds.lo) / 2;
            if (length(delta) > 2000 + radius) continue;
            const auto id = model.instance.id;
            const auto& pose = model.instance.transform;
            const bool selected = id == selectedModel_;
            resident.insert(id);
            auto& page = modelRenderPages_[id];
            if (page.voxels.lock() == model.voxels && page.selected == selected && samePose(page.transform, pose)) continue;
            std::vector<GpuVertex> vertices;
            std::size_t triangles = 0;
            for (const auto& brick : model.voxels->bricks) triangles += brick.triangleCount();
            vertices.reserve(triangles * 3);
            const auto material = color(selected ? Vec{1, 0.63, 0.18} : Vec{0.56, 0.69, 0.75}, 254);
            for (const auto& brick : model.voxels->bricks) for (const auto triangle : brick.triangles()) {
                const auto [a,b,c] = triangle.vertices;
                const auto normal = pose.direction(unit(cross(b - a, c - a)));
                for (const auto local : triangle.vertices) vertices.push_back(packVertex(vertex(pose.point(local), normal, material)));
            }
            renderer_->setResidentModel(id, model.bounds, vertices);
            page = {model.voxels, pose, selected};
        }
        for (auto page = modelRenderPages_.begin(); page != modelRenderPages_.end();) {
            if (!resident.count(page->first)) {
                renderer_->setResidentModel(page->first, {}, {});
                page = modelRenderPages_.erase(page);
            } else ++page;
        }
    }

    void bakeTerrainPage(PreparedTerrainPage& prepared, const Chunks& live, const Chunks& staged) const {
        const auto chunkAt = [&](Key key) -> const Chunk& {
            const auto candidate = staged.find(key);
            return *(candidate != staged.end() ? candidate->second : live.at(key));
        };
        auto& page = prepared.page;
        page.triangles = 0;
        for (const auto key : page.chunks) page.triangles += chunkAt(key).triangleCount();
        if (!page.triangles) return;
        const double infinity = std::numeric_limits<double>::infinity();
        prepared.bounds = {splat(infinity), splat(-infinity)};
        prepared.vertices.reserve(page.triangles * 3);
        const bool classic = planet_.preset() == TerrainPreset::Classic;
        const bool ecology = planet_.preset() == TerrainPreset::Ecology;
        const double geologyHalfRange = planet_.preset() == TerrainPreset::Mars ? 4700 : 4500;
        struct CachedVertex { const Chunk* chunk{}; Vec position; GpuVertex vertex; };
        std::array<CachedVertex, 256> cache{};
        std::vector<GpuVertex> indexedVertices;
        for (const auto key : page.chunks) {
            const Chunk& chunk = chunkAt(key);
            const double t = std::clamp((chunk.spacing - 400.0) / 1200.0, 0.0, 1.0);
            const double reliefDetail = 1 - t * t * (3 - 2 * t);
            const auto bakeVertex = [&](Vec point) {
                prepared.bounds.lo = min(prepared.bounds.lo, point);
                prepared.bounds.hi = max(prepared.bounds.hi, point);
                const Vec up = unit(point);
                Vec normal = up;
                double elevation = 0, craterMaterial = 0;
                if (reliefDetail > 0 || !classic) {
                    const auto sample = planet_.sampleSurface(up, chunk.spacing, reliefDetail > 0);
                    if (reliefDetail > 0) normal = unit(up + (sample.normal - up) * reliefDetail, up);
                    elevation = classic ? sample.elevation * reliefDetail : sample.elevation;
                    craterMaterial = sample.craterMaterial;
                }
                if (ecology) {
                    const auto weather = planet_.climate(up, elevation);
                    return packVertex(vertex(point, normal,
                        color({(weather.temperature + 25) / 55, weather.moisture, weather.rock}, chunk.lod)));
                }
                const double height = std::clamp(classic ? (elevation + 660) / 850 :
                    (elevation + geologyHalfRange) / (2 * geologyHalfRange), 0.0, 1.0);
                const double rock = std::clamp(2.4 * (1 - dot(normal, up)), 0.0, 1.0);
                return packVertex(vertex(point, normal, color({height, rock, craterMaterial}, chunk.lod)));
            };
            if (const auto& mesh = chunk.indexedMesh) {
                // CPU meshes have already deduplicated exact vertices. Bake
                // geology and normals once before expanding the upload stream.
                indexedVertices.clear();
                indexedVertices.reserve(mesh->vertexCount());
                for (std::size_t i = 0; i < mesh->vertexCount(); ++i)
                    indexedVertices.push_back(bakeVertex(mesh->vertexAt(i, chunk.box.lo, chunk.spacing)));
                for (std::size_t i = 0; i < mesh->triangleCount(); ++i) for (auto index : mesh->triangleIndices(i))
                    prepared.vertices.push_back(indexedVertices[index]);
                continue;
            }
            for (const auto& triangle : chunk.triangles()) for (const Vec point : triangle.vertices) {
                std::uint64_t bits[3];
                static_assert(sizeof(point) == sizeof(bits));
                std::memcpy(bits, &point, sizeof(bits));
                const auto hash = bits[0] * 0x9e3779b97f4a7c15ULL ^ bits[1] * 0xbf58476d1ce4e5b9ULL ^
                                  bits[2] * 0x94d049bb133111ebULL;
                auto& cached = cache[(hash ^ (hash >> 32)) & (cache.size() - 1)];
                if (cached.chunk == &chunk && cached.position.x == point.x && cached.position.y == point.y &&
                    cached.position.z == point.z) {
                    prepared.vertices.push_back(cached.vertex);
                    continue;
                }
                cached = {&chunk, point, bakeVertex(point)};
                prepared.vertices.push_back(cached.vertex);
            }
        }
    }

    bool snowTerrainPage(const PreparedTerrainPage& page) const {
        return opts_.terrain==TerrainPreset::Ecology && page.key.level<=(page.key.densityShift<=-2 ? 1 : 2);
    }

    bool stagePreparedTerrain(bool immediate) {
        constexpr std::size_t uploadBytesPerFrame = 8 * 1024 * 1024;
        const auto start = Clock::now();
        std::size_t bytes = 0, pages = 0;
        while (nextTerrainUpload_ < preparedTerrain_.size()) {
            auto& prepared = preparedTerrain_[nextTerrainUpload_];
            // Pages behind the horizon have no vertex copy. Removals are
            // handled at publication instead of consuming the copy budget.
            if (prepared.vertices.empty()) {
                ++nextTerrainUpload_;
                continue;
            }
            const auto size = prepared.vertices.size() * sizeof(GpuVertex);
            if (!immediate && pages && (bytes + size > uploadBytesPerFrame || pages >= 64 || milliseconds(start) >= 1.5))
                return false;
            renderer_->stageTerrainPage(prepared.key,prepared.bounds,prepared.vertices,snowTerrainPage(prepared));
#if VOXEL_PROFILING
            renderer_->setTerrainPerfLods(prepared.key,prepared.lodTriangles,true);
#endif
            std::vector<GpuVertex>().swap(prepared.vertices);
            bytes += size;
            ++pages;
            ++nextTerrainUpload_;
        }
        return immediate || (renderer_->terrainUploadsReady() && !renderer_->terrainTransitionActive());
    }

    void applyTerrain(const WorldStats& stats, bool force) {
        ++cameraTerrainRevision_;
        std::vector<Key> removals;
        for (const auto& prepared : preparedTerrain_) if (!prepared.resident && residentTerrainPages_.count(prepared.key))
            removals.push_back(prepared.key);
        const auto view=camera();
        const bool smooth=!force && planet_.preset()==TerrainPreset::Ecology &&
                          length(view.eye)<planetRadius+26000 && planet_.alpineRegionNear(unit(view.eye),95000);
        renderer_->publishTerrainPages(removals,smooth);
        if (force) {
            terrainPages_.clear();
            residentTerrainPages_.clear();
            triangles_ = 0;
        }
        for (auto& prepared : preparedTerrain_) {
            if (prepared.resident) residentTerrainPages_.insert(prepared.key);
            else residentTerrainPages_.erase(prepared.key);
            const auto prior = terrainPages_.find(prepared.key);
            if (prior != terrainPages_.end()) {
                triangles_ -= prior->second.triangles;
                terrainPages_.erase(prior);
            }
            triangles_ += prepared.page.triangles;
            if (!prepared.page.chunks.empty()) terrainPages_.emplace(prepared.key, std::move(prepared.page));
        }
        preparedTerrain_.clear();
        nextTerrainUpload_ = 0;
        if (force || stats.windowVisits != 0 || stats.build.built != 0 || stats.build.removed != 0) {
            streamMs_ = stats.updateMs;
            streamBuilt_ = stats.build.built;
        }
#if VOXEL_PROFILING
        if (stats.sdfWorkerPeak) lastSdfWorkerPeak_ = stats.sdfWorkerPeak;
#endif
        for (std::size_t i = 0; i < invokers_.size(); ++i) {
            groundOnTerrain(invokers_[i], invokerGround_[i]);
        }
        constrainFreeCamera();
        if (showRanges_ && (force || stats.windowsChanged)) refreshRanges();
    }

    void refreshRanges() {
        std::vector<Vertex> lines;
        if (showRanges_) {
            const double intensity = world_->clipmapEnabled() ? 1.0 : 0.22;
            const auto appendBox = [&](Box box, int lod) {
                const auto tint = color(lodColor(lod) * intensity, 255);
                for (int i = 0; i < 8; ++i) for (int axis = 0; axis < 3; ++axis) {
                    if (i & (1 << axis)) continue;
                    const Vec a{(i & 1) ? box.hi.x : box.lo.x, (i & 2) ? box.hi.y : box.lo.y,
                                (i & 4) ? box.hi.z : box.lo.z};
                    Vec b = a;
                    b[axis] = box.hi[axis];
                    lines.push_back(vertex(a, {0, 0, 1}, tint));
                    lines.push_back(vertex(b, {0, 0, 1}, tint));
                }
            };
            if (world_->clipmapEnabled()) {
                for (const auto& w : world_->clipmapWindows()) appendBox(w.box, w.lod);
            } else {
                const auto counts = world_->lodCounts();
                if (counts[rangeDebugLod_] == 0) {
                    const auto first = std::find_if(counts.begin(), counts.end(), [](int count) { return count > 0; });
                    rangeDebugLod_ = first == counts.end() ? 0 : int(first - counts.begin());
                }
                for (const auto& [key, chunk] : world_->chunks)
                    if (chunk->lod == rangeDebugLod_) appendBox(chunk->box, chunk->lod);
            }
        }
        renderer_->setClipmapLines(lines);
    }

    void buildObjects(double wildlifeDt = 0.0) {
        objects_.clear();
        if (opts_.terrain==TerrainPreset::Ecology && (!paused_ || controlling_ || controllingWolf_))
            snowTracks_.expire(snowTracks_.time()+std::clamp(wildlifeDt,0.0,.05));
#if VOXEL_PROFILING
        lastWildlifeMs_ = 0.0;
        lastBirdsMs_ = 0.0;
#endif
        if (surface_ || freeView_) {
            const Vec focus = freeView_ ? flight_.position() : invokers_[selected_];
            for (const auto& body : shapes_) {
                const auto pose = world_->physics.bodyPose(body.index);
                if (!freeView_ && length(pose.position - focus) > (controlling_ ? followDistance_ : surfaceDistance_) * 2.7) continue;
                Shape shape = body.shape;
                shape.axes = pose.axes;
                const auto first = objects_.size();
                if (shape.kind == ShapeKind::Box) appendBox(objects_, shape, pose.position, body.material);
                else appendRound(objects_, shape, pose.position, body.material);
                for (auto i = first; i < objects_.size(); ++i) objects_[i].motionId = body.index + 1;
            }
            std::vector<Vec> spawnSources = invokers_;
            if (freeView_) spawnSources.push_back(flight_.position());
            Vec snowFocus=focus;
            if (controllingWolf_ && wildlife_) {
                if (const auto w = wildlife_->findWolf(selectedWolf_)) {
                    spawnSources.push_back(w->position);
                    snowFocus=w->position;
                }
            }
            skinnedInstances_.clear();
            skinnedBones_.clear();
            if (wildlife_) {
#if VOXEL_PROFILING
                PERF_STAMP(cpu[perf::Wildlife].start);
                const auto wStart = Clock::now();
#endif
                // GPU Hardware Skinning (species 0 = Wolf): CPU computes only compact bone palettes!
                const double wStep = (paused_ && !controllingWolf_) ? 0.0 : wildlifeDt;
                wildlifeStats_ = wildlife_->updateGpu(spawnSources, invokers_, wStep,
                                                      skinnedInstances_, skinnedBones_,
                                                      &snowTracks_,snowFocus);
#if VOXEL_PROFILING
                PERF_STAMP(cpu[perf::Wildlife].end);
                lastWildlifeMs_ = milliseconds(wStart);
#endif
                if (selectedWolf_ && !wildlife_->findWolf(selectedWolf_)) {
                    selectedWolf_ = 0;
                    if (controllingWolf_) detachWolf(true);
                }
            } else {
                wildlifeStats_ = {};
            }
            if (birds_) {
#if VOXEL_PROFILING
                PERF_STAMP(cpu[perf::Birds].start);
                const auto bStart = Clock::now();
#endif
                // GPU Hardware Skinning (species 1 = 3-LOD feathered raptor): appends directly into shared skinned buffers!
                const Vec camEye = freeView_ ? flight_.position() : camera().eye;
                birdStats_ = birds_->updateGpu(spawnSources, camEye, paused_ ? 0.0 : wildlifeDt,
                                               skinnedInstances_, skinnedBones_);
#if VOXEL_PROFILING
                PERF_STAMP(cpu[perf::Birds].end);
                lastBirdsMs_ = milliseconds(bStart);
#endif
            } else {
                birdStats_ = {};
            }
            renderer_->setSkinnedInstances(skinnedInstances_, skinnedBones_);
        } else {
            wildlifeStats_ = {};
            birdStats_ = {};
            renderer_->setSkinnedInstances({}, {});
        }
        // Gather dynamic grass interactors (all Invokers + awake wolves) with smooth trailing wakes.
        grassInteractors_.clear();
        if (opts_.terrain == TerrainPreset::Ecology && opts_.render.grassInteractionEnabled &&
            opts_.render.grassInteractionRadiusM > 0.1 && (surface_ || freeView_)) {
            const double safeDt = std::max(wildlifeDt, 1.0 / 120.0);
            const double wakeAlpha = 1.0 - std::exp(-5.5 * std::max(wildlifeDt, 0.0));
            if (prevInvokerPos_.size() != invokers_.size()) {
                prevInvokerPos_ = invokers_;
                invokerWakePos_ = invokers_;
            }
            for (std::size_t i = 0; i < invokers_.size(); ++i) {
                if (!invokerGround_[i].ready) {
                    prevInvokerPos_[i] = invokers_[i];
                    invokerWakePos_[i] = invokers_[i];
                    continue;
                }
                const Vec up = unit(invokers_[i]);
                const Vec curPos = invokers_[i] + up * 0.45;
                const Vec prevPos = prevInvokerPos_[i] + up * 0.45;
                const Vec delta = invokers_[i] - prevInvokerPos_[i];
                const Vec vel = (wildlifeDt > 1e-5) ? (delta * (1.0 / safeDt)) : Vec{};
                grassInteractors_.push_back({curPos, prevPos, vel, 1.45, 1.18});
                if (wakeAlpha > 0.0) {
                    const Vec prevWake = invokerWakePos_[i] + up * 0.45;
                    invokerWakePos_[i] = invokerWakePos_[i] + (invokers_[i] - invokerWakePos_[i]) * wakeAlpha;
                    const Vec curWake = invokerWakePos_[i] + up * 0.45;
                    if (length(invokers_[i] - invokerWakePos_[i]) > 0.18) {
                        grassInteractors_.push_back({curWake, prevWake, vel * 0.5, 1.15, 0.58});
                    }
                }
                prevInvokerPos_[i] = invokers_[i];
            }
            if (wildlife_) {
                const auto wolves = wildlife_->wolfInfos();
                for (const auto& w : wolves) {
                    if (w.dormant) continue;
                    const Vec up = unit(w.up, unit(w.position));
                    const Vec fwd = unit(w.forward - up * dot(w.forward, up), w.forward);
                    const Vec vel = fwd * w.speed;
                    const Vec heightOff = up * (0.32 * w.scale);
                    const Vec frontOff = fwd * (0.28 * w.scale);
                    const Vec backOff = fwd * (-0.26 * w.scale);
                    const double chestR = std::max(0.75, 0.58 * w.scale);
                    const double hipR = std::max(0.70, 0.54 * w.scale);
                    grassInteractors_.push_back({w.position + heightOff + frontOff,
                                                 w.prevPosition + heightOff + frontOff,
                                                 vel, chestR, 1.18});
                    grassInteractors_.push_back({w.position + heightOff + backOff,
                                                 w.prevPosition + heightOff + backOff,
                                                 vel, hipR, 1.02});
                    if (w.speed > 0.75) {
                        const Vec wakeOff = fwd * (-0.68 * w.scale);
                        grassInteractors_.push_back({w.position + heightOff + wakeOff,
                                                     w.prevPosition + heightOff + wakeOff,
                                                     vel * 0.5, hipR * 0.88, 0.52});
                    }
                }
            }
        }
        renderer_->setGrassInteractors(grassInteractors_);
        updateInvokerSnow(wildlifeDt);
        for (std::size_t i = 0; i < invokers_.size(); ++i) {
            const auto first = objects_.size();
            if (!invokerGround_[i].ready) continue;
            if (i<invokerSnow_.size() && invokerSnow_[i].stampId)
                appendSnowBeacon(objects_,invokerSnow_[i],i==selected_);
            else
                appendBeacon(objects_,invokers_[i],1.0,i==selected_);
            for (auto j = first; j < objects_.size(); ++j) objects_[j].motionId = (1ull << 63) | (i + 1);
        }
        if (selectedWolf_ != 0 && !controllingWolf_ && wildlife_) {
            if (const auto w = wildlife_->findWolf(selectedWolf_)) {
                const auto first = objects_.size();
                appendBeacon(objects_, w->position + w->up * (0.95 * w->scale), 0.36, false);
                for (auto j = first; j < objects_.size(); ++j) objects_[j].motionId = (1ull << 62) | w->id;
            }
        }
    }

    void updateInvokerSnow(double elapsed) {
        if (opts_.terrain!=TerrainPreset::Ecology || elapsed<=0) return;
        invokerSnow_.resize(invokers_.size());
        for (std::size_t i=0; i<invokers_.size(); ++i) {
            const Vec now=invokers_[i];
            auto& contact=invokerSnow_[i];
            const auto& support=invokerGround_[i];
            if (!support.ready || !snowSupportsLod(support.owner)) {
                contact={};
                continue;
            }
            const Vec up=unit(now),ground=now-up*invokerGroundClearance;
            const auto pack=SnowTracks::contactSnowpack(planet_,ground);
            const double spacing=std::ldexp(gridSpacing(support.owner.densityShift),support.owner.level);
            const double grade=pack.thickness>0 ? dot(up,planet_.sampleSurface(up,spacing).normal) : 0;
            snowTracks_.stepInvoker(contact,ground,invokerRoutes_[i].heading(opts_.invoker),
                                    pack,std::min(elapsed,.05),SnowTracks::slopeSupport(grade));
        }
    }

    Camera camera() const {
        const auto textureSeed = std::uint32_t((opts_.seed ^ (opts_.seed >> 32)) % 1021);
        const auto cloudSeed=opts_.cloudWeatherSeed.value_or(opts_.seed);
        if (controllingWolf_ && wildlife_) {
            if (const auto wolf = wildlife_->findWolf(selectedWolf_)) {
                const Vec radial = unit(wolf->position);
                const auto basis = frameAt(radial);
                const Vec tangent = basis[0] * std::cos(wolfCamBearing_) + basis[1] * std::sin(wolfCamBearing_);
                const Vec offset = radial * std::sin(wolfCamElevation_) + tangent * std::cos(wolfCamElevation_);
                const Vec center = wolf->position + radial * (0.58 * wolf->scale);
                Vec eye = center + offset * wolfCamDistance_;
                if (world_ && wolfCamDistance_ > 0.8) {
                    const Shape probe{ShapeKind::Sphere, {0.28, 0.28, 0.28}, basis};
                    const Hit hit = world_->physics.sweep(probe, center, eye);
                    if (hit.state == Hit::State::Contact && !hit.initial && hit.fraction < 1.0) {
                        eye = center + offset * std::max(0.75, wolfCamDistance_ * hit.fraction - 0.12);
                    }
                }
                Vec ground = eye;
                const bool visibleGround = world_ && groundOnTerrain(ground, cameraGround_);
                const double clearance = visibleGround ? length(ground) + 0.35 - invokerGroundClearance - length(eye)
                                                       : length(planet_.surface(unit(eye))) + 0.35 - length(eye);
                if (clearance > 0) eye = eye + unit(eye) * clearance;
                const Vec forward = unit(center - eye);
                const Vec right = unit(cross(forward, radial), basis[0]);
                const double nearPlane = std::max(0.05, std::min(wolfCamDistance_, length(eye - center)) * 0.004);
                Camera view{eye, right, unit(cross(right, forward)), forward, nearPlane, 20 * planetRadius,
                        lodTint_, wireframe_, {}, opts_.render, opts_.terrain, textureSeed, simulationTime_, sunlightAt(eye)};
                view.cloudWeatherSeed = cloudSeed;
                view.meadowSeed = meadowCommunitySeed(opts_.seed);
                return view;
            }
        }
        if (freeView_) {
            const double freeAlt = std::max(0.0, length(flight_.position()) - planetRadius);
            const double freeNear = trajectory_.active ? std::clamp(freeAlt * 0.0004, 0.15, 500.0) : 0.05;
            Camera view{flight_.position(), flight_.right(), flight_.up(), flight_.forward(), freeNear, 20 * planetRadius,
                    lodTint_, wireframe_, {}, opts_.render, opts_.terrain, textureSeed, simulationTime_, sunlightAt(flight_.position())};
            view.cloudWeatherSeed=cloudSeed;
            view.meadowSeed=meadowCommunitySeed(opts_.seed);
            return view;
        }
        const Vec target = invokerGround_[selected_].ready ? invokers_[selected_] : invokerLodSources_[selected_];
        const Vec radial = unit(target);
        const auto basis = frameAt(radial);
        Vec eye, center, nominalUp;
        double nearPlane;
        if (surface_) {
            const double distance = controlling_ ? followDistance_ : surfaceDistance_;
            const Vec tangent = basis[0] * std::cos(bearing_) + basis[1] * std::sin(bearing_);
            const Vec offset = radial * std::sin(elevation_) + tangent * std::cos(elevation_);
            center = target + radial;
            const Vec desiredEye = center + offset * distance;
            eye = desiredEye;
            if (world_ && distance > 0.6) {
                const Shape probe{ShapeKind::Sphere, {0.32, 0.32, 0.32}, basis};
                const Hit hit = world_->physics.sweep(probe, center, desiredEye);
                if (hit.state == Hit::State::Contact && !hit.initial && hit.fraction < 1.0) {
                    const double safeDist = std::max(0.55, distance * hit.fraction - 0.08);
                    eye = center + offset * safeDist;
                }
            }
            Vec ground = eye;
            const bool visibleGround = world_ && groundOnTerrain(ground, cameraGround_);
            const double clearance = visibleGround ? length(ground) + 0.35 - invokerGroundClearance - length(eye)
                                                  : length(planet_.surface(unit(eye))) + 0.35 - length(eye);
            if (clearance > 0) eye = eye + unit(eye) * clearance;
            if (snowScenery_ && length(center-snowTrail_->origin)<185) {
                const double fraction=snowScenery_->hitFraction(center,eye);
                if (fraction<1) {
                    const Vec line=eye-center;
                    eye=center+unit(line,offset)*std::max(.09,length(line)*fraction-.32);
                }
            }
            nominalUp = radial;
            nearPlane = std::max(0.05, std::min(distance, length(eye - center)) * 0.004);
        } else {
            const Vec orbit = radial * (std::cos(yaw_) * std::cos(pitch_)) + basis[0] * (std::sin(yaw_) * std::cos(pitch_))
                              + basis[1] * std::sin(pitch_);
            center = {};
            eye = orbit * orbitDistance_;
            nominalUp = basis[1];
            nearPlane = std::max(12.0, (orbitDistance_ - planetRadius) * 0.03);
        }
        const Vec forward = unit(center - eye), right = unit(cross(forward, nominalUp), basis[0]);
        Camera view{eye, right, unit(cross(right, forward)), forward, nearPlane, 20 * planetRadius,
                lodTint_, wireframe_, {}, opts_.render, opts_.terrain, textureSeed, simulationTime_, sunlightAt(eye)};
        view.cloudWeatherSeed=cloudSeed;
        view.meadowSeed=meadowCommunitySeed(opts_.seed);
        return view;
    }

    Vec sunlightAt(Vec point) const {
        if (opts_.terrain != TerrainPreset::Ecology) return {0.45, 0.25, 0.86};
        const auto axes = frameAt(unit(point));
        Vec base=unit(axes[2]*.78-axes[0]*.37+axes[1]*.41);
        const auto& alpine=planet_.alpineRegion();
        const Vec up=axes[2];
        if (dot(up,alpine.up)>.9998) {
            const double distance=length(up-alpine.up)*planetRadius/alpine.span;
            const double t=std::clamp((distance-15800)/11000,0.0,1.0);
            const double blend=1-t*t*(3-2*t);
            const Vec sideLight=unit(alpine.up*.53-alpine.along*.52+alpine.across*.71);
            base=unit(base*(1-blend)+sideLight*blend);
        }
        if (!snowTrail_) return base;
        const double t=std::clamp((length(point-snowTrail_->origin)-180)/820,0.0,1.0);
        const double blend=t*t*(3-2*t);
        return unit(snowTrail_->sun()*(1-blend)+base*blend);
    }

    Camera ecologyView(Biome biome) const {
        const auto direction = planet_.ecologySite(biome);
        const auto axes = frameAt(direction);
        const Vec ground = planet_.surface(direction);
        const double height = biome == Biome::Forest ? 3.6 : biome == Biome::Snow ? 3.3 : 2.2;
        const Vec eye = ground + direction * height;
        Vec facing = unit(axes[0] + axes[1] * .24);
        if (biome==Biome::Snow && snowTrail_) facing=snowTrail_->forward;
        if (biome==Biome::Desert) {
            double best = -std::numeric_limits<double>::infinity();
            constexpr int directions=12;
            for (int i = 0; i < directions; ++i) {
                const double angle = i * 2*pi/directions;
                const Vec tangent = axes[0] * std::cos(angle) + axes[1] * std::sin(angle);
                constexpr double distance=480;
                const double score=(planet_.elevation(unit(ground+tangent*distance))-(length(ground)-planetRadius))/distance;
                if (score > best) { best = score; facing = tangent; }
            }
        }
        const Vec forward = unit(facing + direction * (biome==Biome::Snow ? .075 : -.10));
        const Vec right = unit(cross(forward, direction));
        auto view = camera();
        view.eye = eye; view.forward = forward; view.right = right; view.up = cross(right, forward);
        view.nearPlane = .05;
        view.sunDirection = sunlightAt(eye);
        return view;
    }

    std::pair<Camera,Vec> alpineView(int index) const {
        struct Look { double offset,y,height, pitch; };
        constexpr Look looks[]{
            {1770,-11400,140,.43}, {-1730,-8500,53,.49}, {-2800,-9800,5700,.57}
        };
        const auto& r=planet_.alpineRegion();
        const auto& l=looks[index];
        const auto peak=alpineSummit(r);
        const double offset=index==0 ? std::copysign(l.offset,-peak.x) : l.offset;
        const Vec dir=r.direction(r.canyonCenter(l.y)+offset,l.y);
        const Vec ground=planet_.surface(dir);
        auto view=world_ ? camera() : Camera{};
        view.eye=ground+dir*l.height;
        const Vec target=r.direction(peak.x*(index==0?.58:.48),peak.y)*(planetRadius+r.floor+l.pitch*(peak.z-r.floor));
        view.forward=unit(target-view.eye);
        view.right=unit(cross(view.forward,dir));
        view.up=cross(view.right,view.forward);
        view.nearPlane=.15;
        view.sunDirection=sunlightAt(view.eye);
        return {view,ground};
    }

    int captureAlpineNative() {
        std::filesystem::create_directories(opts_.captures);
        renderer_->setCaptureResolution(opts_.flightExport.width,opts_.flightExport.height);
        renderer_->setFramePipelining(true);
        auto view=camera();
        view.foliageTime=6.0f;
        const auto warm=Clock::now();
        float lastChange=ecologyTime();
        const EcologySnapshot* last=nullptr;
        do {
            drawTerrain(view,{});
            if (ecology_ && ecology_->snapshot()!=last) {
                last=ecology_->snapshot();
                lastChange=ecologyTime();
            }
            if (milliseconds(warm)>45000) throw std::runtime_error("Native alpine ecology did not settle");
        } while (milliseconds(warm)<3800 || (ecology_ && (!last || ecologyTime()-lastChange<2.4f)));

        std::ofstream frames(opts_.captures/"frames.csv");
        frames << "frame,wall_ms,gpu_ms,csm_ms,terrain_ms,ecology_ms,material_ms,cloud_ms\n";
        for (unsigned i=0;i<144;++i) {
            const auto start=Clock::now();
            drawTerrain(view,{});
            const auto gpu=renderer_->materialGpuTiming();
            frames << i << ',' << milliseconds(start) << ',' << gpu.totalMs << ',' << gpu.shadowMs << ','
                   << gpu.terrainMs << ',' << gpu.ecologyMs << ',' << gpu.materialMs << ',' << gpu.cloudsMs << '\n';
        }
        frames.close();
        renderer_->setFramePipelining(false);
        const auto shot=[&](Camera camera,const char* name) {
            renderer_->resetTemporalHistory();
            for (int i=0;i<12;++i) drawTerrain(camera,{});
            drawTerrain(camera,{},opts_.captures/name,true);
            const auto report=renderer_->diagnostics();
            if (report.debugLayer || !report.geometryPixels || report.invalidValues)
                throw std::runtime_error("Native alpine capture failed its DX12 diagnostics");
        };
        shot(view,"ctrl6.png");
        const auto counts=renderer_->ecologyDrawStats();
        const auto* snapshot=ecology_ ? ecology_->snapshot() : nullptr;
        std::ofstream scene(opts_.captures/"scene.txt");
        scene << "renderer=hardware\n"
              << "distant_pine_anchors=" << (snapshot ? snapshot->distantPines : 0) << '\n'
              << "far_ecology_draw_instances=" << counts.farInstances << '\n'
              << "near_ecology_draw_instances=" << counts.nearInstances << '\n';
        scene.close();
        auto [rock,ground]=alpineBeddingView(view,invokerLodSources_[selected_]);
        moveEcologyView(rock,ground);
        updateTerrain(false);
        shot(rock,"rock.png");
        return 0;
    }

    std::pair<Camera,Vec> alpineBeddingView(Camera view,Vec origin) const {
        const auto& region=planet_.alpineRegion();
        const double y=dot(origin,region.along)/region.span;
        const double side=std::copysign(1.0,dot(origin,region.across)/region.span-region.canyonCenter(y));
        Vec ground=origin, up=unit(origin), normal=up;
        double best=-1e9;
        for (int dy=-460;dy<=640;dy+=85) for (int bank=820;bank<=2150;bank+=55) {
            const double along=y+dy;
            const Vec d=region.direction(region.canyonCenter(along)+side*bank,along);
            const auto surface=planet_.sampleSurface(d,2);
            const double inclination=1-dot(surface.normal,d);
            const Vec p=d*(planetRadius+surface.elevation);
            const Vec outward=unit(surface.normal-d*dot(surface.normal,d),region.across*side);
            const Vec eye=p+outward*58+d*28+region.along*19;
            const double open=planet_.sdf((eye+p)*.5);
            if (open<5 || planet_.sdf(eye)<18) continue;
            const auto climate=planet_.climate(d,surface.elevation);
            const double score=-3*std::abs(inclination-.32)+.65*dot(surface.normal,view.sunDirection)+.40*climate.rock;
            if (score>best) { best=score; ground=p; up=d; normal=outward; view.eye=eye; }
        }
        if (best<=-1e9) view.eye=ground+up*130-normal*30;
        view.forward=unit(ground+up*6-view.eye);
        view.right=unit(cross(view.forward,up),region.across);
        view.up=cross(view.right,view.forward);
        view.nearPlane=.35;
        return {view,ground};
    }

    int captureAlpineLookout() {
        renderer_->setCaptureResolution(std::min(960u,opts_.flightExport.width),std::min(540u,opts_.flightExport.height));
        renderer_->setShadowResolution(1024);
        auto [view,ground]=alpineView(0);
        view.settings=opts_.render;
        view.settings.cloudsEnabled=false;
        view.settings.taaEnabled=false;
        view.settings.shadowResolution=1024;
        view.settings.shadowDistanceKm=8;
        view.terrain=TerrainPreset::Ecology;
        view.terrainSeed=std::uint32_t((opts_.seed^(opts_.seed>>32))%1021);
        view.meadowSeed=meadowCommunitySeed(opts_.seed);
        view.farPlane=70000;
        const auto& r=planet_.alpineRegion();
        view.alpineRegion=AlpineAtmosphereRegion{r.up,r.across,r.along,r.phase,r.span,r.floor,r.bend};
        // A bounded mesh samples the actual planet on both sides of the camera.
        // Software rendering does not need to stream all the planetary pages.
        const auto coordinates=[](double center,double lo,double hi) {
            std::vector<double> values;
            const auto sample=[&](double limit,double sign) {
                double step=4;
                for (double offset=step;offset<std::abs(limit-center);offset+=step) {
                    values.push_back(center+sign*offset);
                    step=std::min(230.0,step*1.12);
                }
                values.push_back(limit);
            };
            sample(lo,-1);
            std::reverse(values.begin(),values.end());
            values.push_back(center);
            sample(hi,1);
            return values;
        };
        const double x=dot(ground,r.across)/r.span,y=dot(ground,r.along)/r.span;
        const auto across=coordinates(x,-27000,27000);
        const auto along=coordinates(y,y-1800,32000);
        std::vector<GpuVertex> grid;
        grid.reserve(across.size()*along.size());
        Box bounds{ground,ground};
        for (std::size_t j=0;j<along.size();++j) for (std::size_t i=0;i<across.size();++i) {
            const auto d=r.direction(across[i],along[j]);
            const double dx=across[std::min(i+1,across.size()-1)]-across[i ? i-1 : 0];
            const double dy=along[std::min(j+1,along.size()-1)]-along[j ? j-1 : 0];
            const auto surface=planet_.sampleSurface(d,.5*r.span*std::max(dx,dy));
            const auto climate=planet_.climate(d,surface.elevation);
            const Vec p=d*(planetRadius+surface.elevation);
            grid.push_back(packVertex(vertex(p,surface.normal,
                color({(climate.temperature+25)/55,climate.moisture,climate.rock},0))));
            bounds.lo=min(bounds.lo,p);
            bounds.hi=max(bounds.hi,p);
        }
        std::vector<GpuVertex> mesh;
        const auto cols=across.size();
        mesh.reserve(6*(cols-1)*(along.size()-1));
        for (std::size_t j=0;j+1<along.size();++j) for (std::size_t i=0;i+1<cols;++i) {
            const auto p=j*cols+i;
            mesh.insert(mesh.end(),{grid[p],grid[p+1],grid[p+cols],grid[p+1],grid[p+cols+1],grid[p+cols]});
        }
        renderer_->stageTerrainPage({0,0,0,1,-1},bounds.expanded(splat(.3)),mesh);
        renderer_->publishTerrainPages({},false);
        renderer_->draw(view,{},opts_.captures/"ctrl6.png",true);
        const auto diagnostics=renderer_->diagnostics();
        if (!diagnostics.geometryPixels || diagnostics.invalidValues)
            throw std::runtime_error("Alpine lookout capture failed DX12 diagnostics");
        return 0;
    }

    Vec alpineSummit(const AlpineRegion& region) const {
        Vec highest{0,0,-1e9};
        for (unsigned i=0;i<region.summitCount;++i) {
            const auto& p=region.summits[i];
            const double altitude=planet_.elevation(region.direction(p.x,p.y));
            if (p.y>1700 && altitude>highest.z) highest={p.x,p.y,altitude};
        }
        return highest;
    }

    std::pair<Camera,Vec> alpineRockView() const {
        const auto& r=planet_.alpineRegion();
        const auto summit=alpineSummit(r);
        Vec ground,up,normal;
        double best=-1e9;
        for (int y=-2400;y<=2400;y+=200) for (int x=900;x<=3600;x+=95) {
            const double along=summit.y+y;
            const Vec d=r.direction(r.canyonCenter(along)+std::copysign(double(x),summit.x),along);
            const auto surface=planet_.sampleSurface(d,3);
            const auto weather=planet_.climate(d,surface.elevation);
            const double grade=1-dot(d,surface.normal);
            const Vec side=unit(d-surface.normal*dot(d,surface.normal),r.across);
            const auto nearby=planet_.sampleSurface(unit(d+side*(30/planetRadius)),3);
            const double relief=std::clamp((nearby.elevation-surface.elevation)/30,0.0,1.0);
            constexpr Vec wind{.69,-.16,.68};
            const double lee=std::clamp(.5-.65*dot(surface.normal,wind-d*dot(wind,d)),0.0,1.0);
            const double score=-std::abs(surface.elevation-(weather.snowline+390))/770-
                               3.0*std::abs(grade-.58)+.62*relief+.85*lee;
            if (score>best) {
                best=score;
                up=d;
                ground=d*(planetRadius+surface.elevation);
                normal=surface.normal;
            }
        }
        auto view=camera();
        const Vec along=unit(cross(up,normal),r.along);
        view.eye=ground+normal*11+up*2-along*7;
        for (int i=0;i<6 && planet_.sdf(view.eye)<2;++i) view.eye=view.eye+normal*2+up*2;
        view.forward=unit(ground+along*6.5+up*2-view.eye);
        view.right=unit(cross(view.forward,up));
        view.up=cross(view.right,view.forward);
        view.nearPlane=.20;
        view.sunDirection=unit(up*.46+along*.68+normal*.25);
        return {view,ground};
    }

    void moveEcologyView(const Camera& view,Vec ground) {
        detachWolf(false);
        detachInvoker();
        invokers_[selected_]=invokerLodSources_[selected_]=ground;
        invokerGround_[selected_]={};
        invokerRoutes_[selected_].reset(ground,int(selected_));
        returning_[selected_]=false;
        freeView_=true;
        flight_.reset(view.eye,view.forward,unit(ground));
        renderer_->resetTemporalHistory();
    }

    void attachGroundInvoker(Vec heading) {
        const Vec up=unit(invokers_[selected_]);
        const auto basis=frameAt(up);
        heading=unit(heading-up*dot(heading,up),basis[0]);
        const Vec behind=heading*-1;
        bearing_=std::atan2(dot(behind,basis[1]),dot(behind,basis[0]));
        elevation_=.25;
        followDistance_=4.8;
        surface_=controlling_=manualControl_=true;
        freeView_=false;
        invokerRoutes_[selected_].reset(invokers_[selected_],int(selected_),heading);
        if (selected_<invokerSnow_.size()) invokerSnow_[selected_]={};
        syncCameraTarget();
        SetFocus(viewport_);
    }

    int captureLiveSnow() {
        renderer_->setCaptureResolution(opts_.flightExport.width,opts_.flightExport.height);
#if VOXEL_PROFILING
        std::optional<perf::Recorder> snowRecording;
        if (!opts_.perfPath.empty()) {
            snowRecording.emplace(opts_.perfPath,*renderer_,opts_.seed,opts_.perfMarkers);
            renderer_->setFramePipelining(true);
        }
        const bool profiling=snowRecording.has_value();
        std::uint64_t saved=0;
#else
        constexpr bool profiling=false;
#endif
        // Snow captures keep TAA on: the trench and powder only read as geometry
        // when their edges are resolved, off-line or not.
        shapes_.clear();
        std::ofstream report(opts_.captures/"live-snow.txt");
        report << "hardware=" << !renderer_->isWarp() << '\n';
        const double distanceToBasin=length(invokers_[selected_]-snowTrail_->origin);
        report << "distance_to_ctrl3_m=" << distanceToBasin << '\n';
        const auto support=invokerGround_[selected_].owner;
        const auto page=terrainPages_.find(renderPage(support));
        if (page!=terrainPages_.end()) report << "support_page_base_vertices=" << page->second.triangles*3 << '\n';
        drawTerrain(camera(),{},opts_.captures/"before.png");
        if (profiling) {
            // Let newly streamed plants finish fading in before measuring steady rendering.
            const auto warmup=Clock::now();
            do { drawTerrain(camera(),{}); } while (milliseconds(warmup)<1000*(ecologyFadeSeconds+.3));
        }
        const auto step=[&](int movingFrame) {
#if VOXEL_PROFILING
            trace=snowRecording && (!opts_.perfFrames || saved<opts_.perfFrames) ? snowRecording->begin(perf::now()) : nullptr;
            PERF_STAMP(cpu[perf::Physics].start);
#endif
            if (movingFrame>=0) moveInvoker(1,movingFrame<23 ? .30 : -.22,1.0/30,false);
            PERF_STAMP(cpu[perf::Physics].end);
            PERF_STAMP(cpu[perf::Objects].start);
            buildObjects(movingFrame>=0 ? 1.0/30 : 1.0/60);
            PERF_STAMP(cpu[perf::Objects].end);
#if VOXEL_PROFILING
            if (trace) {
                trace->terrain=unsigned(opts_.terrain);
                trace->invokers=invokers_.size();
                trace->selected=selected_+1;
                trace->vertices=objects_.size();
            }
            renderer_->setPerfFrame(trace);
#endif
            drawTerrain(camera(),objects_);
#if VOXEL_PROFILING
            if (trace) {
                trace->pages=renderer_->cpuTiming().visiblePages;
                trace->wall.end=perf::now();
                saved=snowRecording->submit(*renderer_);
                trace=nullptr;
            }
#endif
        };
        for (int i=0;i<16;++i) {
            step(-1);
        }
        const auto settledVertices=renderer_->snowDrawVertices();
        std::size_t peakPowder=0;
        for (int i=0;i<50;++i) {
            step(i);
            const auto powder=renderer_->snowPowderQuads();
            if (powder>peakPowder) {
                peakPowder=powder;
                if (!profiling) drawTerrain(camera(),objects_,opts_.captures/"powder.png");
            }
        }
#if VOXEL_PROFILING
        if (snowRecording) {
            snowRecording->finish(*renderer_);
            renderer_->setFramePipelining(false);
        }
#endif
        drawTerrain(camera(),objects_,opts_.captures/"after.png",true);
        const auto reportAfter=renderer_->diagnostics();
        const auto followVertices=renderer_->snowDrawVertices();
        followDistance_=11;
        drawTerrain(camera(),objects_,opts_.captures/"wide.png");
        const auto wideVertices=renderer_->snowDrawVertices();
        const auto& contact=invokerSnow_.at(selected_);
        const auto pack=SnowTracks::contactSnowpack(planet_,contact.ground);
        if (distanceToBasin<185) {
            const Box rock=snowScenery_->rocks.front().bounds;
            const Vec center=rock.center(), edge=snowTrail_->right*(length(rock.hi-rock.lo)+1);
            const double rockFraction=snowScenery_->hitFraction(center-edge,center+edge);
            report << "rock_trace_fraction=" << rockFraction << '\n';
            if (rockFraction>=1) throw std::runtime_error("Live snow did not block a ray through an authored rock");
        }
        report << "stamps=" << snowTracks_.stamps().size() << "\nsink_m=" << contact.sink
               << "\nsnowpack_m=" << pack.thickness << "\npowder_fraction=" << pack.powder
               << "\nsettled_vertices=" << settledVertices << "\nfollow_vertices=" << followVertices
               << "\nwide_vertices=" << wideVertices << "\npeak_powder_quads=" << peakPowder
               << "\nd3d12_debug_layer=" << reportAfter.debugLayer << "\ninvalid_gpu_values=" << reportAfter.invalidValues << std::endl;
        if (!contact.stampId) throw std::runtime_error("Live snow invoker never registered contact");
        const Vec up=unit(contact.ground), across=unit(cross(contact.direction,up));
        auto probe=camera();
        probe.forward=up*-1;
        probe.right=across;
        probe.up=cross(probe.right,probe.forward);
        probe.nearPlane=.12;
        constexpr std::array offsets{0.0,.42,.49,.56,.63};
        std::array<double,offsets.size()> compressed{};
        auto readDepth=[&](double offset) {
            probe.eye=contact.lastStamp+across*offset+up*2.7;
            drawTerrain(probe,{});
            const double depth=renderer_->readSceneCenterDepth();
            if (depth<=0) throw std::runtime_error("Live snow depth probe missed the terrain");
            return probe.nearPlane/depth;
        };
        for (std::size_t i=0;i<offsets.size();++i) compressed[i]=readDepth(offsets[i]);
        snowTracks_.expire(snowTracks_.time()+SnowTracks::recoverySeconds+1);
        double groove=0, bank=0;
        for (std::size_t i=0;i<offsets.size();++i) {
            const double difference=compressed[i]-readDepth(offsets[i]);
            if (i==0) groove=difference;
            else bank=std::max(bank,-difference);
        }
        report << "groove_m=" << groove << "\nraised_bank_m=" << bank << '\n';
        if (!settledVertices || !followVertices || !wideVertices || groove<.72*contact.sink || groove>pack.thickness ||
            bank<.08*groove || !peakPowder || reportAfter.invalidValues)
            throw std::runtime_error("Live snow did not draw a continuous recess, bank and powder at both camera distances");
        return 0;
    }

    int captureAlpineCliff() {
        std::filesystem::create_directories(opts_.captures);
        renderer_->setCaptureResolution(opts_.flightExport.width,opts_.flightExport.height);
        const auto [view,ground]=alpineRockView();
        moveEcologyView(view,ground);
        updateTerrain(false);
        const auto warm=Clock::now();
        do { drawTerrain(view,{}); } while (milliseconds(warm)<2200);
        drawTerrain(view,{},opts_.captures/"cliff.bmp",true);
        std::ofstream mesh(opts_.captures/"cliff.csv");
        mesh << "anchor_elevation_m,anchor_distance_m,anchor_spacing_m,eye_sdf_m,gpu_ms\n"
             << length(ground)-planetRadius << ',' << length(view.eye-ground) << ','
             << world_->terrainSpacingAt(ground).value_or(-1) << ',' << planet_.sdf(view.eye) << ','
             << renderer_->materialGpuTiming().totalMs << '\n';
        return 0;
    }

    int captureAlpine() {
        std::filesystem::create_directories(opts_.captures);
        renderer_->setCaptureResolution(opts_.flightExport.width, opts_.flightExport.height);
        std::ofstream inventory(opts_.captures/"alpine-world.csv");
        inventory << "latitude_deg,longitude_deg,span_km,peaks,highest_sample_m,snowline_at_peak_m\n";
        for (const auto& region:planet_.alpineRegions()) {
            Vec summit;
            double height=-1e9;
            for (unsigned i=0;i<region.summitCount;++i) {
                const auto& p=region.summits[i];
                const Vec direction=region.direction(p.x,p.y);
                const double h=planet_.elevation(direction);
                if (h>height) { height=h; summit=direction; }
            }
            inventory << std::asin(region.up.z)*180/pi << ',' << std::atan2(region.up.y,region.up.x)*180/pi << ','
                      << 58.8*region.span << ',' << region.summitCount << ',' << height << ','
                      << planet_.climate(summit,height).snowline << '\n';
        }
        std::ofstream profile(opts_.captures/"alpine-profile.csv");
        profile << "x_m,y_m,elevation_m,slope_deg,temperature_c,moisture,snowline_m,tree,shrub,grass,scree,stone\n";
        const auto& r=planet_.alpineRegion();
        const auto log=[&](double x,double y) {
            const Vec d=r.direction(x,y);
            const auto s=planet_.sampleSurface(d);
            const auto weather=planet_.climate(d,s.elevation);
            const auto plants=vegetationElevationBands(weather,s.elevation);
            profile << x << ',' << y << ',' << s.elevation << ',' << std::acos(std::clamp(dot(d,s.normal),-1.0,1.0))*180/pi
                    << ',' << weather.temperature << ',' << weather.moisture << ',' << weather.snowline << ',' << plants.tree << ',' << plants.shrub
                    << ',' << plants.grass << ',' << plants.scree << ',' << plants.stone << '\n';
        };
        const Vec summit=alpineSummit(r);
        for (int x=-10300;x<=10300;x+=125) log(x,summit.y);
        for (unsigned i=0;i<r.summitCount;++i) log(r.summits[i].x,r.summits[i].y);
        log(r.canyonCenter(-7900),-7900);
        std::ofstream cover(opts_.captures/"alpine-cover.csv");
        cover << "x_m,y_m,elevation_m,trees,shrubs,herbs,stones\n";
        const auto sampleCover=[&](double x,double y) {
            const Vec dir=r.direction(x,y);
            std::array<unsigned,4> counts{};
            for (const auto& p : generateEcologyTile(planet_,opts_.seed,ecologyTileAt(dir))) {
                const auto kind=PlantKind(p.kind);
                const auto group=ecologyTree(kind)?0:ecologyHerb(kind)?2:
                                 kind>=PlantKind::Shale && kind<=PlantKind::Boulder?3:1;
                ++counts[group];
            }
            cover << x << ',' << y << ',' << planet_.elevation(dir);
            for (unsigned n : counts) cover << ',' << n;
            cover << '\n';
        };
        for (int x=-10500;x<=10500;x+=420) sampleCover(x,summit.y);
        sampleCover(r.canyonCenter(-7900),-7900);
        sampleCover(summit.x,summit.y);
        constexpr std::array names{"gorge", "overlook", "summits", "rock-detail"};
        std::ofstream mesh(opts_.captures/"alpine-mesh.csv");
        mesh << "view,anchor_elevation_m,anchor_distance_m,anchor_spacing_m,summit_distance_m,summit_spacing_m\n";
        const Vec summitPosition=planet_.surface(r.direction(summit.x,summit.y));
        for (int i=0;i<int(names.size());++i) {
            auto [view,ground]=i==3?alpineRockView():alpineView(i);
            moveEcologyView(view,ground);
            updateTerrain(false);
            mesh << names[i] << ',' << length(ground)-planetRadius << ',' << length(view.eye-ground) << ','
                 << world_->terrainSpacingAt(ground).value_or(-1) << ',' << length(view.eye-summitPosition) << ','
                 << world_->terrainSpacingAt(summitPosition).value_or(-1) << '\n';
            const auto start=Clock::now();
            do { drawTerrain(view,{}); } while (milliseconds(start)<2550);
            drawTerrain(view,{},opts_.captures/(std::string(names[i])+".bmp"),true);
            if (i==0) {
                view.settings.taaEnabled=false;
                view.settings.cloudTemporalEnabled=false;
                view.foliageTime=0.0f;
                drawTerrain(view,{},opts_.captures/"gorge-fog-on.bmp");
                view.settings.ecologyValleyFog=false;
                drawTerrain(view,{},opts_.captures/"gorge-fog-off.bmp");
            }
        }
        return 0;
    }

    auto alpineFlightPath() const {
        auto [base,ground]=alpineView(1);
        const auto& r=planet_.alpineRegion();
        const Vec summit=alpineSummit(r);
        const Vec focus=r.direction(summit.x*.44,summit.y)*(planetRadius+r.floor+.53*(summit.z-r.floor));
        const auto path=[base,focus,&r](double t) {
            auto view=base;
            const double y=-11300+3650*t;
            const double x=r.canyonCenter(y)-2550+1150*t;
            const Vec up=r.direction(x,y);
            view.eye=up*(planetRadius+r.floor+1880+1560*t);
            view.forward=unit(focus-view.eye);
            view.right=unit(cross(view.forward,up));
            view.up=cross(view.right,view.forward);
            view.timeSeconds=t*12;
            return view;
        };
        return std::pair{path,ground};
    }

    int captureAlpineFlight() {
        std::filesystem::create_directories(opts_.captures);
        const auto [path,ground]=alpineFlightPath();
        moveEcologyView(path(0),ground);
        updateTerrain(false);
        const auto warm=Clock::now();
        do { drawTerrain(path(0),{}); } while (milliseconds(warm)<2500);
        std::ofstream frames(opts_.captures/"alpine-flight.csv");
        frames << "t,frame_ms,gpu_ms,overlap_pages,terrain_revision,pending,capture,published_chunks,update_ms,selection_ms,sampling_ms\n";
        renderer_->setFramePipelining(true);
        const auto start=Clock::now();
        double lastRequest=-500;
        int number=0, overlapCaptures=0;
        bool sentFinal=false;
        for (;;) {
            const auto begins=Clock::now();
            const double elapsed=milliseconds(start), t=std::clamp(elapsed/14500,0.0,1.0);
            const auto view=path(t);
            flight_.reset(view.eye,view.forward,unit(view.eye));
            const auto ready=world_->pollUpdate([&] { return stagePreparedTerrain(false); });
            if (ready) applyTerrain(*ready,false);
            if (!world_->updatePending() && !sentFinal && elapsed-lastRequest>=340 && requestTerrainUpdate(view.eye)) {
                lastRequest=elapsed;
                sentFinal=t>=1;
            }
            const auto overlap=renderer_->terrainTransitionPages();
            std::filesystem::path image;
            if (number<=8 && t>=number*.125)
                image=opts_.captures/("flight-"+std::to_string(number++)+".bmp");
            else if (overlap && overlapCaptures<3) image=opts_.captures/("blend-"+std::to_string(overlapCaptures++)+".bmp");
            drawTerrain(view,{},image);
            frames << t << ',' << milliseconds(begins) << ',' << renderer_->materialGpuTiming().totalMs << ',' << overlap
                   << ',' << world_->terrainRevision() << ',' << world_->updatePending() << ',' << !image.empty() << ','
                   << (ready?ready->build.built:0) << ',' << (ready?ready->updateMs:0) << ','
                   << (ready?ready->selectMs:0) << ',' << (ready?ready->build.sampleMs:0) << '\n';
            if (sentFinal && !world_->updatePending() && !renderer_->terrainTransitionActive()) break;
            if (elapsed>90000) throw std::runtime_error("Alpine flight terrain streaming timed out");
        }
        renderer_->setFramePipelining(false);
        drawTerrain(path(1),{},opts_.captures/"flight-settled.bmp",true);
        return 0;
    }

    int captureRenderDebug() {
        std::filesystem::create_directories(opts_.captures);
        renderer_->setCaptureResolution(1280,720);
        auto view=ecology_?ecologyView(Biome::Grassland):camera();
        view.settings.taaEnabled=false;
        view.settings.vsyncEnabled=false;
        view.settings.renderDebug=RenderDebug::Off;
        view.settings.atmosphereEnabled=true;
        view.foliageTime=0.0f;
        const Vec up=unit(view.eye-view.planetCenter);
        view.sunDirection=unit(up*.34-view.right*.87-view.forward*.24);
        const auto start=Clock::now();
        do {
            drawTerrain(view,{});
            if (milliseconds(start)>30000) throw std::runtime_error("Render debug scene did not settle");
        } while (milliseconds(start)<2500 || (ecology_ && (!ecology_->snapshot() || ecology_->pending())));
        view.settings.skyLightEnabled=false;
        drawTerrain(view,{},opts_.captures/"sky-light-off.bmp",true);
        view.settings.skyLightEnabled=true;
        drawTerrain(view,{},opts_.captures/"sky-light-on.bmp",true);
        for (unsigned mode=1;mode<unsigned(RenderDebug::Count);++mode) {
            view.settings.renderDebug=RenderDebug(mode);
            drawTerrain(view,{},opts_.captures/(std::wstring(renderDebugNames[mode])+L".bmp"));
        }
        return 0;
    }

    int captureMeadow() {
        if (!ecology_) throw std::runtime_error("Meadow capture needs ecology instances");
        std::filesystem::create_directories(opts_.captures);
        auto view = ecologyView(Biome::Grassland);
        const auto start = Clock::now();
        const EcologySnapshot* observed = nullptr;
        float settled = 0;
        do {
            drawTerrain(view, {});
            const auto* current = ecology_->snapshot();
            if (current && current != observed) {
                observed = current;
                for (const auto& item : current->instances)
                    settled = std::max(settled, item.transition + ecologyFadeSeconds);
            }
            if (milliseconds(start) > 30000) throw std::runtime_error("Meadow capture streaming timed out");
        } while (!observed || ecologyTime() < settled);
        if (!observed->counts[unsigned(PlantKind::Carpet)]) throw std::runtime_error("Meadow did not load dense grass");

        std::ofstream times(opts_.captures / "meadow-frames.csv");
        times << "frame,wall_ms,gpu_ms\n";
        renderer_->setFramePipelining(true);
        for (int frame=0; frame<240; ++frame) {
            const auto begins = Clock::now();
            drawTerrain(view, {});
            times << frame << ',' << milliseconds(begins) << ',' << renderer_->materialGpuTiming().totalMs << '\n';
        }
        drawTerrain(view, {}, opts_.captures / "meadow-ground.bmp", true);
        {
            const auto& snapshot=*ecology_->snapshot();
            std::array<std::size_t,plantKinds> nearby{};
            for (const auto& item : snapshot.instances) {
                const Vec anchor{double(item.hi[0])+item.lo[0],double(item.hi[1])+item.lo[1],double(item.hi[2])+item.lo[2]};
                if (length(anchor-view.eye)<110) ++nearby[item.kind];
            }
            std::ofstream species(opts_.captures / "meadow-species.csv");
            species << "kind,candidates,within_110_m\n";
            for (unsigned kind=0;kind<plantKinds;++kind) species << kind << ',' << snapshot.counts[kind] << ',' << nearby[kind] << '\n';
        }
        auto shadowView=view;
        shadowView.settings.taaEnabled=false;
        shadowView.settings.cloudsEnabled=false;
        shadowView.foliageTime=0.0f;
        drawTerrain(shadowView, {}, opts_.captures / "contact-enabled.bmp");
        shadowView.settings.ecologyContactShadows=false;
        drawTerrain(shadowView, {}, opts_.captures / "contact-disabled.bmp");
        shadowView.settings.taaEnabled=true;
        renderer_->resetTemporalHistory();
        for (int frame=0;frame<24;++frame) drawTerrain(shadowView, {});
        drawTerrain(shadowView, {}, opts_.captures / "meadow-aa-enabled.bmp");

        auto shadowRange=shadowView;
        const Vec shadowUp=unit(shadowRange.eye);
        shadowRange.eye=shadowRange.eye+shadowUp*5;
        shadowRange.forward=unit(shadowRange.forward-shadowUp*.20);
        shadowRange.up=cross(shadowRange.right,shadowRange.forward);
        shadowRange.settings.ecologyContactShadows=opts_.render.ecologyContactShadows;
        const auto takeShadowRange=[&](const char* label) {
            renderer_->resetTemporalHistory();
            for (int frame=0;frame<18;++frame) drawTerrain(shadowRange,{});
            drawTerrain(shadowRange,{},opts_.captures/label,true);
        };
        takeShadowRange("shadow-handoff.bmp");
        shadowRange.settings.ecologyContactShadows=false;
        takeShadowRange("shadow-canopy-only.bmp");
        shadowRange.settings.shadowsEnabled=false;
        takeShadowRange("shadow-handoff-off.bmp");

        const Vec radial = unit(view.eye);
        view.eye = view.eye + radial*3.2;
        view.forward = unit(view.forward-radial*.18);
        view.up = cross(view.right,view.forward);
        view.settings.taaJitter = 0;
        view.foliageTime = 0.0f;
        renderer_->resetTemporalHistory();
        drawTerrain(view, {});
        for (int frame=0; frame<48; ++frame) {
            view.foliageTime = float(frame)/12;
            std::ostringstream label;
            label << "wave-" << std::setw(2) << std::setfill('0') << frame << ".bmp";
            drawTerrain(view, {}, opts_.captures / label.str());
        }
        // Survey a sector that includes both grass and a nearby high stand.
        // Search only for the capture orientation. The field and stream do
        // not depend on this camera.
        const Vec origin=planet_.surface(planet_.ecologySite(Biome::Grassland));
        const auto axes=frameAt(unit(origin));
        const auto seed=meadowCommunitySeed(opts_.seed);
        Vec bearing=axes[0];
        double best=-1;
        for (int i=0;i<16;++i) {
            const double angle=2*pi*i/16;
            const Vec along=axes[0]*std::cos(angle)+axes[1]*std::sin(angle);
            const Vec across=cross(radial,along);
            double minimum=1,maximum=0,foreground=0;
            for (double distance:{18.,40.,68.,94.,128.}) for (double side:{-24.,0.,24.}) {
                const Vec direction=unit(origin+along*distance+across*side);
                const double fox=meadowCommunity(direction*planetRadius,seed).foxtail;
                minimum=std::min(minimum,fox);
                maximum=std::max(maximum,fox);
                if (distance<70) foreground+=fox;
            }
            const double score=maximum-minimum+.25*foreground/9;
            if (score>best) {
                best=score;
                bearing=along;
            }
        }
        const auto captureCommunity=[&](const char* name,Vec eye,Vec target) {
            view.eye=eye;
            view.forward=unit(target-eye);
            view.right=unit(cross(view.forward,radial));
            view.up=cross(view.right,view.forward);
            view.sunDirection=unit(radial*.54+cross(radial,bearing)*.79-bearing*.21);
            view.foliageTime=0.0f;
            renderer_->resetTemporalHistory();
            for (int i=0;i<24;++i) drawTerrain(view,{});
            drawTerrain(view,{},opts_.captures/name,true);
        };
        const Vec fieldCenter=planet_.surface(unit(origin+bearing*62));
        captureCommunity("meadow-communities.bmp",origin+radial*11.5-bearing*3,fieldCenter);

        Vec closeStand=origin;
        double strongest=-1;
        for (int y=-20;y<=20;y+=2) for (int x=-20;x<=20;x+=2) {
            const Vec dir=unit(origin+axes[0]*x+axes[1]*y);
            const double fox=meadowCommunity(dir*planetRadius,seed).foxtail;
            if (fox>strongest) {
                strongest=fox;
                closeStand=planet_.surface(dir);
            }
        }
        const Vec closeEyeOnGround=planet_.surface(unit(closeStand-bearing*6));
        captureCommunity("meadow-foxtail.bmp",closeEyeOnGround+radial*1.7,closeStand+radial*.78);
        std::optional<ModelTransform> shrub;
        double closest=std::numeric_limits<double>::infinity();
        for (const auto& item:ecology_->snapshot()->instances) {
            if (item.kind!=unsigned(PlantKind::Shrub) && item.kind!=unsigned(PlantKind::BerryShrub)) continue;
            const auto pose=ecologyModelTransform(item);
            const double distance=length(pose.position-origin);
            if (distance<closest) { closest=distance; shrub=pose; }
        }
        if (shrub) {
            const Vec bushEye=planet_.surface(unit(shrub->position-bearing*2.65));
            captureCommunity("meadow-shrub.bmp",bushEye+radial*1.55,shrub->point({0,0,.69}));
        }
        return 0;
    }

    int captureSnow() {
        std::filesystem::create_directories(opts_.captures);
        renderer_->setCaptureResolution(std::min(opts_.flightExport.width,640u),std::min(opts_.flightExport.height,360u));
        const Vec ground=planet_.surface(opts_.snowCaptureDirection.value_or(planet_.ecologySite(Biome::Snow)));
        const Vec up=unit(ground);
        const auto axes=frameAt(up);
        const Vec along=axes[1];
        // Use the planet's actual snowpack and normals in a bounded software
        // rendering fixture so device validation stays independent of large
        // clipmap builds and the operator's installed display driver.
        constexpr int side=40;
        constexpr double cell=.5;
        std::array<GpuVertex,(side+1)*(side+1)> grid;
        Box bounds{ground,ground};
        for (int y=0; y<=side; ++y) for (int x=0; x<=side; ++x) {
            const Vec dir=unit(ground+axes[0]*((x-side/2)*cell)+along*((y-side/2)*cell));
            const auto surface=planet_.sampleSurface(dir);
            const auto climate=planet_.climate(dir,surface.elevation);
            const Vec point=dir*(planetRadius+surface.elevation);
            bounds.lo=min(bounds.lo,point);
            bounds.hi=max(bounds.hi,point);
            grid[y*(side+1)+x]=packVertex(vertex(point,surface.normal,
                color({(climate.temperature+25)/55,climate.moisture,climate.rock},0)));
        }
        std::array<std::vector<GpuVertex>,2> meshes;
        for (int y=0; y<side; ++y) for (int x=0; x<side; ++x) {
            const int i=y*(side+1)+x;
            auto& mesh=meshes[y>=side/2];
            mesh.insert(mesh.end(),{grid[i],grid[i+1],grid[i+side+1],
                                    grid[i+1],grid[i+side+2],grid[i+side+1]});
        }
        for (int i=0;i<2;++i)
            renderer_->stageTerrainPage({0,i*2,0,1,-1},bounds.expanded(splat(.3)),meshes[i],true);
        renderer_->publishTerrainPages({},false);
        snowTracks_.reset();
        Camera close{};
        close.settings=opts_.render;
        close.settings.taaEnabled=false;
        close.settings.cloudsEnabled=false;
        close.settings.shadowDistanceKm=.25;
        close.settings.shadowResolution=1024;
        close.terrain=TerrainPreset::Ecology;
        close.nearPlane=.05;
        close.farPlane=80;
        close.sunDirection=unit(up+axes[0]*.76-along*.31);
        close.snowTracks=&snowTracks_;
        close.eye=ground+up*2.25-along*.35;
        close.forward=unit(ground-close.eye);
        close.right=unit(cross(close.forward,up));
        close.up=cross(close.right,close.forward);
        renderer_->draw(close,{},opts_.captures/"snow-before.bmp");
        const double before=renderer_->readSceneCenterDepth();
        if (before<=0) throw std::runtime_error("Snow test did not see terrain at the center pixel.");
        std::array<double,2> seamBefore{};
        const auto seamView=[&](int sideIndex) {
            auto seam=close;
            seam.eye=seam.eye+along*(sideIndex ? .059 : -.059);
            return seam;
        };
        for (int i=0;i<2;++i) {
            renderer_->draw(seamView(i),{});
            seamBefore[i]=renderer_->readSceneCenterDepth();
        }
        constexpr std::array rimOffsets{.125,.155,.19};
        std::array<double,rimOffsets.size()> rimBefore{};
        for (std::size_t i=0; i<rimOffsets.size(); ++i) {
            auto rim=close;
            rim.eye=rim.eye+axes[0]*rimOffsets[i];
            renderer_->draw(rim,{});
            rimBefore[i]=renderer_->readSceneCenterDepth();
        }
        std::ofstream report(opts_.captures/"snow-depth.txt");
        report << "warp=1\nterrain_cell_m=" << cell
               << "\nbefore_camera_depth_m=" << close.nearPlane/before << std::endl;
        const Vec contact=close.eye+close.forward*(close.nearPlane/before);
        SnowTracks::Paw paw;
        const auto localPack=planet_.snowpack(up,length(ground)-planetRadius);
        snowTracks_.stepPaw(paw,contact,up,along,.02,1,localPack,1.0/60);
        for (int step=-6; step<=9; ++step) {
            if (step==0) continue;
            const Vec offset=along*(step*.48)+axes[0]*(step%2==0 ? -.23 : .26);
            snowTracks_.stamp(planet_.surface(unit(ground+offset)),along,.115,.155,.155);
        }
        snowTracks_.expire(.18);
        snowTracks_.stepPaw(paw,contact,up,along,.013,1,localPack,1.0/60);
        renderer_->draw(close,{},opts_.captures/"snow-after.bmp");
        const double after=renderer_->readSceneCenterDepth();
        if (after<=0) throw std::runtime_error("Tessellated snow did not cover the center pixel.");
        const double recess=close.nearPlane*(1/after-1/before);
        report << "after_camera_depth_m=" << close.nearPlane/after
               << "\ndifference_along_camera_axis_m=" << recess
               << "\nloaded_paw_sink_m=" << paw.sink
               << "\nsnow_draw_vertices=" << renderer_->snowDrawVertices() << '\n';
        if (recess<.04 || recess>.29 || paw.sink<.12 || !snowTracks_.lifts().empty())
            throw std::runtime_error("Snow capture did not show a loaded paw and geometric depression.");
        for (int i=0;i<2;++i) {
            renderer_->draw(seamView(i),{});
            const double depth=renderer_->readSceneCenterDepth();
            const double seamDepth=depth>0 && seamBefore[i]>0 ? close.nearPlane*(1/depth-1/seamBefore[i]) : 0;
            report << "page_seam_depth_" << i << "_m=" << seamDepth << '\n';
            if (seamDepth<.035) throw std::runtime_error("Snow depression did not continue across both pages");
        }
        double largestRim=0;
        for (std::size_t i=0; i<rimOffsets.size(); ++i) {
            auto rim=close;
            rim.eye=rim.eye+axes[0]*rimOffsets[i];
            renderer_->draw(rim,{});
            const double raised=renderer_->readSceneCenterDepth();
            if (raised>0 && rimBefore[i]>0) largestRim=std::max(largestRim,close.nearPlane*(1/rimBefore[i]-1/raised));
        }
        report << "raised_rim_m=" << largestRim << '\n';
        if (largestRim<.004) throw std::runtime_error("Snow capture did not find a raised rim.");
        snowTracks_.expire(.20);
        snowTracks_.stepPaw(paw,contact,up,along,.16,1,localPack,.02);
        if (paw.planted || snowTracks_.lifts().size()!=1) throw std::runtime_error("Snow paw lift did not emit one burst.");
        snowTracks_.expire(.31);
        renderer_->draw(close,{},opts_.captures/"snow-lift.bmp");
        report << "powder_quads=" << renderer_->snowPowderQuads() << '\n';
        if (renderer_->snowPowderQuads()==0) throw std::runtime_error("Snow powder was not drawn.");
        snowTracks_.expire(1);
        renderer_->draw(close,{},opts_.captures/"snow-settled.bmp");
        if (renderer_->snowPowderQuads()!=0) throw std::runtime_error("Snow powder did not expire.");
        close.timeSeconds=SnowTracks::recoverySeconds+1;
        snowTracks_.expire(close.timeSeconds);
        renderer_->draw(close,{});
        const double restored=renderer_->readSceneCenterDepth();
        report << "restored_camera_depth_m=" << close.nearPlane/restored << '\n';
        if (std::abs(restored-before)>1e-5) throw std::runtime_error("Snow surface did not recover after expiration.");

        snowTracks_.reset();
        std::array<SnowTracks::Invoker,2> contacts{};
        constexpr std::array grooveOffsets{0.,.37,.43,.49};
        std::array<double,grooveOffsets.size()> flatDepth{};
        const auto grooveView=[&](double offset) {
            auto view=close;
            const Vec at=planet_.surface(unit(ground+axes[0]*(-.85+offset)-along*.45));
            view.eye=at+up*2.25;
            view.forward=up*-1;
            view.right=axes[0];
            view.up=cross(view.right,view.forward);
            return view;
        };
        for (std::size_t i=0;i<grooveOffsets.size();++i) {
            renderer_->draw(grooveView(grooveOffsets[i]),{});
            flatDepth[i]=renderer_->readSceneCenterDepth();
            if (flatDepth[i]<=0) throw std::runtime_error("Invoker depth probe missed the rest surface.");
        }
        for (int frame=0; frame<=60; ++frame) {
            snowTracks_.expire(double(frame)/60);
            for (std::size_t i=0; i<contacts.size(); ++i) {
                const double lateral=i==0 ? -.85 : .85;
                const Vec target=ground+axes[0]*lateral+along*(-1.55+frame*.041);
                const Vec p=planet_.surface(unit(target));
                snowTracks_.stepInvoker(contacts[i],p,along,SnowTracks::contactSnowpack(planet_,p),1.0/60);
            }
        }
        auto invokerView=close;
        invokerView.timeSeconds=1;
        invokerView.eye=ground+up*4.05-along*3.35;
        invokerView.forward=unit(ground+up*.23-invokerView.eye);
        invokerView.right=unit(cross(invokerView.forward,up));
        invokerView.up=cross(invokerView.right,invokerView.forward);
        std::vector<Vertex> beacons;
        for (std::size_t i=0; i<contacts.size(); ++i) {
            appendSnowBeacon(beacons,contacts[i],i==0);
        }
        renderer_->draw(invokerView,beacons,opts_.captures/"snow-invokers.bmp");
        report << "invoker_stamps=" << snowTracks_.stamps().size()
               << "\ninvoker_sink_m=" << contacts[0].sink << ',' << contacts[1].sink
               << "\ninvoker_powder_quads=" << renderer_->snowPowderQuads() << '\n';
        if (snowTracks_.stamps().size()<18 || contacts[0].sink<.1 || contacts[1].sink<.1 ||
            renderer_->snowDrawVertices()==0 || renderer_->snowPowderQuads()==0)
            throw std::runtime_error("The two default invokers did not deform and scatter the snow.");
        double groove=0,bank=0;
        for (std::size_t i=0;i<grooveOffsets.size();++i) {
            renderer_->draw(grooveView(grooveOffsets[i]),{});
            const double depth=renderer_->readSceneCenterDepth();
            if (depth<=0) throw std::runtime_error("Invoker depth probe missed the snow groove.");
            const double change=close.nearPlane*(1/depth-1/flatDepth[i]);
            if (i==0) groove=change;
            else bank=std::max(bank,-change);
        }
        report << "invoker_groove_depth_m=" << groove << "\ninvoker_raised_bank_m=" << bank << '\n';
        if (groove<.10 || bank<.012)
            throw std::runtime_error("The moving invoker did not leave a recessed groove and raised snow bank.");
        return 0;
    }

    int captureInvokerSnow() {
        std::filesystem::create_directories(opts_.captures);
        renderer_->setCaptureResolution(std::min(720u,opts_.flightExport.width),std::min(405u,opts_.flightExport.height));
        renderer_->setShadowResolution(1024);
        const SnowTrail trail(planet_);
        const auto scenery=snowTrailScenery(planet_,trail);
        renderer_->setResidentModel(SnowTrailScenery::id,scenery.bounds,scenery.vertices);
        snowTracks_.reset();

        // Match the live basin's height and material. Grade the sample spacing
        // away from the action to keep the WARP fixture small.
        std::vector<double> x,y;
        for (int i=22;i>=1;--i) x.push_back(-12-2*std::pow(1.52,i));
        for (int i=-24;i<=24;++i) x.push_back(i*.5);
        for (int i=1;i<=22;++i) x.push_back(12+2*std::pow(1.52,i));
        for (int i=-10;i<=52;++i) y.push_back(i*.5);
        for (int i=1;i<=21;++i) y.push_back(26+2*std::pow(1.52,i));
        std::vector<GpuVertex> samples;
        Box bounds{trail.origin,trail.origin};
        for (const auto along:y) for (const auto across:x) {
            const Vec dir=unit(trail.origin+trail.right*across+trail.forward*along);
            const auto surface=planet_.sampleSurface(dir);
            const auto climate=planet_.climate(dir,surface.elevation);
            const auto point=dir*(planetRadius+surface.elevation);
            bounds.lo=min(bounds.lo,point);
            bounds.hi=max(bounds.hi,point);
            samples.push_back(packVertex(vertex(point,surface.normal,
                color({(climate.temperature+25)/55,climate.moisture,climate.rock},0))));
        }
        std::vector<GpuVertex> terrain;
        terrain.reserve(6*(x.size()-1)*(y.size()-1));
        for (std::size_t row=0;row+1<y.size();++row) for (std::size_t col=0;col+1<x.size();++col) {
            const auto i=row*x.size()+col;
            terrain.insert(terrain.end(),{samples[i],samples[i+1],samples[i+x.size()],
                                         samples[i+1],samples[i+x.size()+1],samples[i+x.size()]});
        }
        renderer_->stageTerrainPage({0,0,0,1,-1},bounds.expanded(splat(.3)),terrain,true);
        renderer_->publishTerrainPages({},false);

        Camera shot{};
        shot.settings=opts_.render;
        shot.settings.taaEnabled=false;
        shot.settings.cloudsEnabled=false;
        shot.settings.skyLightEnabled=true;
        shot.settings.materialNormalStrength*=.68;
        shot.skyLightWeight=.43;
        shot.settings.shadowResolution=1024;
        shot.settings.shadowDistanceKm=.16;
        shot.settings.shadowNearDistanceM=24;
        shot.terrain=TerrainPreset::Ecology;
        shot.nearPlane=.055;
        shot.farPlane=16000;
        shot.sunDirection=trail.sun();
        shot.snowTracks=&snowTracks_;
        shot.terrainSeed=std::uint32_t((opts_.seed^(opts_.seed>>32))%1021);
        const int fps=std::clamp(int(std::lround(opts_.flightExport.fps)),8,24);
        constexpr double duration=6.6, start=.55, stop=5.15;
        constexpr int simHz=120;
        SnowTracks::Invoker contact;
        std::vector<Vertex> beacon;
        std::ofstream log(opts_.captures/"interaction.csv");
        log << "frame,time_s,x_m,y_m,speed_mps,sink_m,turn,tessellated_vertices,powder_quads\n";
        int tick=0;
        std::size_t peakPowder=0;
        double left=0,right=0;
        const auto motion=[start,stop](double time) {
            const double t=std::clamp((time-start)/(stop-start),0.0,1.0);
            const double progress=t*t*(3-2*t);
            return Vec{1.10*std::sin(2*pi*progress),8.8*progress,0};
        };
        for (int i=0;i<=int(duration*fps);++i) {
            const double t=double(i)/fps;
            for (;tick<=int(t*simHz);++tick) {
                const double simTime=double(tick)/simHz;
                const Vec p=motion(simTime);
                snowTracks_.expire(simTime);
                const Vec ground=trail.position(planet_,p.x,p.y);
                snowTracks_.stepInvoker(contact,ground,trail.forward,SnowTracks::contactSnowpack(planet_,ground),1.0/simHz);
            }
            const Vec p=motion(t);
            const double angle=.18+.16*std::sin(t*.58);
            const Vec eyeGround=trail.position(planet_,p.x*.60+angle*4.7,p.y-4.7);
            shot.eye=eyeGround+trail.up*2.40;
            const Vec focus=trail.position(planet_,p.x*.44+.20,p.y+.95)+trail.up*.85;
            shot.forward=unit(focus-shot.eye);
            shot.right=unit(cross(shot.forward,trail.up));
            shot.up=cross(shot.right,shot.forward);
            shot.timeSeconds=t;
            beacon.clear();
            appendSnowBeacon(beacon,contact,true);
            std::ostringstream filename;
            filename << "snow-" << std::setfill('0') << std::setw(4) << i << ".bmp";
            renderer_->draw(shot,beacon,opts_.captures/filename.str());
            const auto powder=renderer_->snowPowderQuads();
            const auto tessellation=renderer_->snowDrawVertices();
            peakPowder=std::max(peakPowder,powder);
            left=std::min(left,contact.turn);
            right=std::max(right,contact.turn);
            log << i << ',' << t << ',' << p.x << ',' << p.y << ',' << contact.speed << ',' << contact.sink
                << ',' << contact.turn << ',' << tessellation << ',' << powder << std::endl;
            if ((t<start || t>stop+1) && powder)
                throw std::runtime_error("Snow powder was observed while the invoker was idle.");
            if (t>=start && (contact.sink<.17 || !tessellation))
                throw std::runtime_error("The moving invoker lost contact with the tessellated snow.");
        }
        if (!peakPowder || left>-.02 || right<.02)
            throw std::runtime_error("The snow sequence did not exercise powder and both turns.");
        return 0;
    }

    int captureEcologyDeformation() {
        renderer_->setCaptureResolution(576,324);
        renderer_->setShadowResolution(1024);
        const Vec up=planet_.ecologySite(Biome::Grassland);
        const Vec origin=planet_.surface(up);
        const auto axes=frameAt(up);
        const auto position=[&](double x,double y) { return origin+axes[0]*x+axes[1]*y; };
        const auto groundColor=color({.58,.67,.12},0);
        const Vec lo=position(-18,-8),left=position(-18,30),right=position(18,-8),hi=position(18,30);
        const std::vector<GpuVertex> ground{packVertex(vertex(lo,up,groundColor)),packVertex(vertex(right,up,groundColor)),
            packVertex(vertex(left,up,groundColor)),packVertex(vertex(left,up,groundColor)),
            packVertex(vertex(right,up,groundColor)),packVertex(vertex(hi,up,groundColor))};
        Box bounds{origin,origin};
        for (const Vec point:{lo,left,right,hi}) {
            bounds.lo=min(bounds.lo,point);
            bounds.hi=max(bounds.hi,point);
        }
        const Key fixturePage{0,0,0,1,-1};
        renderer_->stageTerrainPage(fixturePage,bounds.expanded(splat(.3)),ground);
#if VOXEL_PROFILING
        TerrainLodHistogram fixtureLod{};
        fixtureLod[1]=2;
        renderer_->setTerrainPerfLods(fixturePage,fixtureLod,true);
#endif
        renderer_->publishTerrainPages({},false);

        EcologySnapshot plants;
        const auto plant=[&](PlantKind kind,double x,double y,float scale,float yaw) {
            EcologyGpuInstance item{};
            const Vec anchor=position(x,y);
            for (int axis=0;axis<3;++axis) {
                item.hi[axis]=float(anchor[axis]);
                item.lo[axis]=float(anchor[axis]-double(item.hi[axis]));
                item.up[axis]=float(up[axis]);
            }
            item.scale=scale;
            item.yaw=yaw;
            item.shade=item.from=item.to=1;
            item.kind=unsigned(kind);
            ++plants.counts[item.kind];
            plants.instances.push_back(item);
        };
        constexpr PlantKind kinds[]{PlantKind::Carpet,PlantKind::Grass,PlantKind::Silvergrass,PlantKind::Meadow};
        for (int y=0;y<29;++y) for (int x=-13;x<=13;++x) {
            const float phase=float(2.39996*x+3.18357*y);
            plant(kinds[unsigned(x+y)&3],x*.44+.10*std::sin(phase),y*.43+.10*std::cos(phase),.64f,phase);
        }
        plant(PlantKind::Broadleaf,-4.5,10.6,.69f,1.7f);
        plant(PlantKind::Birch,4.2,13.7,.72f,3.1f);
        plant(PlantKind::Fern,2.5,4.9,.75f,.4f);
        renderer_->setEcology(&plants);
        renderer_->setGrassInteractors({{position(-.6,4.6)+up*.25,position(-1.3,4.4)+up*.25,axes[0]*1.1,2.5,1.3},
                                        {position(2.1,8.1)+up*.4,position(2.4,7.3)+up*.4,axes[1]*.9,2.1,1.05}});

        Camera view{};
        view.settings=opts_.render;
        view.settings.taaEnabled=false;
        view.settings.cloudsEnabled=false;
        view.settings.vsyncEnabled=false;
        view.settings.shadowResolution=1024;
        view.settings.shadowDistanceKm=.09;
        view.settings.shadowNearDistanceM=14;
        view.terrain=TerrainPreset::Ecology;
        view.nearPlane=.06;
        view.farPlane=70;
        view.sunDirection=unit(up*.77-axes[0]*.45-axes[1]*.38);
        view.eye=position(.5,-3)+up*2.1;
        view.forward=unit(position(0,6)+up*.7-view.eye);
        view.right=unit(cross(view.forward,up));
        view.up=cross(view.right,view.forward);
        view.foliageTime=2.85f;
        std::ofstream report(opts_.captures/"deformation.csv");
        report << "case,cache,grass_interaction,near,mid,far,shadow,pose_jobs,pose_bytes,compute_ms,direct_ms,ecology_ms,shadow_ms\n";
        const auto sample=[&](const char* label,Camera shot) {
            renderer_->resetTemporalHistory();
            for (int n=0;n<3;++n) renderer_->draw(shot,{});
            renderer_->draw(shot,{},opts_.captures/(std::string(label)+".bmp"),true);
            const auto stats=renderer_->ecologyDrawStats();
            const auto timing=renderer_->materialGpuTiming();
            report << label << ',' << shot.settings.ecologyDeformationCache << ',' << shot.settings.grassInteractionEnabled
                   << ',' << stats.nearInstances << ',' << stats.middleInstances << ',' << stats.farInstances
                   << ',' << stats.shadowInstances << ',' << stats.poseJobs << ',' << stats.poseBytes
                   << ',' << timing.computeQueueMs << ',' << timing.directQueueMs << ',' << timing.ecologyMs
                   << ',' << timing.shadowMs << std::endl;
            if (shot.settings.ecologyDeformationCache != (stats.poseJobs>0) || !stats.shadowInstances)
                throw std::runtime_error("Ecology pose fixture did not exercise the intended cache or shadow path.");
            return std::array{stats.nearInstances,stats.middleInstances,stats.farInstances,stats.shadowInstances};
        };
        view.settings.ecologyDeformationCache=false;
        const auto reference=sample("reference",view);
        view.settings.ecologyDeformationCache=true;
        if (sample("cached",view)!=reference) throw std::runtime_error("Ecology cache changed the draw counts.");
        view.settings.grassInteractionEnabled=false;
        sample("no-interaction",view);
        view.settings.grassInteractionEnabled=true;
        view.ecologyPreviewLod=2;
        view.settings.ecologyDeformationCache=false;
        const auto tier2=sample("tier2-reference",view);
        view.settings.ecologyDeformationCache=true;
        if (sample("tier2-cached",view)!=tier2) throw std::runtime_error("Shared tier-2 poses changed the draw counts.");
#if VOXEL_PROFILING
        if (!opts_.perfPath.empty()) {
            perf::Recorder csmCapture(opts_.perfPath,*renderer_,opts_.seed,opts_.perfMarkers);
            std::vector<Vertex> rigid;
            appendBeacon(rigid,position(1,3),.24,true);
            std::array<std::vector<GpuSkinnedVertex>,3> skin;
            for (const Vec point:{Vec{-.3,0,0},Vec{.3,0,0},Vec{0,0,.55}}) {
                GpuSkinnedVertex vertex{};
                vertex.position[0]=float(point.x);
                vertex.position[2]=float(point.z);
                vertex.normal[1]=-1;
                skin[0].push_back(vertex);
            }
            GpuSkinnedInstance instance{};
            const Vec skinOrigin=position(-1,3);
            instance.originHi[3]=1;
            for (int i=0;i<3;++i) {
                instance.originHi[i]=float(skinOrigin[i]);
                instance.originLo[i]=float(skinOrigin[i]-double(instance.originHi[i]));
                instance.right[i]=float(axes[0][i]);
                instance.forward[i]=float(axes[1][i]);
                instance.up[i]=float(up[i]);
            }
            GpuSkinMatrix bind{};
            bind.m[0]=bind.m[5]=bind.m[10]=bind.m[15]=1;
            renderer_->setSkinnedMeshes(skin);
            renderer_->setSkinnedInstances({instance},{bind});
            const auto record=[&] {
                auto* f=csmCapture.begin(perf::now());
                f->terrain=unsigned(view.terrain);
                renderer_->setPerfFrame(f);
                renderer_->draw(view,rigid);
                f->wall.end=perf::now();
                csmCapture.submit(*renderer_);
            };
            renderer_->setFramePipelining(true);
            view.settings.shadowsEnabled=false;
            record();
            view.settings.shadowsEnabled=true;
            record(); // Cold cache after shadows were disabled.
            record(); // Same camera and light, so both far maps are reused.
            renderer_->stageTerrainPage(fixturePage,bounds.expanded(splat(.3)),ground);
            renderer_->setTerrainPerfLods(fixturePage,fixtureLod,true);
            renderer_->publishTerrainPages({},false);
            record(); // Terrain upload forces all four cascades.
            csmCapture.finish(*renderer_);
        }
#endif
        return 0;
    }

    int captureEcology() {
        std::filesystem::create_directories(opts_.captures);
        renderer_->setCaptureResolution(opts_.flightExport.width, opts_.flightExport.height);
        std::ofstream report(opts_.captures / "ecology-views.csv");
        report << "biome,elevation_m,latitude_deg,temperature_c,moisture,rock,active_tiles,candidates,near_instances,middle_instances,"
                  "far_instances,shadow_instances,distance_casters,shadow_resolution\n";
        for (const auto biome : biomes) {
            const auto view = ecologyView(biome);
            const auto begins = Clock::now();
            do {
                drawTerrain(view, {});
                if (milliseconds(begins) > 30000) throw std::runtime_error("Ecology capture streaming timed out");
            } while (milliseconds(begins) < 2350 || (ecology_ && (!ecology_->snapshot() || !ecology_->snapshot()->activeTiles)));
            drawTerrain(view, {}, opts_.captures / (std::string(name(biome)) + ".bmp"));
            const auto stats = renderer_->ecologyDrawStats();
            const auto dir = planet_.ecologySite(biome);
            const double height = planet_.elevation(dir);
            const auto climate = planet_.climate(dir, height);
            if (climate.biome() != biome || stats.nearInstances + stats.middleInstances + stats.farInstances > stats.candidates * 2)
                throw std::runtime_error("Invalid ecology capture biome or indirect count");
            const auto* snapshot = ecology_ ? ecology_->snapshot() : nullptr;
            report << name(biome) << ',' << height << ',' << std::asin(dir.z) * 180 / pi << ','
                   << climate.temperature << ',' << climate.moisture << ',' << climate.rock << ','
                   << (snapshot ? snapshot->activeTiles : 0) << ',' << stats.candidates << ','
                   << stats.nearInstances << ',' << stats.middleInstances << ',' << stats.farInstances << ','
                   << stats.shadowInstances << ',' << stats.distanceCasters << ',' << opts_.render.shadowResolution << '\n';
            if ((biome == Biome::Forest || biome == Biome::Grassland) && ecology_) {
                // Camera stays fixed between these probes. The delay gives
                // foliage visibly different poses for the velocity readback.
                auto windView = view;
                windView.settings.taaJitter = 0;
                drawTerrain(windView, {});
                std::this_thread::sleep_for(std::chrono::milliseconds(180));
                const auto label = std::string(name(biome));
                drawTerrain(windView, {}, opts_.captures / (label + "-wind.bmp"), true);
                windView.settings.ecologyWind = false;
                drawTerrain(windView, {});
                drawTerrain(windView, {}, opts_.captures / (label + "-still.bmp"), true);
                if (biome == Biome::Forest && view.settings.ecologyDistanceShadows && view.settings.shadowsEnabled) {
                    windView.settings.taaEnabled = false;
                    windView.settings.cloudsEnabled = false;
                    drawTerrain(windView, {}, opts_.captures / "forest-distance-on.bmp");
                    windView.settings.ecologyDistanceShadows = false;
                    drawTerrain(windView, {}, opts_.captures / "forest-distance-off.bmp");
                }
            }
        }
        return 0;
    }

    int captureEcologyPick() {
        if (!ecology_) throw std::invalid_argument("Ecology picking capture requires --terrain ecology");
        std::filesystem::create_directories(opts_.captures);
        std::ofstream report(opts_.captures / "ecology-pick.csv");
        report << "kind,instance_id,raycast_id,visible_id,selected_id,after_escape_id\n";
        for (const auto biome : {Biome::Forest, Biome::Gobi}) {
            const bool tree = biome == Biome::Forest;
            const auto site = planet_.surface(planet_.ecologySite(biome));
            const auto [id,pose]=nearestEcologyObject(site,tree);
            const auto up = pose.axes[2];
            const auto target = pose.point({0,0,tree ? 1.8 : .38});
            auto shot = camera();
            shot.eye = target - pose.axes[0] * (tree ? 7 : 4) + up * (tree ? .7 : 2.4);
            shot.eye = shot.eye + up * std::max(0.0, .6 - double(planet_.sdf(shot.eye)));
            shot.forward = unit(target - shot.eye);
            shot.right = unit(cross(shot.forward, up));
            shot.up = cross(shot.right, shot.forward);
            shot.nearPlane = .15;
            shot.settings.taaEnabled = false;
            shot.foliageTime = 0.0f;
            moveEcologyView(shot, planet_.surface(unit(pose.position)));
            updateTerrain(true);
            const auto hit = world_->physics.ray(shot.eye, target);
            if (hit.state != Hit::State::Contact || !hit.ecology || hit.instance != id)
                throw std::runtime_error("Global RayCast did not hit the target ecology object");
            const auto begins = Clock::now();
            do {
                drawTerrain(shot, {});
                if (milliseconds(begins) > 20000) throw std::runtime_error("Ecology picking capture streaming timed out");
            } while (milliseconds(begins) < 2600 || !ecology_->snapshot());
            RECT client{};
            GetClientRect(viewport_, &client);
            const int x = client.right / 2, y = client.bottom / 2;
            const auto index = renderer_->pickEcology(x, y);
            const auto& visible = ecology_->snapshot()->objects;
            const auto object = std::find_if(visible.begin(), visible.end(), [&](EcologyObject o) { return index && o.index == *index; });
            if (object == visible.end() || object->id != id)
                throw std::runtime_error("Cursor and global RayCast picked different ecology objects");
            const auto visibleId = object->id;
            const auto mouse = MAKELPARAM(x, y);
            SendMessageW(viewport_, WM_LBUTTONDOWN, MK_LBUTTON, mouse);
            SendMessageW(viewport_, WM_LBUTTONUP, 0, mouse);
            if (selectedEcology_ != id) throw std::runtime_error("Free mode left click did not select the ecology object");
            const std::string kind = tree ? "tree" : "stone";
            drawTerrain(shot, {}, opts_.captures / (kind + "-selected.bmp"), true);
            if (!key(VK_ESCAPE, true) || selectedEcology_) throw std::runtime_error("Escape did not clear ecology selection");
            drawTerrain(shot, {}, opts_.captures / (kind + "-cleared.bmp"), true);
            report << kind << ',' << id << ',' << hit.instance << ',' << visibleId << ',' << id << ',' << selectedEcology_ << '\n';
        }
        return 0;
    }

    std::pair<std::uint64_t,ModelTransform> nearestEcologyObject(Vec site,bool tree) const {
        std::pair<std::uint64_t,ModelTransform> object{};
        double closest=std::numeric_limits<double>::infinity();
        for (const auto key : ecologyCollisionTiles({site})) {
            std::vector<std::uint64_t> ids;
            const auto plants=generateEcologyTile(planet_,opts_.seed,key,tree?1u:8u,&ids);
            for (std::size_t i=0;i<plants.size();++i) {
                if (!tree && plants[i].kind!=unsigned(PlantKind::Boulder)) continue;
                const auto pose=ecologyModelTransform(plants[i]);
                const auto distance=length(pose.position-site);
                if (distance>=closest) continue;
                closest=distance;
                object={ids[i],pose};
            }
        }
        if (!object.first) throw std::runtime_error("No suitable ecology object near capture route");
        return object;
    }

    auto forestFlightPath() const {
        const auto base=camera();
        const auto site=planet_.surface(planet_.ecologySite(Biome::Forest));
        const auto pose=nearestEcologyObject(site,true).second;
        const auto path=[this,pose,base](double t) {
            const double eased=t*t*(3-2*t);
            const double angle=-.43+eased*1.13;
            const Vec around=pose.axes[0]*std::cos(angle)+pose.axes[1]*std::sin(angle);
            const Vec up=pose.axes[2];
            auto shot=base;
            shot.eye=pose.position-around*(17.6-3.7*eased)+up*(3.9+1.45*eased);
            shot.eye=shot.eye+up*std::max(0.0,2.1-double(planet_.sdf(shot.eye)));
            const Vec look=pose.point({0,0,4.1+.6*eased});
            shot.forward=unit(look-shot.eye);
            shot.right=unit(cross(shot.forward,up));
            shot.up=cross(shot.right,shot.forward);
            shot.nearPlane=.22;
            shot.sunDirection=sunlightAt(shot.eye);
            return shot;
        };
        return std::pair{path,planet_.surface(unit(pose.position))};
    }

    struct FlightPose { double seconds{}, progress{}; Vec eye,forward; };
    struct TrajectoryPlayback {
        std::vector<FlightPose> poses;
        double elapsed{}, duration{};
        bool active{}, paused{};
        std::wstring name;
    };
    struct TrajectoryRecorder {
        bool active{};
        double elapsed{}, nextSample{};
        std::vector<FlightPose> poses;
    };
    static std::vector<FlightPose> readFlightPoses(const std::filesystem::path& path) {
        std::ifstream file(path);
        std::string line;
        constexpr auto header="frame,seconds,route_progress,eye_x_m,eye_y_m,eye_z_m,forward_x,forward_y,forward_z";
        if (!std::getline(file,line) || line!=header) throw std::invalid_argument("Invalid flight trajectory header");
        std::vector<FlightPose> result;
        while (std::getline(file,line)) {
            if (!line.empty() && line.back()=='\r') line.pop_back();
            if (line.empty()) continue;
            std::replace(line.begin(),line.end(),',',' ');
            std::istringstream row(line);
            std::size_t frame{};
            FlightPose pose{};
            if (!(row>>frame>>pose.seconds>>pose.progress>>pose.eye.x>>pose.eye.y>>pose.eye.z>>
                     pose.forward.x>>pose.forward.y>>pose.forward.z) ||
                frame!=result.size() || !(pose.progress>=0 && pose.progress<=1) ||
                (!result.empty() && pose.progress<=result.back().progress) ||
                !std::isfinite(length(pose.eye)) || !(std::abs(length(pose.forward)-1)<.001))
                throw std::invalid_argument("Invalid row in flight trajectory");
            pose.forward = unit(pose.forward);
            result.push_back(pose);
        }
        if (!file.eof() || result.empty() || result.front().progress!=0 ||
            (result.size()>1 && result.back().progress!=1))
            throw std::invalid_argument("Incomplete flight trajectory");
        return result;
    }

    static void saveFlightPoses(const std::filesystem::path& path, const std::vector<FlightPose>& poses) {
        if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
        std::ofstream out(path);
        out.exceptions(std::ios::badbit | std::ios::failbit);
        out << std::setprecision(17)
            << "frame,seconds,route_progress,eye_x_m,eye_y_m,eye_z_m,forward_x,forward_y,forward_z\n";
        for (std::size_t i = 0; i < poses.size(); ++i) {
            const auto& p = poses[i];
            out << i << ',' << p.seconds << ',' << p.progress << ','
                << p.eye.x << ',' << p.eye.y << ',' << p.eye.z << ','
                << p.forward.x << ',' << p.forward.y << ',' << p.forward.z << '\n';
        }
    }

    std::vector<FlightPose> orbitToCtrl6Trajectory(double durationSeconds = 60.0, double fps = 30.0) const {
        const auto [endView, ground] = alpineView(0);
        const Vec endEye = endView.eye;
        const Vec endFwd = unit(endView.forward);
        const Vec up = unit(ground);
        const Vec horizFwd = unit(endFwd - up * dot(endFwd, up), {1, 0, 0});
        const int frames = std::max(2, int(std::llround(durationSeconds * fps)) + 1);
        constexpr double dStart = 9'500'000.0; // 9,500 km outer orbit: whole planet visible
        constexpr double dKnee = 140.0;        // controls smooth exponential deceleration tail
        auto smooth01 = [](double a, double b, double x) {
            const double t = std::clamp((x - a) / (b - a), 0.0, 1.0);
            return t * t * (3.0 - 2.0 * t);
        };
        std::vector<FlightPose> poses;
        poses.reserve(std::size_t(frames));
        for (int i = 0; i < frames; ++i) {
            const double u = double(i) / double(frames - 1);
            const double sec = u * durationSeconds;
            // Strictly monotonically decreasing descent speed (s = (1-u)^1.25 -> smooth 0 m/s landing at Ctrl+6).
            const double s = std::pow(std::max(0.0, 1.0 - u), 1.25);
            const double alt = (i + 1 == frames) ? 0.0 : dKnee * (std::pow((dStart + dKnee) / dKnee, s) - 1.0);
            const double back = alt * 0.34 * smooth01(0.0, 0.72, 1.0 - u);
            Vec eye = endEye + up * alt - horizFwd * back;
            if (i + 1 < frames) {
                const Vec dir = unit(eye);
                const double surfR = length(planet_.surface(dir)) + 19.0;
                if (length(eye) < surfR) eye = dir * surfR;
            } else {
                eye = endEye;
            }
            const Vec downDir = unit(endEye - eye, up * -1.0);
            const double pitchW = smooth01(0.42, 0.94, u);
            const Vec fwd = (i + 1 == frames) ? endFwd : unit(downDir * (1.0 - pitchW) + endFwd * pitchW, endFwd);
            poses.push_back({sec, u, eye, fwd});
        }
        return poses;
    }

    void applyTrajectoryPose(double seconds) {
        const auto& poses = trajectory_.poses;
        if (poses.empty()) return;
        Vec eye = poses.front().eye, fwd = poses.front().forward;
        if (poses.size() > 1) {
            if (seconds <= poses.front().seconds) {
                eye = poses.front().eye; fwd = poses.front().forward;
            } else if (seconds >= poses.back().seconds) {
                eye = poses.back().eye; fwd = poses.back().forward;
            } else {
                const auto next = std::lower_bound(poses.begin(), poses.end(), seconds,
                    [](const FlightPose& p, double t) { return p.seconds < t; });
                const auto& a = *std::prev(next);
                const auto& b = *next;
                const double span = std::max(1e-9, b.seconds - a.seconds);
                const double t = std::clamp((seconds - a.seconds) / span, 0.0, 1.0);
                eye = a.eye + (b.eye - a.eye) * t;
                fwd = unit(a.forward + (b.forward - a.forward) * t, b.forward);
            }
        }
        flight_.reset(eye, fwd, unit(eye));
    }

    static std::filesystem::path trajectoryDirectory() {
        for (const char* base : {"assets", "../assets", "../../assets"}) {
            if (std::filesystem::exists(base) && std::filesystem::is_directory(base)) {
                return std::filesystem::path(base) / "trajectories";
            }
        }
        return std::filesystem::path("assets") / "trajectories";
    }

    static std::wstring defaultTrajectoryName() {
        SYSTEMTIME st{};
        GetLocalTime(&st);
        wchar_t buf[64]{};
        std::swprintf(buf, std::size(buf), L"rec_%04u%02u%02u_%02u%02u%02u",
                      st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond);
        return buf;
    }

    static std::wstring sanitizeTrajectoryName(const std::wstring& raw) {
        std::wstring clean;
        for (wchar_t ch : raw) {
            if ((ch >= L'a' && ch <= L'z') || (ch >= L'A' && ch <= L'Z') || (ch >= L'0' && ch <= L'9') ||
                ch == L'_' || ch == L'-' || ch == L'.') clean.push_back(ch);
            else if (ch == L' ') clean.push_back(L'_');
        }
        while (!clean.empty() && (clean.front() == L'.' || clean.front() == L' ')) clean.erase(clean.begin());
        while (!clean.empty() && clean.back() == L'.') clean.pop_back();
        if (clean.empty()) clean = defaultTrajectoryName();
        if (clean.size() < 4 || clean.substr(clean.size() - 4) != L".csv") clean += L".csv";
        return clean;
    }

    std::vector<TrajectoryEntry> listSavedTrajectories() const {
        std::vector<TrajectoryEntry> out;
        const auto dir = trajectoryDirectory();
        if (!std::filesystem::exists(dir) || !std::filesystem::is_directory(dir)) return out;
        for (const auto& item : std::filesystem::directory_iterator(dir)) {
            if (!item.is_regular_file() || item.path().extension() != L".csv") continue;
            try {
                const auto poses = readFlightPoses(item.path());
                if (poses.empty()) continue;
                TrajectoryEntry e;
                e.path = item.path();
                e.name = item.path().filename().wstring();
                e.durationSeconds = poses.back().seconds;
                e.frameCount = poses.size();
                e.startAltKm = std::max(0.0, (length(poses.front().eye) - planetRadius) * 0.001);
                e.endAltKm = std::max(0.0, (length(poses.back().eye) - planetRadius) * 0.001);
                out.push_back(std::move(e));
            } catch (...) {}
        }
        std::sort(out.begin(), out.end(), [](const TrajectoryEntry& a, const TrajectoryEntry& b) {
            return a.name < b.name;
        });
        return out;
    }

    void startRecordingTrajectory() {
        trajectory_.active = false;
        trajectory_.paused = false;
        recorder_ = {};
        recorder_.active = true;
        const Camera cur = camera();
        recorder_.poses.push_back({0.0, 0.0, cur.eye, unit(cur.forward)});
        recorder_.nextSample = 1.0 / 30.0;
        trajectoryNotice_ = L"Recording camera trajectory... (Ctrl+R to stop & save)";
        repaintButtons();
        updateFooter();
    }

    void recordTrajectorySample(const Camera& cur, double stepDt) {
        if (!recorder_.active) return;
        recorder_.elapsed += stepDt;
        if (recorder_.elapsed >= recorder_.nextSample) {
            recorder_.poses.push_back({recorder_.elapsed, 0.0, cur.eye, unit(cur.forward)});
            recorder_.nextSample = recorder_.elapsed + (1.0 / 30.0);
        }
    }

    void stopAndSaveRecording(const std::wstring& requestedName = {}) {
        if (!recorder_.active) return;
        const Camera cur = camera();
        if (recorder_.poses.empty() || recorder_.elapsed > recorder_.poses.back().seconds + 1e-4) {
            recorder_.poses.push_back({std::max(recorder_.elapsed, recorder_.poses.empty() ? 0.0 : recorder_.poses.back().seconds + 1e-3),
                                       1.0, cur.eye, unit(cur.forward)});
        }
        recorder_.active = false;
        const std::size_t n = recorder_.poses.size();
        if (n >= 2) {
            const double total = std::max(1e-6, recorder_.poses.back().seconds);
            for (std::size_t i = 0; i < n; ++i) {
                recorder_.poses[i].progress = (i + 1 == n) ? 1.0 : std::clamp(recorder_.poses[i].seconds / total, 0.0, 0.999999);
                if (i > 0 && recorder_.poses[i].progress <= recorder_.poses[i - 1].progress) {
                    recorder_.poses[i].progress = std::min(1.0, recorder_.poses[i - 1].progress + 1e-6);
                }
            }
            recorder_.poses.front().progress = 0.0;
            recorder_.poses.back().progress = 1.0;
            const auto fileName = sanitizeTrajectoryName(requestedName);
            const auto outPath = trajectoryDirectory() / fileName;
            try {
                saveFlightPoses(outPath, recorder_.poses);
                wchar_t msg[256]{};
                std::swprintf(msg, std::size(msg), L"Saved trajectory '%ls' (%.1f s, %zu frames)",
                              fileName.c_str(), total, n);
                trajectoryNotice_ = msg;
            } catch (const std::exception& e) {
                MessageBoxA(window_, e.what(), "Save camera trajectory", MB_OK | MB_ICONERROR);
            }
        } else {
            trajectoryNotice_ = L"Recording cancelled (too short).";
        }
        recorder_.poses.clear();
        repaintButtons();
        updateFooter();
    }

    void startTrajectory(std::vector<FlightPose> poses, Vec anchorGround, std::wstring name = {}) {
        if (poses.empty()) return;
        if (recorder_.active) recorder_.active = false;
        detachWolf(false);
        detachInvoker();
        invokers_[selected_] = invokerLodSources_[selected_] = anchorGround;
        invokerGround_[selected_] = {};
        invokerRoutes_[selected_].reset(anchorGround, int(selected_));
        returning_[selected_] = false;
        freeView_ = true;
        trajectory_.poses = std::move(poses);
        trajectory_.elapsed = 0.0;
        trajectory_.duration = std::max(0.0, trajectory_.poses.back().seconds);
        trajectory_.active = true;
        trajectory_.paused = false;
        trajectory_.name = std::move(name);
        trajectoryNotice_.clear();
        applyTrajectoryPose(0.0);
        renderer_->resetTemporalHistory();
        requestTerrainUpdate(flight_.position());
        repaintButtons();
        updateFooter();
    }

    void advanceTrajectory(double stepDt) {
        if (!trajectory_.active) return;
        if (!trajectory_.paused) trajectory_.elapsed += stepDt;
        if (trajectory_.elapsed >= trajectory_.duration) {
            applyTrajectoryPose(trajectory_.duration);
            trajectory_.active = false;
            trajectory_.paused = false;
            repaintButtons();
            updateFooter();
            return;
        }
        applyTrajectoryPose(trajectory_.elapsed);
    }

    void toggleOrbitToCtrl6Trajectory() {
        if (trajectory_.active) {
            trajectory_.active = false;
            trajectory_.paused = false;
            repaintButtons();
            updateFooter();
            return;
        }
        if (opts_.terrain != TerrainPreset::Ecology) return;
        std::vector<FlightPose> poses;
        std::wstring label = L"orbit_to_ctrl6_60s.csv";
        const auto primary = trajectoryDirectory() / "orbit_to_ctrl6_60s.csv";
        if (std::filesystem::exists(primary)) {
            try { poses = readFlightPoses(primary); } catch (...) {}
        }
        if (poses.empty()) poses = orbitToCtrl6Trajectory(60.0, 30.0);
        const Vec anchor = planet_.surface(unit(poses.back().eye));
        startTrajectory(std::move(poses), anchor, label);
    }

    void openTrajectoryManager() {
        for (;;) {
            const auto dir = trajectoryDirectory();
            const auto entries = listSavedTrajectories();
            const auto res = showTrajectoryDialog(
                window_, entries, dir, trajectory_.active, recorder_.active,
                recorder_.elapsed, recorder_.poses.size(), defaultTrajectoryName(),
                opts_.terrain == TerrainPreset::Ecology);
            if (res.action == TrajectoryDialogAction::None) break;
            if (res.action == TrajectoryDialogAction::Play && !res.selectedPath.empty()) {
                try {
                    auto poses = readFlightPoses(res.selectedPath);
                    const Vec anchor = planet_.surface(unit(poses.back().eye));
                    startTrajectory(std::move(poses), anchor, res.selectedPath.filename().wstring());
                } catch (const std::exception& e) {
                    MessageBoxA(window_, e.what(), "Play camera trajectory", MB_OK | MB_ICONERROR);
                }
                break;
            }
            if (res.action == TrajectoryDialogAction::StopPlayback) {
                trajectory_.active = false;
                trajectory_.paused = false;
                repaintButtons();
                updateFooter();
                break;
            }
            if (res.action == TrajectoryDialogAction::StartRecording) {
                startRecordingTrajectory();
                break;
            }
            if (res.action == TrajectoryDialogAction::StopAndSaveRecording) {
                stopAndSaveRecording(res.saveName);
                continue; // Reopen manager so the newly saved trajectory is immediately visible!
            }
            if (res.action == TrajectoryDialogAction::GenerateOrbitToCtrl6 && opts_.terrain == TerrainPreset::Ecology) {
                try {
                    const auto outPath = dir / "orbit_to_ctrl6_60s.csv";
                    saveFlightPoses(outPath, orbitToCtrl6Trajectory(60.0, 30.0));
                    trajectoryNotice_ = L"Generated 'orbit_to_ctrl6_60s.csv' (60.0 s, 1801 frames)";
                    updateFooter();
                } catch (const std::exception& e) {
                    MessageBoxA(window_, e.what(), "Generate trajectory", MB_OK | MB_ICONERROR);
                }
                continue; // Reopen manager to show the newly generated preset in the list!
            }
            if (res.action == TrajectoryDialogAction::Delete && !res.selectedPath.empty()) {
                std::error_code ec;
                std::filesystem::remove(res.selectedPath, ec);
                if (!ec) trajectoryNotice_ = L"Deleted '" + res.selectedPath.filename().wstring() + L"'";
                updateFooter();
                continue;
            }
            break;
        }
    }

    int exportFlight() {
        const auto& options=opts_.flightExport;
        const int frameCount=int(std::llround(options.seconds*options.fps));
        if (frameCount<1) throw std::invalid_argument("Flight duration must cover at least one frame");
        std::filesystem::create_directories(opts_.captures);
        for (const auto& entry : std::filesystem::directory_iterator(opts_.captures)) {
            const auto filename=entry.path().filename().wstring();
            if (filename==L"flight.json" || filename==L"trajectory.csv" ||
                (filename.rfind(L"frame-",0)==0 && entry.path().extension()==L".png"))
                throw std::runtime_error("The flight output directory already contains a frame sequence");
        }
        std::function<Camera(double)> path;
        Vec ground;
        switch (options.route) {
        case FlightRoute::Forest:
            if (!ecology_) throw std::invalid_argument("Forest flight requires ecology objects");
            std::tie(path,ground)=forestFlightPath();
            break;
        case FlightRoute::Alpine: std::tie(path,ground)=alpineFlightPath(); break;
        case FlightRoute::Cloud:
            path=[this](double t) { return cloudFlightCamera(t); };
            ground=planet_.surface(unit(cloudFlightTarget(opts_.render)));
            break;
        }
        const auto poses=options.trajectory.empty()?std::vector<FlightPose>{}:readFlightPoses(options.trajectory);
        renderer_->setCaptureResolution(options.width,options.height);
        renderer_->setFramePipelining(false);
        const auto viewAt=[&](double progress,double time) {
            auto view=path(progress);
            if (!poses.empty()) {
                const auto next=std::lower_bound(poses.begin(),poses.end(),progress,
                    [](const FlightPose& pose,double t){return pose.progress<t;});
                if (next==poses.begin() || poses.size()==1) {
                    view.eye=poses.front().eye;
                    view.forward=poses.front().forward;
                } else {
                    const auto& a=*std::prev(next);
                    const auto& b=*next;
                    const double t=(progress-a.progress)/(b.progress-a.progress);
                    view.eye=a.eye+(b.eye-a.eye)*t;
                    view.forward=unit(a.forward+(b.forward-a.forward)*t);
                }
                view.right=unit(cross(view.forward,unit(view.eye)),view.right);
                view.up=cross(view.right,view.forward);
            }
            view.timeSeconds=time;
            view.foliageTime=float(time);
            view.settings.vsyncEnabled=false;
            return view;
        };
        const auto first=viewAt(0,0);
        if (!poses.empty()) ground=planet_.surface(unit(first.eye));
        moveEcologyView(first,ground);
        updateTerrain(false);
        if (first.settings.cloudsEnabled && first.settings.cloudSeaStrength>0)
            settleCloudWeather(first);
        if (options.route==FlightRoute::Forest) {
            const auto start=Clock::now();
            while (!ecology_->snapshot() || ecology_->pending()) {
                drawTerrain(first,{});
                if (milliseconds(start)>30000) throw std::runtime_error("Flight ecology streaming timed out");
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
            }
            const auto ready=Clock::now();
            // Resolve the first tile fade before recording, then advance wind and
            // camera animation on the export clock regardless of encode speed.
            while (milliseconds(ready)<1000*(ecologyFadeSeconds+.22)) {
                drawTerrain(first,{});
                std::this_thread::sleep_for(std::chrono::milliseconds(35));
            }
        }
        for (int warmup=0;warmup<18;++warmup) drawTerrain(first,{});
        auto terrainEye=first.eye;
        std::ofstream trajectory(opts_.captures/"trajectory.csv");
        trajectory.exceptions(std::ios::badbit|std::ios::failbit);
        trajectory<<std::setprecision(17)<<"frame,seconds,route_progress,eye_x_m,eye_y_m,eye_z_m,forward_x,forward_y,forward_z\n";
        for (int i=0;i<frameCount;++i) {
            const double progress=frameCount==1?0:double(i)/(frameCount-1);
            const double time=double(i)/options.fps;
            const auto view=viewAt(progress,time);
            if (options.route==FlightRoute::Alpine && length(view.eye-terrainEye)>=240) {
                flight_.reset(view.eye,view.forward,unit(view.eye));
                updateTerrain(false);
                terrainEye=view.eye;
            }
            std::ostringstream filename;
            filename<<"frame-"<<std::setw(6)<<std::setfill('0')<<i<<".png";
            drawTerrain(view,{},opts_.captures/filename.str());
            trajectory<<i<<','<<time<<','<<progress<<','<<view.eye.x<<','<<view.eye.y<<','<<view.eye.z
                      <<','<<view.forward.x<<','<<view.forward.y<<','<<view.forward.z<<'\n';
            if (i%30==0) trajectory.flush();
        }
        trajectory.close();
        std::ofstream manifest(opts_.captures/"flight.json");
        manifest.exceptions(std::ios::badbit|std::ios::failbit);
        manifest<<std::setprecision(17)<<"{\n"
                <<"  \"route\": \""<<flightRouteNames[unsigned(options.route)]<<"\",\n"
                <<"  \"format\": \"png\",\n"
                <<"  \"pattern\": \"frame-%06d.png\",\n"
                <<"  \"width\": "<<options.width<<",\n"
                <<"  \"height\": "<<options.height<<",\n"
                <<"  \"fps\": "<<options.fps<<",\n"
                <<"  \"frames\": "<<frameCount<<",\n"
                <<"  \"duration_seconds\": "<<frameCount/options.fps<<"\n}\n";
        return 0;
    }

    Vec cloudFlightTarget(const RenderSettings& settings) const {
        // A daylit weather front in the default seed. A fixed planet-space
        // target makes the descent and ascent directly comparable.
        const Vec direction = unit(Vec{0.35485, -0.61883, 0.70081});
        return direction * (planetRadius + (settings.cloudBaseKm + settings.cloudThicknessKm * 0.45) * 1000);
    }

    Camera cloudFlightCamera(double progress) const {
        Camera view = camera();
        view.settings.cloudsEnabled = true;
        // Travel along the same line of sight on both legs so the frames can
        // be compared at matching camera positions.
        const double leg = 1 - std::abs(2 * progress - 1);
        const double eased = leg * leg * (3 - 2 * leg);
        const double distance = 900 * std::pow(4e6 / 900, 1 - eased);
        const Vec target = cloudFlightTarget(view.settings);
        const Vec normal = unit(target);
        const Vec offset = unit(normal * 0.77 + frameAt(normal)[0] * 0.64);
        view.eye = target + offset * distance;
        view.forward = offset * -1;
        view.right = unit(cross(view.forward, normal));
        view.up = cross(view.right, view.forward);
        view.nearPlane = std::max(0.3, distance * 0.0001);
        view.timeSeconds = 0;
        return view;
    }

    int replayCloudFlight() {
        auto start = Clock::now();
        for (;;) {
            MSG message{};
            while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE)) {
                if (message.message == WM_QUIT || (message.message == WM_KEYDOWN && message.wParam == VK_ESCAPE)) return 0;
                TranslateMessage(&message);
                DispatchMessageW(&message);
            }
            if (closed_) return 0;
            const double progress = std::chrono::duration<double>(Clock::now() - start).count() / 16;
            auto view = cloudFlightCamera(std::min(1.0, progress));
            view.timeSeconds = std::min(1.0, progress) * 16;
            drawTerrain(view, {});
            if (progress >= 1) return 0;
        }
    }

    CloudWeatherInfo settleCloudWeather(const Camera& view) {
        const auto start=Clock::now();
        for (;;) {
            const auto info=renderer_->cloudWeatherInfo(view.terrain,view.cloudWeatherSeed);
            if (info && info->visibility>=1) return *info;
            renderer_->draw(view,{});
            if (milliseconds(start)>15000) throw std::runtime_error("Planetary weather texture did not become ready");
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }
    }

    int captureCloudSeas() {
        std::filesystem::create_directories(opts_.captures);
        renderer_->clearTerrain();
        renderer_->setClipmapLines({});
        renderer_->setCaptureResolution(1280,720);
        renderer_->enableCloudGpuTiming();
        std::ofstream report(opts_.captures/"weather-systems.csv");
        report << "planet,weather_seed,weather_generation_ms,center_x,center_y,center_z\n";
        std::ofstream timing(opts_.captures/"cloud-sea-timing.csv");
        timing << "view,frame,integration_ms,reconstruction_ms,total_gpu_ms\n";
        const auto record=[&](const std::string& name,int frame) {
            const auto cloud=renderer_->cloudGpuTiming();
            timing << name << ',' << frame << ',' << cloud.integrationMs << ',' << cloud.reconstructionMs
                   << ',' << renderer_->materialGpuTiming().totalMs << '\n';
        };
        auto view=camera();
        view.settings.shadowsEnabled=false;
        view.settings.cloudsEnabled=true;
        view.settings.taaEnabled=false;
        view.timeSeconds=0;
        view.sunDirection=unit(Vec{.45,.25,.86});
        const auto look=[&](Vec eye,Vec target,Vec radial) {
            view.eye=eye;
            view.forward=unit(target-eye);
            view.right=unit(cross(view.forward,radial),frameAt(radial)[0]);
            view.up=cross(view.right,view.forward);
            view.nearPlane=std::max(.5,length(target-eye)*.00010);
        };
        const auto fixed=[&](const std::string& name) {
            renderer_->resetTemporalHistory();
            for (int i=0;i<16;++i) renderer_->draw(view,{});
            for (int i=0;i<48;++i) { renderer_->draw(view,{}); record(name,i); }
            renderer_->draw(view,{},opts_.captures/(name+".bmp"),true);
        };
        const auto seed=view.cloudWeatherSeed;
        constexpr std::array names{"classic","mars","volcanic","ecology"};
        for (const auto preset:terrainPresets) {
            view.terrain=preset;
            const auto defaults=defaultRenderSettings(preset);
            for (const auto field:terrainRenderFields) view.settings.*field=defaults.*field;
            auto info=settleCloudWeather(view);
            const auto name=std::string(names[unsigned(preset)]);
            const Vec up=info.denseRegion;
            report << name << ',' << seed << ',' << info.generationMs << ',' << up.x << ',' << up.y << ',' << up.z << '\n';
            const Vec root=up*(planetRadius+1000*(view.settings.cloudBaseKm+view.settings.cloudThicknessKm*.58));
            const auto basis=frameAt(up);
            const Vec side=unit(basis[0]*.84+basis[1]*.54);
            look(root+up*1350000+side*780000,root,up);
            view.sunDirection=unit(Vec{.45,.25,.86});
            fixed(name+"-orbit");
            const Vec orbitEye=view.eye;
            const Vec midEye=root+side*27500+up*(1650+view.settings.cloudThicknessKm*460);
            const Vec sideSun=unit(up*.47+unit(cross(up,side))*.79+side*.24);
            view.sunDirection=sideSun;
            look(midEye,root,up);
            fixed(name+"-mid");
            if (preset==TerrainPreset::Mars) {
                view.settings.renderDebug=RenderDebug::CloudSteps;
                renderer_->draw(view,{},opts_.captures/"mars-mid-cloud-steps.bmp");
                view.settings.renderDebug=RenderDebug::Off;
            }
            if (preset!=TerrainPreset::Ecology) continue;

            look(orbitEye,root,up);
            view.sunDirection=unit(Vec{.45,.25,.86});
            const double detail=view.settings.cloudDetailStrength;
            view.settings.cloudDetailStrength=0;
            fixed(name+"-orbit-no-detail");
            view.settings.cloudDetailStrength=detail;
            const double strength=view.settings.cloudSeaStrength;
            view.settings.cloudSeaStrength=0;
            fixed(name+"-orbit-legacy");
            view.settings.cloudSeaStrength=strength;

            view.settings.taaEnabled=true;
            view.sunDirection=sideSun;
            renderer_->resetTemporalHistory();
            for (int i=0;i<60;++i) {
                const double t=i/59.0;
                look(root+(midEye-root)*std::pow(.023,t),root-side*430,up);
                renderer_->draw(view,{});
                record("ecology-crossing",i);
                if (i%12==0 || i==59)
                    renderer_->draw(view,{},opts_.captures/("ecology-crossing-"+std::to_string(i)+".bmp"),true);
            }
            view.settings.taaEnabled=false;
            look(orbitEye,root,up);
            view.sunDirection=unit(Vec{.45,.25,.86});
            view.cloudWeatherSeed=seed^0xa0761d6478bd642full;
            info=settleCloudWeather(view);
            report << "ecology-alt," << view.cloudWeatherSeed << ',' << info.generationMs << ',' << info.denseRegion.x
                   << ',' << info.denseRegion.y << ',' << info.denseRegion.z << '\n';
            fixed("ecology-orbit-alt-seed");
        }
        return 0;
    }

    int captureCloudFlight() {
        SetWindowPos(window_, nullptr, 0, 0, 1100, 800, SWP_NOMOVE | SWP_NOZORDER);
        renderer_->setClipmapLines({});
        renderer_->clearTerrain();
        modelRenderPages_.clear();
        renderer_->enableCloudGpuTiming();
        std::ofstream measurements(opts_.captures / "cloud-flight.csv");
        measurements.exceptions(std::ios::badbit | std::ios::failbit);
        measurements << "mode,frame,phase,distance_m,integration_ms,reconstruction_ms\n";
        constexpr int orbitFrames = 16, flightFrames = 193;
        const auto route = [&](const char* mode, const auto& configure) {
            renderer_->resetTemporalHistory();
            const auto viewAt = [&](double progress) {
                Camera view = cloudFlightCamera(progress);
                view.settings.shadowsEnabled = false;
                view.settings.cloudStormStrength=0;
                view.settings.taaCutDistanceKm = 2000; // The recorded orbit leg advances in large, continuous increments.
                configure(view.settings);
                return view;
            };
            for (int i = 0; i < 24; ++i) renderer_->draw(viewAt(0), {});
            for (int i = 0; i < orbitFrames + flightFrames; ++i) {
                const bool orbit = i < orbitFrames;
                const double progress = orbit ? 0 : double(i - orbitFrames) / (flightFrames - 1);
                const auto view = viewAt(progress);
                const auto stem = std::string(mode) + "-" + std::to_string(i);
                renderer_->draw(view, {}, opts_.captures / (stem + ".bmp"));
                const auto timing = renderer_->cloudGpuTiming();
                const double distance = length(view.eye - cloudFlightTarget(view.settings));
                measurements << mode << ',' << i << ',' << (orbit ? "orbit" : progress <= 0.5 ? "descent" : "ascent") << ','
                             << distance << ',' << timing.integrationMs << ',' << timing.reconstructionMs << '\n';
            }
        };
        route("detail-off", [](RenderSettings& settings) { settings.cloudDetailStrength = 0; });
        route("enhanced", [](RenderSettings&) {});
        route("full", [](RenderSettings& settings) { settings.taaEnabled = false; settings.cloudTemporalEnabled = false; });
        route("full-detail-off", [](RenderSettings& settings) {
            settings.taaEnabled = false; settings.cloudTemporalEnabled = false; settings.cloudDetailStrength = 0;
        });
        route("shadow-off", [](RenderSettings& settings) { settings.cloudSelfShadowStrength = 0; });
        Camera view = cloudFlightCamera(0.5);
        view.settings.shadowsEnabled = false;
        view.settings.cloudStormStrength=0;
        renderer_->resetTemporalHistory();
        for (int i = 0; i < 24; ++i) renderer_->draw(view, {});
        for (int i = 0; i < orbitFrames; ++i)
            renderer_->draw(view, {}, opts_.captures / ("inside-" + std::to_string(i) + ".bmp"));
        view.settings.taaEnabled = false;
        for (int i = 0; i < 2; ++i) {
            view.sunDirection = i == 0 ? Vec{0.45, 0.25, 0.86} : Vec{-0.70, 0.25, 0.68};
            const auto stem = "sun-" + std::to_string(i);
            renderer_->draw(view, {}, opts_.captures / (stem + "-on.bmp"), true);
            Camera clear = view; clear.settings.cloudSelfShadowStrength = 0;
            renderer_->draw(clear, {}, opts_.captures / (stem + "-off.bmp"), true);
        }
        std::ofstream report(opts_.captures / "cloud-flight.txt");
        RECT viewport{};
        GetClientRect(viewport_, &viewport);
        report << "renderer=" << (renderer_->isWarp() ? "WARP" : "hardware") << "\norbit_frames=" << orbitFrames
               << "\nflight_frames=" << flightFrames << "\ncoverage=" << opts_.render.cloudCoverage
               << "\nviewport=" << viewport.right << 'x' << viewport.bottom << '\n';
        return 0;
    }

    void setLod0Cells(std::uint32_t cells) {
        world_->setLod0Cells(cells);
        lod0Cells_ = cells;
        updateFooter();
    }

    int captureLodRanges() {
        std::filesystem::create_directories(opts_.captures);
        paused_ = true;
        lodTint_ = true;
        opts_.render.cloudsEnabled = opts_.render.atmosphereEnabled = opts_.render.shadowsEnabled = false;
        opts_.render.taaEnabled = false;
        const auto baseCells = world_->lod0Cells(), expandedCells = baseCells * 2;
        if (!validLod0Cells(expandedCells)) throw std::runtime_error("Capture range is too large to double");
        const auto rangeView = [&] {
            auto view = camera();
            if (world_->clipmapEnabled()) return view;
            const Vec target = invokerLodSources_.front(), up = unit(target);
            const auto axes = frameAt(up);
            view.eye = target + (up + axes[0] * 0.25 + axes[1] * 0.16) * (baseCells * world_->voxelDensity() * 3.5);
            view.forward = unit(target - view.eye);
            view.right = unit(cross(view.forward, up));
            view.up = cross(view.right, view.forward);
            view.sunDirection = unit(up + view.right * 0.4);
            view.nearPlane = 0.1;
            return view;
        };
        buildObjects();
        drawTerrain(rangeView(), objects_, opts_.captures / "lod-range-before.bmp", true);
        const auto before = world_->lodCounts();
        std::ofstream report(opts_.captures / "lod-range-validation.txt");
        report << "clipmap=" << world_->clipmapEnabled() << '\n';
        const auto record = [&](const char* stage) {
            updateFooter();
            report << stage << "_cells_per_edge=" << world_->lod0Cells() << '\n'
                   << stage << "_spacing_m=" << world_->voxelDensity() << '\n'
                   << stage << "_nominal_side_m=" << world_->lod0Cells() * world_->voxelDensity() << '\n';
            if (world_->clipmapEnabled()) {
                const auto& box = world_->clipmapWindows().front().box;
                report << stage << "_window_side_m=" << box.hi.x - box.lo.x << '\n';
            }
            report << stage << "_counts=";
            for (const auto count : world_->lodCounts()) report << count << ',';
            const int bytes = WideCharToMultiByte(CP_UTF8, 0, status_.data(), int(status_.size()), nullptr, 0, nullptr, nullptr);
            std::string text(std::size_t(bytes), '\0');
            WideCharToMultiByte(CP_UTF8, 0, status_.data(), int(status_.size()), text.data(), bytes, nullptr, nullptr);
            report << '\n' << stage << "_status=" << text << '\n';
        };
        record("before");
        const auto replace = [&](std::uint32_t cells) {
            setLod0Cells(cells);
            if (!world_->requestUpdate(invokerLodSources_, true, camera().eye, true))
                throw std::runtime_error("LOD range capture could not schedule the update");
            if (cells == expandedCells) {
                if (world_->lodCounts() != before || world_->lod0Cells() != baseCells)
                    throw std::runtime_error("Pending LOD range was published before GPU upload");
                record("pending");
                drawTerrain(rangeView(), objects_, opts_.captures / "lod-range-pending.bmp", true);
            }
            const auto start = Clock::now();
            for (;;) {
                if (const auto stats = world_->pollUpdate([&] { return stagePreparedTerrain(false); })) {
                    applyTerrain(*stats, false);
                    report << "update_" << cells << "_ms=" << stats->updateMs << '\n';
                    break;
                }
                if (milliseconds(start) > 120000) throw std::runtime_error("LOD range publication timed out");
                drawTerrain(camera(), objects_); // Executes staged GPU copies, as in the interactive loop.
            }
            if (world_->lod0Cells() != cells || !renderer_->terrainUploadsReady())
                throw std::runtime_error("LOD range did not publish together with its GPU meshes");
        };
        replace(expandedCells);
        if (world_->lodCounts()[0] <= before[0]) throw std::runtime_error("Expanded cell range did not expand resident LOD0 blocks");
        record("expanded");
        drawTerrain(rangeView(), objects_, opts_.captures / "lod-range-expanded.bmp", true);
        replace(baseCells);
        if (world_->lodCounts() != before) throw std::runtime_error("Original cell range did not restore resident block counts");
        record("restored");
        drawTerrain(rangeView(), objects_, opts_.captures / "lod-range-restored.bmp", true);
        report << "scenarios=passed\n";
        return 0;
    }

    #include "viewer_materials.inl"
    #include "viewer_surfaces.inl"
    #include "viewer_cloud_grazing.inl"

    int captureShadows() {
        std::filesystem::create_directories(opts_.captures);
        renderer_->setCaptureResolution(opts_.flightExport.width, opts_.flightExport.height);
        SetWindowPos(window_, nullptr, 0, 0, 1280, 800, SWP_NOMOVE | SWP_NOZORDER);
        renderer_->setClipmapLines({});
        surface_ = controlling_ = true; freeView_ = false;
        buildObjects();
        Camera local = camera();
        local.settings.shadowResolution = 2048;
        local.settings.taaEnabled = false;
        local.settings.shadowNearDistanceM = 4096;
        drawTerrain(local, objects_, opts_.captures / "shadow-terrain-wide.bmp", true);
        local.settings.shadowNearDistanceM = RenderSettings{}.shadowNearDistanceM;
        drawTerrain(local, objects_, opts_.captures / "shadow-terrain-near.bmp", true);
        local.settings.taaEnabled = true;
        renderer_->resetTemporalHistory();
        for (int frame = 0; frame < 48; ++frame) drawTerrain(local, objects_);
        drawTerrain(local, objects_, opts_.captures / "shadow-terrain-near-taa.bmp", true);
        const Vec origin{0,0,planetRadius};
        std::vector<Vertex> ground, objects;
        Shape floor = sampleShape(3, {0,0,1}); floor.size = {150,150,0.1};
        appendBox(ground, floor, origin - Vec{0,0,0.1}, color({0.7,0.7,0.7}, 254));
        appendBeacon(objects, origin + Vec{-3,0,0}, 1, true);
        appendBox(objects, sampleShape(3, {0,0,1}), origin + Vec{0,0,1}, color({0.8,0.35,0.12}, 254));
        appendRound(objects, sampleShape(2, {0,0,1}), origin + Vec{3,0,1}, color({0.15,0.6,0.75}, 254));
        renderer_->setTerrain(ground);
        Camera view{};
        view.settings.vsyncEnabled = opts_.render.vsyncEnabled;
        view.eye = origin + Vec{5,-12,7};
        view.forward = unit(origin + Vec{0,0,0.7} - view.eye);
        view.right = unit(cross(view.forward, {0,0,1})); view.up = cross(view.right, view.forward);
        view.nearPlane = 0.05; view.farPlane = 20 * planetRadius;
        view.settings.atmosphereEnabled = view.settings.cloudsEnabled = view.settings.taaEnabled = false;
        const auto capture = [&](const std::string& name, Camera camera) {
            drawTerrain(camera, objects, opts_.captures / ("shadow-" + name + ".bmp"), true);
        };
        for (int edge : shadowResolutions) {
            view.settings.shadowResolution = edge;
            view.settings.shadowNearDistanceM = 4096;
            capture("wide-" + std::to_string(edge), view);
            view.settings.shadowNearDistanceM = RenderSettings{}.shadowNearDistanceM;
            capture("near-" + std::to_string(edge), view);
            auto off = view; off.settings.shadowsEnabled = false;
            capture("off-" + std::to_string(edge), off);
        }
        view.settings.shadowResolution = 2048;
        capture("precision-base", view);
        const Vec translation{1e12,-1e12,1e12};
        const auto baseGround = ground, baseObjects = objects;
        for (auto& vertex : ground) vertex.position = vertex.position + translation;
        for (auto& vertex : objects) vertex.position = vertex.position + translation;
        renderer_->setTerrain(ground);
        Camera translated = view; translated.eye = translated.eye + translation; translated.planetCenter = translation;
        capture("precision-translated", translated);
        ground = baseGround; objects = baseObjects;
        renderer_->setTerrain(ground);
        view.settings.taaEnabled = true;
        renderer_->resetTemporalHistory();
        for (int frame = 0; frame < 48; ++frame) drawTerrain(view, objects);
        capture("near-2048-taa", view);
        std::ofstream report(opts_.captures / "shadow-validation.txt");
        report << "renderer=" << (renderer_->isWarp() ? "WARP" : "hardware")
               << "\nbox_dimensions_m=1,1,2\ncapsule_dimensions_m=1,1,2\nbeacon_dimensions_m=1,1,2"
               << "\nnear_range_m=" << RenderSettings{}.shadowNearDistanceM
               << "\nwide_range_m=4096\nfar_distance_cap_km=" << view.settings.shadowDistanceKm
               << "\nlog_split_weight=" << view.settings.shadowSplitBlend
               << "\nterrain=" << name(opts_.terrain) << "\nscenarios=15\n";
        return 0;
    }

    int captureStability() {
        std::filesystem::create_directories(opts_.captures);
        SetWindowPos(window_, nullptr, 0, 0, 960, 720, SWP_NOMOVE | SWP_NOZORDER);
        renderer_->setClipmapLines({});
        const auto sequence = [&](const std::string& name, const Camera& view) {
            renderer_->resetTemporalHistory();
            for (int frame = 0; frame < 64; ++frame) drawTerrain(view, {});
            for (int frame = 0; frame < 32; ++frame)
                drawTerrain(view, {}, opts_.captures / ("taa-stability-" + name + "-" + std::to_string(frame) + ".bmp"), true);
        };
        Camera orbit = camera();
        orbit.timeSeconds = 0;
        orbit.eye = Vec{0,-0.3,2.5} * planetRadius;
        orbit.forward = unit(orbit.eye * -1); orbit.right = unit(cross(orbit.forward, {0,1,0}));
        orbit.up = cross(orbit.right, orbit.forward); orbit.nearPlane = 10;
        orbit.settings = opts_.render;
        orbit.settings.shadowsEnabled = false;
        Camera clear = orbit; clear.settings.cloudsEnabled = false;
        sequence("clear", clear);
        Camera full = orbit; full.settings.cloudSampling = 0;
        sequence("orbit-full", full);
        sequence("orbit-checker", orbit);
        Camera horizon = orbit;
        horizon.eye = {0,0,planetRadius + 18000}; horizon.forward = unit(Vec{1,0,-0.14});
        horizon.right = {0,-1,0}; horizon.up = cross(horizon.right,horizon.forward); horizon.nearPlane = 0.3;
        horizon.settings.cloudCoverage = 0.75;
        sequence("horizon-checker", horizon);
        Camera quarter = horizon; quarter.settings.cloudSampling = 2;
        sequence("horizon-quarter", quarter);
        Camera noJitter = horizon; noJitter.settings.taaJitter = 0;
        sequence("horizon-no-projection-jitter", noJitter);
        Camera noRayJitter = horizon; noRayJitter.settings.cloudRayJitter = 0;
        sequence("horizon-no-ray-jitter", noRayJitter);
        return 0;
    }

    int captureTemporal() {
        std::filesystem::create_directories(opts_.captures);
        SetWindowPos(window_, nullptr, 0, 0, 1100, 800, SWP_NOMOVE | SWP_NOZORDER);
        renderer_->setClipmapLines({});
        const Vec origin{0, 0, planetRadius + 3000};
        std::vector<Vertex> floor;
        Shape tile = sampleShape(3, {0,0,1}); tile.size = {6, 6, 0.15};
        for (int y = -12; y <= 12; ++y) for (int x = -12; x <= 12; ++x)
            appendBox(floor, tile, origin + Vec{x * 12.0, y * 12.0, -0.15},
                      color(((x + y) & 1) ? Vec{0.045,0.045,0.045} : Vec{0.8,0.8,0.8}, 254));
        Shape slat = tile; slat.size = {0.12, 65, 0.3};
        const double angle = 0.47;
        slat.axes = {Vec{std::cos(angle),std::sin(angle),0}, Vec{-std::sin(angle),std::cos(angle),0}, Vec{0,0,1}};
        for (int i = -8; i <= 8; ++i) appendBox(floor, slat, origin + Vec{i * 5.0,0,0.3}, color({0.95,0.95,0.95},254));
        renderer_->setTerrain(floor);
        Camera view{};
        view.eye = origin + Vec{3,-150,95};
        view.forward = unit(origin - view.eye); view.right = unit(cross(view.forward, {0,0,1}));
        view.up = cross(view.right, view.forward); view.nearPlane = 0.3; view.farPlane = 100000;
        view.settings.cloudsEnabled = false; view.settings.atmosphereEnabled = false;
        view.settings.shadowsEnabled = false; view.settings.taaSharpen = 0;
        const auto capture = [&](const std::string& name, const Camera& camera, const std::vector<Vertex>& objects = std::vector<Vertex>{}) {
            drawTerrain(camera, objects, opts_.captures / (name + ".bmp"), true);
        };
        Camera off = view; off.settings.taaEnabled = false;
        capture("taa-off", off);
        renderer_->resetTemporalHistory();
        Camera reference = view; reference.settings.taaHistoryWeight = 0;
        for (int i = 0; i < 16; ++i) capture("taa-reference-" + std::to_string(i), reference);
        renderer_->resetTemporalHistory();
        for (int i = 0; i < 32; ++i) drawTerrain(view, {});
        capture("taa-static", view);
        if (!renderer_->diagnostics().temporalHistoryValid || renderer_->diagnostics().taaHistoryPixels < 1000)
            throw std::runtime_error("TAA did not accumulate a valid history");
        Shape moving = sampleShape(3, {0,0,1}); moving.size = {7,7,9};
        std::vector<Vertex> body;
        for (int frame = 0; frame < 24; ++frame) {
            body.clear();
            appendBox(body, moving, origin + Vec{-32 + frame * 2.8,0,9}, color({0.8,0.045,0.02},254));
            for (auto& vertex : body) vertex.motionId = 123;
            if (frame == 23) capture("taa-moving", view, body);
            else drawTerrain(view, body);
        }
        if (renderer_->diagnostics().movingObjectPixels < 100)
            throw std::runtime_error("Moving rigid-body vertices did not produce object motion vectors");
        capture("taa-moving-reference", off, body);
        renderer_->resetTemporalHistory();
        for (int frame = 0; frame < 16; ++frame) {
            Camera pan = view; pan.eye = pan.eye + Vec{frame * 0.6,0,0}; drawTerrain(pan, {});
            if (frame == 15) capture("taa-camera-pan", pan);
        }
        Camera cut = view; cut.eye = cut.eye + Vec{1000000,0,0};
        capture("taa-camera-cut", cut);
        if (renderer_->diagnostics().temporalHistoryValid) throw std::runtime_error("Camera cut retained stale TAA history");
        renderer_->resetTemporalHistory(); capture("taa-cut-reference", cut);
        for (int i = 0; i < 16; ++i) drawTerrain(view, {});
        SetWindowPos(window_, nullptr, 0, 0, 1200, 850, SWP_NOMOVE | SWP_NOZORDER);
        capture("taa-resized", view);
        if (renderer_->diagnostics().temporalHistoryValid) throw std::runtime_error("Resize retained stale TAA history");
        SetWindowPos(window_, nullptr, 0, 0, 1100, 800, SWP_NOMOVE | SWP_NOZORDER);
        // Rebase both camera and planet without a fictitious 1e12 m motion.
        // Binary-exact visible geometry isolates temporal reprojection from the
        // source-coordinate quantization of the subpixel diagonal slats at 1e12 m.
        std::vector<Vertex> precisionFloor, precisionBody;
        Shape exactTile = tile; exactTile.size.z = 0.125;
        for (int y = -12; y <= 12; ++y) for (int x = -12; x <= 12; ++x)
            appendBox(precisionFloor, exactTile, origin + Vec{x * 12.0,y * 12.0,-0.125},
                      color(((x + y) & 1) ? Vec{0.045,0.045,0.045} : Vec{0.8,0.8,0.8},254));
        appendBox(precisionBody, moving, origin + Vec{32,0,9}, color({0.8,0.045,0.02},254));
        for (auto& vertex : precisionBody) vertex.motionId = 123;
        renderer_->setTerrain(precisionFloor);
        for (int i = 0; i < 16; ++i) drawTerrain(view, precisionBody);
        capture("taa-precision-base", view, precisionBody);
        const Vec translation{1e12,-1e12,1e12};
        auto shiftedFloor = precisionFloor, shiftedBody = precisionBody;
        for (auto& vertex : shiftedFloor) vertex.position = vertex.position + translation;
        for (auto& vertex : shiftedBody) vertex.position = vertex.position + translation;
        renderer_->setTerrain(shiftedFloor);
        Camera shifted = view; shifted.eye = shifted.eye + translation; shifted.planetCenter = translation;
        for (int i = 0; i < 16; ++i) drawTerrain(shifted, shiftedBody);
        capture("taa-precision-translated", shifted, shiftedBody);

        rebuild();
        Camera clouds = camera();
        clouds.eye = Vec{0,-0.3,2.5} * planetRadius;
        clouds.forward = unit(clouds.eye * -1); clouds.right = unit(cross(clouds.forward,{0,1,0}));
        clouds.up = cross(clouds.right,clouds.forward); clouds.nearPlane = 10;
        clouds.settings.taaEnabled = true; clouds.settings.cloudsEnabled = true;
        clouds.settings.cloudTemporalEnabled = true; clouds.settings.taaSharpen = 0;
        std::array<std::uint64_t,3> steps{};
        for (int pattern = 0; pattern < 3; ++pattern) {
            clouds.settings.cloudSampling = pattern;
            renderer_->resetTemporalHistory();
            for (int i = 0; i < 32; ++i) drawTerrain(clouds, {});
            capture("taa-cloud-pattern-" + std::to_string(pattern), clouds);
            steps[std::size_t(pattern)] = renderer_->diagnostics().cloudRaySteps;
            if (pattern && renderer_->diagnostics().cloudSkippedPixels == 0)
                throw std::runtime_error("Sparse cloud sampling did not skip any raymarches");
        }
        clouds.settings.taaEnabled = false;
        capture("taa-cloud-no-taa", clouds);
        if (renderer_->diagnostics().cloudSkippedPixels || renderer_->diagnostics().cloudFallbackPixels)
            throw std::runtime_error("Disabling TAA left sparse cloud rendering enabled");
        clouds.settings.taaEnabled = true;
        capture("taa-cloud-reenabled", clouds);
        if (renderer_->diagnostics().temporalHistoryValid || renderer_->diagnostics().cloudSkippedPixels)
            throw std::runtime_error("Enabling TAA reused invalid cloud history");
        if (!steps[0] || steps[1] >= steps[0] * 0.75 || steps[2] >= steps[0] * 0.55)
            throw std::runtime_error("Cloud temporal reconstruction did not reduce primary raymarch work");
        // A foreground object is introduced and removed WITHOUT clearing history.
        // Newly visible cloud pixels must trace immediately, even on skipped phases.
        Camera foreground = clouds;
        foreground.eye = {0,0,planetRadius + 2000}; foreground.forward = {0,0,1};
        foreground.right = {1,0,0}; foreground.up = {0,1,0}; foreground.nearPlane = 0.3;
        foreground.settings.cloudCoverage = 1; foreground.settings.shadowsEnabled = false;
        foreground.settings.cloudSampling = 2;
        std::vector<Vertex> blocker;
        Shape plate = sampleShape(3,{0,0,1}); plate.size = {20000,20000,5};
        appendBox(blocker, plate, foreground.eye + Vec{0,0,500}, color({0.65,0.08,0.025},254));
        for (auto& vertex : blocker) vertex.motionId = 888;
        for (int i = 0; i < 16; ++i) drawTerrain(foreground, {});
        capture("taa-cloud-occluded", foreground, blocker);
        capture("taa-cloud-occluded-reference", [&] { auto v = foreground; v.settings.taaEnabled = false; return v; }(), blocker);
        for (int i = 0; i < 16; ++i) drawTerrain(foreground, blocker);
        capture("taa-cloud-disoccluded", foreground);
        const auto disoccluded = renderer_->diagnostics();
        if (!disoccluded.cloudSkippedPixels || disoccluded.cloudFallbackPixels < disoccluded.cloudSkippedPixels * 0.9 ||
            disoccluded.maxCloudOpacity < 0.1)
            throw std::runtime_error("Disoccluded sparse cloud pixels did not raymarch missing history");
        renderer_->resetTemporalHistory(); capture("taa-cloud-disoccluded-reference", foreground);
        Camera wind = foreground;
        wind.eye.z = planetRadius + 18000; wind.forward = unit(Vec{1,0,-0.14});
        wind.right = {0,-1,0}; wind.up = cross(wind.right,wind.forward);
        wind.settings.cloudWindSpeed = 250; wind.settings.cloudFormationKm = 18;
        for (int i = 0; i < 32; ++i) { wind.timeSeconds = i / 60.0; drawTerrain(wind, {}); }
        wind.timeSeconds = 32 / 60.0; capture("taa-cloud-wind", wind);
        std::ofstream report(opts_.captures / "temporal-validation.txt");
        report << "renderer=" << (renderer_->isWarp() ? "WARP" : "hardware") << "\nfull_steps=" << steps[0]
               << "\nchecker_steps=" << steps[1] << "\nquarter_steps=" << steps[2] << "\nscenarios=passed\n";
        return 0;
    }

    int captureCloudStorm() {
        std::filesystem::create_directories(opts_.captures);
        auto sites=makeCloudStormSites(std::uint32_t(opts_.seed));
        if (!opts_.render.tallCloudsEnabled)
            sites.erase(std::remove_if(sites.begin(),sites.end(),[](const auto& site) {
                return site.form==CloudStormForm::DeepConvection;
            }),sites.end());
        const Vec focus=planet_.preset()==TerrainPreset::Ecology?planet_.alpineRegion().up:Vec{.45,.25,.86};
        const auto score=[&](const CloudStormSite& s) {
            return dot(focus,s.up)+.22*dot(sunlightAt(s.up),s.up)+s.rise*.000004;
        };
        const auto selected=std::max_element(sites.begin(),sites.end(),[&](const auto& a,const auto& b) { return score(a)<score(b); });
        if (selected==sites.end()) throw std::runtime_error("No convective cloud sites in generated weather");
        const auto& storm=*selected;
        Vec up=storm.up;
        const Vec wind{.62,.31,.72};
        const Vec east=unit(wind-up*dot(up,wind)+cross(up,{0,0,.08}));
        const Vec tangent=unit(east*.25-cross(up,east));
        const double base=opts_.render.cloudBaseKm*1000+390;
        const Vec root=up*(planetRadius+base);
        renderer_->clearTerrain();
        renderer_->setClipmapLines({});
        renderer_->enableCloudGpuTiming();
        std::ofstream timings(opts_.captures/"storm-timing.csv");
        timings.exceptions(std::ios::badbit|std::ios::failbit);
        timings << "view,frame,integration_ms,reconstruction_ms,total_gpu_ms,storm_cache_ms,storm_cache_updates\n";
        const auto record=[&](const std::string& name,int frame) {
            const auto cloud=renderer_->cloudGpuTiming();
            timings << name << ',' << frame << ',' << cloud.integrationMs << ',' << cloud.reconstructionMs << ','
                    << renderer_->materialGpuTiming().totalMs << ',' << cloud.stormCacheMs << ',' << cloud.stormCacheUpdates << '\n';
        };
        Camera view=camera();
        view.timeSeconds=0;
        view.settings.shadowsEnabled=false;
        view.settings.cloudsEnabled=true;
        view.settings.cloudStormStrength=1;
        view.settings.taaEnabled=false;
        view.sunDirection=sunlightAt(up);
        view.nearPlane=.5;
        const auto look=[&](Vec eye,Vec target) {
            view.eye=eye;
            view.forward=unit(target-eye);
            view.right=unit(cross(view.forward,up));
            view.up=cross(view.right,view.forward);
        };
        const auto fixed=[&](const std::string& name,const Camera& shot,bool capture=true) {
            renderer_->resetTemporalHistory();
            for (int frame=0;frame<18;++frame) {
                renderer_->draw(shot,{});
                if (renderer_->cloudGpuTiming().stormCacheUpdates) record(name+"-cache-build",frame);
            }
            for (int frame=0;frame<80;++frame) {
                renderer_->draw(shot,{});
                record(name,frame);
            }
            if (capture) renderer_->draw(shot,{},opts_.captures/(name+".bmp"),true);
        };
        const auto paired=[&](const std::string& name) {
            fixed(name,view);
            Camera clear=view; clear.settings.cloudStormStrength=0;
            fixed(name+"-off",clear);
        };
        if (opts_.stormFormCaptures) {
            constexpr std::array names{"anvil","twin","line","cumulus","deep-convection"};
            static_assert(names.size()==unsigned(CloudStormForm::Count));
            std::array<const CloudStormSite*,names.size()> variants{};
            for (const auto& site:sites) {
                auto& best=variants[unsigned(site.form)];
                if (!site.companion && (!best || score(site)>score(*best))) best=&site;
            }
            std::ofstream report(opts_.captures/"cloud-forms.csv");
            report << "form,site_x,site_y,site_z,radius_m,rise_m,distance_m\n";
            for (unsigned i=0;i<variants.size();++i) {
                if (!variants[i] && i==unsigned(CloudStormForm::DeepConvection) && !opts_.render.tallCloudsEnabled) continue;
                if (!variants[i]) throw std::runtime_error("A cloud form has no site in generated weather");
                const auto& site=*variants[i];
                up=site.up;
                view.sunDirection=sunlightAt(up);
                const Vec center=up*(planetRadius+base);
                const Vec eastward=unit(wind-up*dot(up,wind)+cross(up,{0,0,.08}));
                const Vec north=cross(up,eastward);
                const Vec side=i==0?unit(eastward*.25-north):i==3?unit(eastward*.19+north):unit(eastward+north*.16);
                const Vec target=center+up*(site.height()*.52);
                const double distance=i==2?33800:i==3?20600:i==4?39500:24200;
                const double altitude=(i==3?1.37:.14)*site.height();
                look(center-side*distance+up*altitude,target);
                fixed(std::string("form-")+names[i],view);
                if (site.form==CloudStormForm::DeepConvection) {
                    auto low=view;
                    low.settings.tallCloudsEnabled=false;
                    fixed("form-deep-convection-off",low);
                }
                report << names[i] << ',' << up.x << ',' << up.y << ',' << up.z << ','
                       << site.radius << ',' << site.height() << ',' << length(view.eye-target) << '\n';
            }
            // Frame a tower and its low surroundings from above the cloud deck.
            const CloudStormSite* cluster=nullptr;
            const CloudStormSite* neighbor=nullptr;
            double clusterScore=-1;
            for (const auto& primary:sites) {
                if (primary.companion || primary.form!=CloudStormForm::Anvil) continue;
                const double quality=score(primary);
                if (quality<clusterScore) continue;
                const auto companion=std::find_if(sites.begin(),sites.end(),[&](const CloudStormSite& site) {
                    return site.companion && site.form==CloudStormForm::Cumulus &&
                           length(site.up-primary.up)*planetRadius<30000;
                });
                if (companion!=sites.end()) {
                    clusterScore=quality;
                    cluster=&primary;
                    neighbor=&*companion;
                }
            }
            if (cluster && neighbor) {
                up=unit(cluster->up*2+neighbor->up);
                view.sunDirection=sunlightAt(up);
                const Vec side=unit(neighbor->up-cluster->up);
                const Vec center=up*(planetRadius+base);
                const double separation=length(neighbor->up-cluster->up)*planetRadius;
                look(center+unit(cross(up,side))*(separation*.57+17500)+up*(1.28*cluster->height()),
                     center+up*(.30*cluster->height()));
                fixed("cloud-sea",view);
            }
            const auto& twin=*variants[unsigned(CloudStormForm::TwinTower)];
            up=twin.up;
            view.sunDirection=sunlightAt(up);
            const Vec twinRoot=up*(planetRadius+base);
            const Vec eastward=unit(wind-up*dot(up,wind)+cross(up,{0,0,.08}));
            const Vec left=unit(cross(up,eastward));
            const Vec crossTarget=twinRoot+up*(.60*twin.height())-left*(.50*twin.radius);
            view.settings.taaEnabled=true;
            renderer_->resetTemporalHistory();
            for (int i=0;i<60;++i) {
                look(crossTarget-eastward*(11300-i*182)-up*(1480-i*22),crossTarget+eastward*900);
                renderer_->draw(view,{});
                record("twin-crossing",i);
                if (i%12==0 || i==59)
                    renderer_->draw(view,{},opts_.captures/("twin-crossing-"+std::to_string(i)+".bmp"),true);
            }
            return 0;
        }
        look(root-up*950-tangent*23000,root+up*(storm.rise*.55));
        paired("storm-tower");
        auto unshadowed=view;
        unshadowed.settings.cloudSelfShadowStrength=0;
        fixed("storm-tower-unshadowed",unshadowed,false);
        unshadowed.settings.cloudStormStrength=0;
        fixed("storm-tower-off-unshadowed",unshadowed,false);
        look(root+up*(storm.rise*.95)-tangent*21000,root+up*(storm.rise*.67));
        paired("storm-anvil");
        look(up*(planetRadius+700000)-tangent*183000,root+up*(storm.rise*.60));
        paired("storm-orbit");
        view.settings.taaEnabled=true;
        renderer_->resetTemporalHistory();
        for (int i=0;i<48;++i) {
            look(root+up*(storm.rise*.53)-tangent*(9000-i*134),root+up*(storm.rise*.58));
            renderer_->draw(view,{});
            record("storm-crossing",i);
        }
        renderer_->draw(view,{},opts_.captures/"storm-crossing.bmp",true);
        std::ofstream report(opts_.captures/"storm-site.txt");
        report << "views=7\nbase_m=" << base << "\ntop_m=" << base+storm.height() << "\ncore_radius_m=" << storm.radius << '\n';
        return 0;
    }

    int captureClouds() {
        std::filesystem::create_directories(opts_.captures);
        const bool previousClouds = opts_.render.cloudsEnabled;
        key('V', true);
        if (opts_.render.cloudsEnabled == previousClouds) throw std::runtime_error("V did not toggle planetary clouds");
        key('V', true);
        SetWindowPos(window_, nullptr, 0, 0, opts_.warp ? 960 : 1280, opts_.warp ? 720 : 900, SWP_NOMOVE | SWP_NOZORDER);
        renderer_->setClipmapLines({});
        Camera orbit = camera();
        orbit.settings.taaEnabled = false;
        orbit.settings.cloudStormStrength=0;
        orbit.eye = Vec{0, -0.3, 2.5} * planetRadius;
        orbit.forward = unit(orbit.eye * -1);
        orbit.right = unit(cross(orbit.forward, {0, 1, 0}));
        orbit.up = cross(orbit.right, orbit.forward);
        orbit.nearPlane = 10;
        orbit.settings.cloudsEnabled = true;
        orbit.timeSeconds = 0;
        const auto capture = [&](const char* name, const Camera& view) {
            drawTerrain(view, {}, opts_.captures / (std::string(name) + ".bmp"), true);
        };
        capture("cloud-orbit", orbit);
        const auto orbitClouds = renderer_->diagnostics().cloudPixels;
        if (orbitClouds < 500) throw std::runtime_error("Planetary cloud capture produced no significant cloud coverage");
        Camera clear = orbit; clear.settings.cloudsEnabled = false;
        capture("cloud-orbit-off", clear);
        clear = orbit; clear.settings.cloudCoverage = 0;
        capture("cloud-zero-coverage", clear);
        clear = orbit; clear.settings.cloudDensity = 0;
        capture("cloud-zero-density", clear);
        Camera quality = orbit; quality.settings.cloudSteps = 32;
        capture("cloud-orbit-low", quality);
        quality.settings.cloudSteps = 96;
        capture("cloud-orbit-high", quality);
        Camera local = orbit;
        local.eye = {0, 0, planetRadius + 2000};
        local.forward = unit(Vec{1, 0, 0.18});
        local.right = {0, -1, 0}; local.up = cross(local.right, local.forward);
        capture("cloud-below", local);
        local.eye.z = planetRadius + 60000;
        local.forward = unit(Vec{1, 0, -0.22}); local.up = cross(local.right, local.forward);
        capture("cloud-horizon", local);
        local.eye.z = planetRadius + 9000;
        local.forward = {1, 0, 0}; local.up = {0, 0, 1};
        local.settings.cloudCoverage = 1;
        local.settings.cloudWindSpeed = 250;
        capture("cloud-inside", local);
        local.timeSeconds = 600;
        capture("cloud-wind", local);
        local.timeSeconds = 0;
        // Cloud-only captures isolate the actual large-coordinate upload path.
        renderer_->setTerrain({});
        capture("cloud-precision-base", local);
        const Vec translation{1e12, -1e12, 1e12};
        local.eye = local.eye + translation; local.planetCenter = translation;
        capture("cloud-precision-translated", local);
        local.planetCenter = {};
        Camera approach=cloudFlightCamera(.5);
        approach.settings.taaEnabled=false;
        approach.settings.shadowsEnabled=false;
        approach.settings.cloudStormStrength=0;
        const Vec target=cloudFlightTarget(approach.settings);
        approach.eye=target-approach.forward*22000;
        capture("cloud-midrange",approach);
        approach.eye=target-approach.forward*900;
        capture("cloud-crossing-unfiltered",approach);
        approach.settings.taaEnabled=true;
        renderer_->resetTemporalHistory();
        const Vec landing=approach.eye;
        for (int i=0;i<48;++i) {
            approach.eye=landing-approach.forward*(47-i)*36;
            drawTerrain(approach,{});
        }
        capture("cloud-crossing",approach);
        approach.eye=approach.eye+approach.forward*36;
        capture("cloud-crossing-next",approach);

        local.eye = {0, 0, planetRadius + 2000};
        local.forward = {0, 0, 1}; local.right = {1, 0, 0}; local.up = {0, 1, 0};
        Shape blocker = sampleShape(3, {0, 0, 1}); blocker.size = {20000, 20000, 5};
        std::vector<Vertex> occluder;
        appendBox(occluder, blocker, local.eye + Vec{0, 0, 500}, color({0.6, 0.12, 0.08}, 254));
        renderer_->setTerrain(occluder);
        capture("cloud-occluded-on", local);
        local.settings.cloudsEnabled = false;
        capture("cloud-occluded-off", local);
        std::ofstream report(opts_.captures / "cloud-validation.txt");
        report << "renderer=" << (renderer_->isWarp() ? "WARP" : "hardware")
               << "\norbit_cloud_pixels=" << orbitClouds
               << "\nprecision_translation=1000000000000\nscenarios=18\n";
        return 0;
    }

    int captureAll() {
        // Keep the existing atmosphere/terrain reference suite independent of
        // the new cloud art direction. --capture-clouds validates clouds.
        opts_.render.cloudsEnabled = false;
        opts_.render.taaEnabled = false;
        const auto referenceSettings = [] {
            RenderSettings settings;
            settings.cloudsEnabled = false;
            settings.taaEnabled = false;
            return settings;
        };
        std::filesystem::create_directories(opts_.captures);
        renderer_->setCaptureResolution(opts_.flightExport.width, opts_.flightExport.height);
        std::ofstream report(opts_.captures / "validation.txt");
        report.exceptions(std::ios::badbit | std::ios::failbit);
        report << "Direct3D 12 " << (renderer_->isWarp() ? "WARP" : "hardware") << '\n';
        report << "terrain=" << name(opts_.terrain) << '\n';
        for (int i = 0; i < int(methods.size()); ++i) {
            method_ = i;
            selected_ = 0;
            surface_ = false;
            rebuild();
            MSG message{};
            while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE)) {
                if (message.message == WM_QUIT) return 1;
                DispatchMessageW(&message);
            }
            if (closed_) return 1;
            const std::string prefix = name(methods[i]);
            surface_ = false;
            lodTint_ = false;
            buildObjects();
            drawTerrain(camera(), objects_, opts_.captures / (prefix + "-orbit.bmp"));
            if (methods[i] == Method::Grid) {
                Camera orbitClear = camera();
                orbitClear.settings = referenceSettings();
                orbitClear.settings.atmosphereEnabled = false;
                orbitClear.settings.shadowsEnabled = false;
                drawTerrain(orbitClear, objects_, opts_.captures / (prefix + "-orbit-no-effects.bmp"));
                Camera atmosphereCheck = orbitClear;
                atmosphereCheck.settings.atmosphereEnabled = true;
                drawTerrain(atmosphereCheck, objects_, opts_.captures / "grid-atmosphere-100km.bmp");
                atmosphereCheck.settings.atmosphereHeightKm = 300;
                drawTerrain(atmosphereCheck, objects_, opts_.captures / "grid-atmosphere-300km.bmp");
            }
            Camera orbitWire = camera();
            orbitWire.wireframe = true;
            orbitWire.settings.atmosphereEnabled = false;
            drawTerrain(orbitWire, objects_, opts_.captures / (prefix + "-orbit-wireframe.bmp"));
            int maxContacts = 0;
            for (int step = 0; step < 190; ++step) {
                tick();
                maxContacts = std::max(maxContacts, world_->physics.terrainContacts());
            }
            updateTerrain(false);
            // Center the surface capture on the test bodies' original drop location.
            for (std::size_t index = 0; index < invokers_.size(); ++index)
                invokers_[index] = initialInvokerDirection(index, opts_.seed) * planetRadius;
            surface_ = true;
            updateTerrain(false);
            buildObjects();
            drawTerrain(camera(), objects_, opts_.captures / (prefix + "-surface.bmp"));
            const Camera anchored = camera();
            key('C', true);
            if (!freeView_ || length(camera().eye - anchored.eye) > 1e-8 ||
                length(camera().forward - anchored.forward) > 1e-8)
                throw std::runtime_error("Free camera did not preserve the entry view");
            const bool previousWireframe = wireframe_, previousAtmosphere = opts_.render.atmosphereEnabled;
            key('W', true);
            key('A', true);
            if (wireframe_ != previousWireframe || opts_.render.atmosphereEnabled != previousAtmosphere)
                throw std::runtime_error("WASD conflicts with a render shortcut");
            flight_.look(0.12, 0.08);
            flight_.move(1, 1, 0.5, 1, flightSpeed_);
            updateTerrain(false);
            buildObjects();
            drawTerrain(camera(), objects_, opts_.captures / (prefix + "-free.bmp"));
            key(VK_F2, true);
            if (wireframe_ == previousWireframe) throw std::runtime_error("F2 did not toggle wireframe");
            key(VK_F2, true);
            key('H', true);
            if (opts_.render.atmosphereEnabled == previousAtmosphere) throw std::runtime_error("H did not toggle atmosphere");
            key('H', true);
            key('C', true);
            if (freeView_ || length(camera().eye - anchored.eye) > 1e-8)
                throw std::runtime_error("Free camera did not restore the anchored view");
            updateTerrain(false);
            buildObjects();
            Camera noAtmosphere = camera();
            noAtmosphere.settings.atmosphereEnabled = false;
            drawTerrain(noAtmosphere, objects_, opts_.captures / (prefix + "-surface-no-atmosphere.bmp"));
            Camera horizon = camera();
            const Vec up = unit(invokers_[selected_]);
            const auto axes = frameAt(up);
            horizon.eye = up * (planetRadius + 12000);
            horizon.forward = unit(axes[0] - up * 0.04);
            horizon.right = unit(cross(horizon.forward, up));
            horizon.up = cross(horizon.right, horizon.forward);
            horizon.nearPlane = 10;
            drawTerrain(horizon, objects_, opts_.captures / (prefix + "-horizon.bmp"));
            Camera pullback = horizon;
            pullback.eye = up * (planetRadius + 100000);
            pullback.forward = up * -1;
            pullback.right = axes[0];
            pullback.up = cross(pullback.right, pullback.forward);
            pullback.wireframe = true;
            pullback.settings.atmosphereEnabled = false;
            pullback.lodTint = true;
            drawTerrain(pullback, objects_, opts_.captures / (prefix + "-global-lod-wireframe.bmp"));
            action(Wireframe);
            drawTerrain(camera(), objects_, opts_.captures / (prefix + "-wireframe.bmp"));
            action(Wireframe);
            showRanges_ = true;
            refreshRanges();
            drawTerrain(camera(), objects_, opts_.captures / (prefix + "-ranges.bmp"));
            showRanges_ = false;
            refreshRanges();
            report << prefix << " triangles=" << triangles_ << " invokers=" << opts_.invoker.count << " bodies=" << shapes_.size()
                   << " peak_contacts=" << maxContacts << '\n';
            updateFooter();
            // The diagnostic labels and numeric formatting above are ASCII.
            for (const auto* line : {&processMemory_, &terrainMemory_}) {
                for (const wchar_t ch : *line) report.put(static_cast<char>(ch));
                report.put('\n');
            }
            if (maxContacts == 0) throw std::runtime_error("Capture scenario did not observe terrain contact");
            if (methods[i] == Method::Grid && opts_.terrain == TerrainPreset::Mars) captureRemoteMars();
        }
        // End-to-end check of the actual DX12 vertex/camera/planet upload paths
        // with a common trillion-meter world translation.
        const Vec up = unit(invokers_[selected_]);
        Shape box = sampleShape(3, up);
        box.size = {80, 80, 80};
        std::vector<Vertex> precisionGeometry;
        appendBox(precisionGeometry, box, invokers_[selected_] + up * 100, color({0.9, 0.45, 0.2}, 254));
        renderer_->setClipmapLines({});
        renderer_->setTerrain(precisionGeometry);
        Camera translated = camera();
        drawTerrain(translated, {}, opts_.captures / "precision-base.bmp");
        const Vec translation{1e12, -1e12, 1e12};
        for (auto& v : precisionGeometry) v.position = v.position + translation;
        translated.eye = translated.eye + translation;
        translated.planetCenter = translation;
        renderer_->setTerrain(precisionGeometry);
        drawTerrain(translated, {}, opts_.captures / "precision-translated.bmp");
        report << "precision_translation=1000000000000m\n";
        // Known receiver + caster for validating actual CSM/HDR GPU output.
        const Vec origin{0,0,planetRadius + 2000};
        std::vector<Vertex> ground, caster;
        Shape floor = sampleShape(3, {0,0,1}); floor.size = {400,400,2};
        appendBox(ground, floor, origin - Vec{0,0,2}, color({0.85,0.85,0.85}, 254));
        Shape cube = floor; cube.size = {18,18,45};
        appendBox(caster, cube, origin + Vec{0,0,45}, color({0.75,0.3,0.1}, 254));
        Camera validation{};
        validation.settings = referenceSettings();
        validation.eye = origin + Vec{0,-180,145};
        validation.forward = unit(origin + Vec{0,0,20} - validation.eye);
        validation.right = unit(cross(validation.forward, {0,0,1}));
        validation.up = cross(validation.right, validation.forward);
        validation.nearPlane = 0.3; validation.farPlane = 100000;
        renderer_->setTerrain(ground);
        drawTerrain(validation, caster, opts_.captures / "pipeline-csm-on.bmp", true);
        const auto diagnostic = renderer_->diagnostics();
        std::size_t shadowPixels = 0;
        for (auto pixels : diagnostic.shadowPixels) shadowPixels += pixels;
        if (diagnostic.invalidValues || diagnostic.maxHdrComponent <= 1 || diagnostic.geometryPixels < 1000 || !shadowPixels)
            throw std::runtime_error("Deferred/HDR/CSM validation did not produce expected GPU buffers");
        validation.settings.shadowsEnabled = false;
        drawTerrain(validation, caster, opts_.captures / "pipeline-csm-off.bmp");
        validation.settings.exposureEV = 1;
        drawTerrain(validation, caster, opts_.captures / "pipeline-exposure-plus1.bmp");
        RECT saved{}; GetWindowRect(window_, &saved);
        SetWindowPos(window_, nullptr, 0, 0, 1100, 700, SWP_NOMOVE | SWP_NOZORDER);
        drawTerrain(validation, caster, opts_.captures / "pipeline-resized.bmp", true);
        SetWindowPos(window_, nullptr, 0, 0, saved.right - saved.left, saved.bottom - saved.top, SWP_NOMOVE | SWP_NOZORDER);
        drawTerrain(validation, caster, opts_.captures / "pipeline-restored.bmp");
        report << "pipeline=deferred HDR_RGBA16F CSM4\nhdr_max_component=" << diagnostic.maxHdrComponent
               << "\nshadow_depth_pixels=" << shadowPixels << "\nd3d12_debug_layer=" << diagnostic.debugLayer << '\n';

        validation.settings = referenceSettings();
        for (int edge : shadowResolutions) {
            if (edge == RenderSettings{}.shadowResolution) continue;
            validation.settings.shadowResolution = edge;
            const auto name = "pipeline-shadow-" + std::to_string(edge) + ".bmp";
            drawTerrain(validation, caster, opts_.captures / name, true);
        }
        validation.settings = referenceSettings();
        validation.settings.toneMapping = ToneMapping::Reinhard;
        drawTerrain(validation, caster, opts_.captures / "pipeline-tone-reinhard.bmp");
        validation.settings.toneMapping = ToneMapping::Linear;
        drawTerrain(validation, caster, opts_.captures / "pipeline-tone-linear.bmp");
        validation.settings = referenceSettings();
        validation.settings.atmosphereHeightKm = 18;
        validation.settings.rayleighHeightKm = 4;
        validation.settings.mieHeightKm = 0.6;
        validation.settings.rayleighStrength = 5;
        validation.settings.mieStrength = 3;
        validation.settings.mieAnisotropy = 0.55;
        drawTerrain(validation, caster, opts_.captures / "pipeline-atmosphere-tuned.bmp");
        captureInvokerControls();
        report << "invoker_controls=passed\n";
        if (opts_.terrain == TerrainPreset::Classic) {
            for (const auto preset : {TerrainPreset::Mars, TerrainPreset::Volcanic, TerrainPreset::Classic}) {
                selectCaptureItem(TerrainStyle, int(preset));
                const Vec target = invokers_[selected_], direction = unit(target);
                const auto hit = world_->physics.ray(target + direction * 250, target - direction * 250);
                if (planet_.preset() != preset || camera().terrain != preset || triangles_ == 0 ||
                    !invokerGround_[selected_].ready ||
                    std::abs(planet_.sdf(invokerLodSources_[selected_])) > 0.001 || hit.state != Hit::State::Contact)
                    throw std::runtime_error("Terrain dropdown did not replace both the rendered and collision fields");
            }
            report << "terrain_controls=passed\n";
        }
        return 0;
    }

    // The reference arm uses exactly the same targets and casts with terrain alone.
    ModelInstances stressModelInstances() const {
        ModelInstances result;
        if (opts_.stressModel.empty()) return result;
        const auto asset = ModelAsset::loadObj(opts_.stressModel, opts_.modelSpacing, opts_.modelCoarsestSpacing);
        const auto box = asset->bounds();
        const Vec pivot{box.center().x, box.center().y, box.lo.z};
        for (const auto source : invokerLodSources_) {
            const auto tangent = frameAt(unit(source))[0];
            const Vec ground = planet_.surface(unit(source + tangent * 2));
            ModelTransform pose{ground, frameAt(unit(ground)), 1};
            pose.position = ground + pose.axes[2] * 0.3 - pose.direction(pivot);
            result.push_back({result.size() + 1, asset, pose});
        }
        return result;
    }

    void measureStressModelCasts(const ModelInstances& placements) const {
        if (placements.empty()) return;
        std::ofstream out(opts_.captures / "model-stress-casts.csv");
        out << "case,queries,contacts,model_hits,unresolved,p50_us,p95_us\n";
        for (int kind = 0; kind < 4; ++kind) {
            const char* names[] = {"ray", "sphere", "capsule", "box"};
            const ShapeKind kinds[] = {ShapeKind::Sphere, ShapeKind::Sphere, ShapeKind::Capsule, ShapeKind::Box};
            std::vector<double> times;
            std::size_t contacts = 0, modelHits = 0, unresolved = 0;
            for (int pass = -1; pass < 12; ++pass) for (const auto& model : placements) {
                const auto box = model.asset->bounds();
                Vec local = box.center();
                local.x += 0.025 * pass;
                local.z = box.hi.z + 2;
                const auto from = model.transform.point(local);
                local.z = box.lo.z - 3;
                const auto to = model.transform.point(local);
                const Shape shape{kinds[kind], {0.18, 0.18, 0.22}, model.transform.axes};
                const auto start = Clock::now();
                const auto hit = kind == 0 ? world_->physics.ray(from, to) : world_->physics.sweep(shape, from, to);
                const double us = milliseconds(start) * 1000;
                if (pass < 0) continue;
                times.push_back(us);
                contacts += hit.state == Hit::State::Contact;
                modelHits += hit.state == Hit::State::Contact && hit.instance == model.id;
                unresolved += hit.state == Hit::State::Unresolved;
            }
            std::sort(times.begin(), times.end());
            out << names[kind] << ',' << times.size() << ',' << contacts << ',' << modelHits << ',' << unresolved << ','
                << times[std::size_t(std::ceil(times.size() * 0.5)) - 1] << ','
                << times[std::size_t(std::ceil(times.size() * 0.95)) - 1] << '\n';
        }
    }

    int captureInvokerStress() {
        if (opts_.terrain != TerrainPreset::Ecology) selectCaptureItem(TerrainStyle, int(TerrainPreset::Mars));
        // A detached near-surface view exercises GPU page residency without
        // making camera attachment responsible for any actor's CPU requests.
        const Vec cameraGround = invokerLodSources_.front(), cameraUp = unit(cameraGround);
        freeView_ = true;
        flight_.reset(cameraGround + cameraUp * 12, unit(frameAt(cameraUp)[0] - cameraUp * 0.4), cameraUp);
        auto settings = opts_.invoker;
        settings.count = opts_.clipmapCaptureCount;
        applyInvokerSettings(settings);
        if (controlling_ || manualControl_) throw std::runtime_error("Stress test unexpectedly attached a camera");
        if (settings.cruiseSpeed <= 0) throw std::invalid_argument("Invoker stress capture requires a positive cruise speed");
        const auto expectedMoving = std::size_t(settings.count);
        if (invokers_.size() != expectedMoving) throw std::runtime_error("The stress population was reduced below the requested count");
        const auto fineCount = [&] {
            std::size_t ready = 0;
            for (Vec source : invokerLodSources_) ready += world_->hasFinestLod(source);
            return ready;
        };
        const auto checkRequest = [&] {
            const auto forecast = terrainForecast();
            if (forecast.minimumLod.size() != invokers_.size() + 1 ||
                std::any_of(forecast.minimumLod.begin(), forecast.minimumLod.end(), [](int lod) { return lod != 0; }))
                throw std::runtime_error("An unattached Invoker did not request the complete LOD hierarchy");
        };
        const auto advance = [&](double* physicsMs = nullptr) {
            tick(physicsMs);
            if (controlling_ || manualControl_ || movingInvokerCount_ != expectedMoving)
                throw std::runtime_error("The configured population did not advance together without attach");
        };
        // This check runs while the new actors still have no fine terrain.
        const auto initialSources = invokerLodSources_;
        for (int frame = 0; frame < 60; ++frame) advance();
        checkRequest();
        {
            std::ofstream contract(opts_.captures / "stress-contract.txt");
            contract << "requested_invokers=" << settings.count << "\nactual_invokers=" << invokers_.size()
                     << "\nlod0_cells_per_edge=" << lod0Cells_ << "\nvoxel_spacing_m=" << opts_.voxelDensity
                     << "\nattached=0\nmoving_before_fine_terrain=" << movingInvokerCount_
                     << "\nready_before_warmup=" << fineCount() << "\nrequested_lod0=" << invokers_.size()
                     << "\nadditional_camera_sources=1\nall_request_minimum_lod_zero=passed\nscenarios=passed\n";
            std::ofstream sources(opts_.captures / "stress-sources.csv");
            sources << std::setprecision(17) << "invoker,minimum_lod,start_x,start_y,start_z,current_x,current_y,current_z,route_phase\n";
            for (std::size_t i = 0; i < invokers_.size(); ++i) {
                const Vec start = initialSources[i], current = invokerLodSources_[i];
                sources << i + 1 << ",0," << start.x << ',' << start.y << ',' << start.z << ','
                        << current.x << ',' << current.y << ',' << current.z << ',' << invokerRoutes_[i].phase() << '\n';
            }
        }
        if (opts_.invokerContractCaptures) return 0;
        const auto modelPlacements = stressModelInstances();
        if (!modelPlacements.empty() && !opts_.stressModelBaseline) {
            modelInstances_ = modelPlacements;
            world_->setModelInstances(modelInstances_);
        }

        std::ofstream progress(opts_.captures / "stress-progress.csv");
        progress << "phase,elapsed_ms,moving,invokers,lod0_ready,working_set_mib,private_commit_mib,triangles,full_ranges,"
                    "voxel_mib,mesh_aabb_mib,cpu_mesh_mib,collision_mib,metadata_mib,gpu_process_mib,"
                    "sample_dag_bytes,world_dag_bytes,world_dag_branches,ecology_tiles,ecology_fading_tiles,ecology_instances\n";
        const auto checkpoint = [&](const char* phase, double elapsed) {
            PROCESS_MEMORY_COUNTERS_EX memory{};
#if VOXEL_PROFILING
            GetProcessMemoryInfo(GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&memory), sizeof(memory));
#endif
            const auto terrain = world_->terrainMemory();
            const auto* dag = world_->terrainDag();
            const auto* vegetation = ecology_ ? ecology_->snapshot() : nullptr;
            const auto gpu = renderer_->gpuMemoryInfo();
            constexpr double mib = 1024.0 * 1024.0;
            const bool simulating = (opts_.invokerMovingLoadCaptures && std::strcmp(phase, "warmup") == 0) ||
                std::strcmp(phase, "moving") == 0 || std::strcmp(phase, "before_warmup") == 0;
            progress << phase << ',' << elapsed << ',' << (simulating ? movingInvokerCount_ : 0) << ',' << invokers_.size() << ','
                     << fineCount() << ',' << memory.WorkingSetSize / mib << ','
                     << memory.PrivateUsage / mib << ',' << triangles_ << ',' << world_->streamingStatus().fullRanges << ','
                     << terrain.fields / mib << ',' << terrain.meshAabb / mib << ',' << terrain.meshes / mib << ','
                     << terrain.physics / mib << ',' << terrain.metadata / mib << ',' << gpu.usage / mib
                     << ',' << (dag ? dag->fieldBytes() : 0) << ',' << (dag ? dag->indexBytes() : 0)
                     << ',' << (dag ? dag->branchCount() : 0)
                     << ',' << (vegetation ? vegetation->activeTiles : 0) << ',' << (vegetation ? vegetation->fadingTiles : 0)
                     << ',' << (vegetation ? vegetation->instances.size() : 0) << '\n';
            progress.flush();
        };
        checkpoint("before_warmup", 0);
        bool verifiedCenters = false;
        std::ofstream loadReport(opts_.captures / "load-publications.csv");
        loadReport << "phase,elapsed_ms,centers,full_ranges,built,removed,update_ms,select_ms,sample_cpu_ms,mesh_cpu_ms,storage_cpu_ms,"
                      "physics_ms,reused_triangles,moved_sources,pending_sources,sdf_worker_peak\n";
        const auto waitForTerrain = [&](const char* phase, bool refresh = false) {
            const auto start = Clock::now();
            double lastReport = -1000;
            auto lastFrame = start;
            double accumulator = 0;
            for (;;) {
                if (opts_.invokerMovingLoadCaptures && std::strcmp(phase, "warmup") == 0) {
                    const auto now = Clock::now();
                    const double elapsed = std::clamp(std::chrono::duration<double>(now - lastFrame).count(), 0.0, 0.1);
                    lastFrame = now;
                    accumulator += elapsed;
                    while (accumulator >= dt) { advance(); accumulator -= dt; }
                    trackClipmapMotion(camera().eye, elapsed);
                }
                if (const auto published = world_->pollUpdate([&] { return stagePreparedTerrain(false); })) {
                    applyTerrain(*published, false);
                    const auto status = world_->streamingStatus();
                    loadReport << phase << ',' << milliseconds(start) << ',' << status.centers << ',' << status.fullRanges << ','
                        << published->build.built << ',' << published->build.removed << ',' << published->updateMs << ','
                        << published->selectMs << ',' << published->build.sampleMs << ',' << published->build.meshMs << ','
                        << published->build.storageMs << ',' << published->physicsLoadMs << ',' << published->build.reusedTriangles
                        << ',' << published->movedSources << ',' << published->pendingSources << ',' << published->sdfWorkerPeak << '\n';
                    loadReport.flush();
                    checkpoint(phase, milliseconds(start));
                    if (!verifiedCenters && fineCount() == invokers_.size()) {
                        verifyInvokerCenters();
                        verifiedCenters = true;
                    }
                    if (!refresh && (opts_.invokerLod0Captures || !world_->streamingStatus().pending()) &&
                        fineCount() == invokers_.size() && !published->pendingSources) break;
                    refresh = false;
                    requestTerrainUpdate(camera().eye);
                }
                drawTerrain(camera(), {});
                const double elapsed = milliseconds(start);
                if (elapsed - lastReport >= 1000) { checkpoint(phase, elapsed); lastReport = elapsed; }
            }
            const double elapsed = milliseconds(start);
            checkpoint(phase, elapsed);
            return elapsed;
        };
        // Warm-up holds the entire population at once, only in this benchmark.
        // Normal operation never pauses actors to wait for terrain.
        const double warmupSimulationStart = simulationTime_;
        if (!requestTerrainUpdate(camera().eye)) throw std::runtime_error("Could not start full-population warm-up");
        const double warmupMs = waitForTerrain("warmup");
        const double warmupSimulationSeconds = simulationTime_ - warmupSimulationStart;
        if (fineCount() != invokers_.size()) throw std::runtime_error("Warm-up did not load every requested Invoker LOD0");
        const auto warmupFullRanges = world_->streamingStatus().fullRanges;
        const auto modelStats = [&] {
            const auto* models = world_->models();
            std::size_t resident = 0;
            if (models) for (const auto& instance : models->instances()) resident += instance.voxels != nullptr;
            return std::make_pair(resident, models ? models->voxelBytes() : 0);
        };
        const auto warmupModels = modelStats();
        if (!opts_.invokerLod0Captures && warmupFullRanges != invokers_.size())
            throw std::runtime_error("Warm-up did not load every requested Invoker range");
        const auto motionStart = invokerLodSources_;
        std::ofstream frames(opts_.captures / "stress-frames.csv");
        frames << "frame,simulation_s,frame_ms,tick_ms,simulation_ticks,moving,invokers,lod0_ready,requested_lod0,update_pending,"
                  "built_chunks,update_ms,select_ms,sample_cpu_ms,mesh_cpu_ms,moved_sources,pending_sources,"
                  "physics_ms,navigation_ms,publication_ms,draw_ms,gpu_ms,present_ms,fence_wait_ms,sdf_worker_peak,model_prepare_ms\n";
        std::vector<double> frameTimes, tickTimes, updateTimes, modelPrepareTimes;
        std::size_t minReady = invokers_.size(), publications = 0, built = 0;
        constexpr int targetTicks = 600;
        int ticks = 0, frame = 0;
        int movingSdfWorkerPeak = 0;
        double accumulator = dt;
        renderer_->setFramePipelining(true);
        auto previous = Clock::now();
        const auto steadyStart = previous;
        while (ticks < targetTicks) {
            const auto frameStart = Clock::now();
            const double elapsed = std::clamp(std::chrono::duration<double>(frameStart - previous).count(), 0.0, 0.1);
            previous = frameStart;
            accumulator += elapsed;
            const auto tickStart = Clock::now();
            int frameTicks = 0;
            double physicsMs = 0;
            while (accumulator >= dt && ticks < targetTicks) {
                advance(&physicsMs); accumulator -= dt; ++ticks; ++frameTicks;
            }
            const double tickMs = milliseconds(tickStart);
            if (frameTicks) tickTimes.push_back(tickMs / frameTicks);
            const auto publicationStart = Clock::now();
            const auto published = world_->pollUpdate([&] { return stagePreparedTerrain(false); });
            if (published) {
                applyTerrain(*published, false);
                movingSdfWorkerPeak = std::max(movingSdfWorkerPeak, published->sdfWorkerPeak);
                if (published->modelPrepareMs > 0) modelPrepareTimes.push_back(published->modelPrepareMs);
                if (published->build.built || published->build.removed) {
                    ++publications; built += published->build.built; updateTimes.push_back(published->updateMs);
                }
            }
            const double publicationMs = milliseconds(publicationStart);
            const auto view = camera();
            trackClipmapMotion(view.eye, elapsed);
            checkRequest();
            requestTerrainUpdate(view.eye);
            const auto drawStart = Clock::now();
            drawTerrain(view, {});
            const double drawMs = milliseconds(drawStart);
            const auto renderTiming = renderer_->materialGpuTiming();
            const double frameMs = milliseconds(frameStart);
            frameTimes.push_back(frameMs);
            const auto ready = fineCount();
            minReady = std::min(minReady, ready);
            frames << frame++ << ',' << ticks * dt << ',' << frameMs << ',' << tickMs << ',' << frameTicks << ','
                   << movingInvokerCount_ << ',' << invokers_.size() << ',' << ready << ',' << invokers_.size() << ','
                   << world_->updatePending() << ',' << (published ? published->build.built : 0) << ','
                   << (published ? published->updateMs : 0) << ',' << (published ? published->selectMs : 0) << ','
                   << (published ? published->build.sampleMs : 0) << ',' << (published ? published->build.meshMs : 0)
                   << ',' << (published ? published->movedSources : 0) << ',' << (published ? published->pendingSources : 0)
                   << ',' << physicsMs << ',' << tickMs - physicsMs << ',' << publicationMs << ',' << drawMs
                   << ',' << renderTiming.totalMs << ',' << renderTiming.presentMs << ',' << renderTiming.fenceWaitMs
                   << ',' << (published ? published->sdfWorkerPeak : 0)
                   << ',' << (published ? published->modelPrepareMs : 0) << '\n';
            if (frame % 60 == 0) { frames.flush(); checkpoint("moving", milliseconds(steadyStart)); }
        }
        frames.close();
        const double steadyMs = milliseconds(steadyStart);
        renderer_->setFramePipelining(false);
        const auto readyBeforeDrain = fineCount();
        double drainMs = 0;
        clipmapForecast_.displacement.clear();
        if (opts_.invokerLod0Captures && world_->updatePending()) {
            // The first publication can target positions captured before the
            // stop. Drain at least one request made at the final positions.
            drainMs = waitForTerrain("drain", true);
        } else {
            if (world_->updatePending()) drainMs += waitForTerrain("drain");
            if (!world_->requestUpdate(invokerLodSources_, true, camera().eye, opts_.invokerLod0Captures, terrainForecast()))
                throw std::runtime_error("Could not request the final stress snapshot");
            drainMs += waitForTerrain("final_snapshot");
        }
        if (fineCount() != invokers_.size()) throw std::runtime_error("Final snapshot did not load every moving Invoker");
        verifyInvokerCenters();
        double minDistance = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < invokers_.size(); ++i) {
            const Vec a = unit(motionStart[i]), b = unit(invokerLodSources_[i]);
            minDistance = std::min(minDistance, planetRadius * std::atan2(length(cross(a, b)), dot(a, b)));
        }
        const auto percentile = [](std::vector<double> values, double p) {
            if (values.empty()) return 0.0;
            std::sort(values.begin(), values.end());
            return values[std::max<std::size_t>(1, std::size_t(std::ceil(values.size() * p))) - 1];
        };
        PROCESS_MEMORY_COUNTERS_EX memory{};
#if VOXEL_PROFILING
        GetProcessMemoryInfo(GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&memory), sizeof(memory));
#endif
        measureStressModelCasts(modelPlacements);
        const auto finalModels = modelStats();
        const auto* ecology = ecology_ ? ecology_->snapshot() : nullptr;
        const auto sdf = world_->sdfThreadStatus();
        std::ofstream report(opts_.captures / "stress-validation.txt");
        report << "terrain=" << name(planet_.preset()) << "\nbackend=" << name(world_->clipmapEnabled() ? methods[method_] : Method::Dag)
               << "\ndag_encoding=" << name(opts_.dagEncoding)
               << "\nsdf_threads_requested=" << sdf.requested << "\nsdf_threads_limit=" << sdf.limit
               << "\nsdf_threads_available=" << sdf.available << "\nsdf_worker_peak_published_while_moving=" << movingSdfWorkerPeak
               << "\nclipmap=" << world_->clipmapEnabled() << "\nlod0_only=" << opts_.invokerLod0Captures
               << "\ninvokers=" << invokers_.size() << "\nattached=0\nrequested_lod0=" << invokers_.size()
               << "\nlod0_cells_per_edge=" << lod0Cells_ << "\nvoxel_spacing_m=" << opts_.voxelDensity
               << "\nmode=" << (settings.mode == InvokerCruiseMode::Area ? "area" : "great-circle")
               << "\ncruise_speed_mps=" << settings.cruiseSpeed << "\nprewarmup_all_advance=passed"
               << "\nwarmup_simulation_paused=" << !opts_.invokerMovingLoadCaptures << "\ndrain_simulation_paused=1"
               << "\nwarmup_ms=" << warmupMs << "\nwarmup_lod0_ready=" << invokers_.size()
               << "\nwarmup_full_ranges=" << warmupFullRanges
               << "\nsteady_simulation_s=" << ticks * dt << "\nsteady_wall_ms=" << steadyMs
               << "\nsteady_frames=" << frame << "\nsteady_fps=" << frame * 1000.0 / steadyMs
               << "\nsteady_ticks=" << ticks << "\nall_ticks_moving=" << expectedMoving
               << "\nmin_surface_displacement_m=" << minDistance << "\nmin_lod0_ready_while_moving=" << minReady
               << "\nready_before_drain=" << readyBeforeDrain << "\ndrain_ms=" << drainMs
               << "\nchanged_publications=" << publications << "\nbuilt_while_moving=" << built
               << "\nmodel_instances=" << (opts_.stressModelBaseline ? 0 : modelPlacements.size())
               << "\nwarmup_model_resident=" << warmupModels.first << "\nwarmup_model_voxel_bytes=" << warmupModels.second
               << "\nfinal_model_resident=" << finalModels.first << "\nfinal_model_voxel_bytes=" << finalModels.second
               << "\nmodel_prepare_p95_ms=" << percentile(modelPrepareTimes, 0.95)
               << "\necology_tiles=" << (ecology ? ecology->activeTiles : 0)
               << "\necology_fading_tiles=" << (ecology ? ecology->fadingTiles : 0)
               << "\necology_instances=" << (ecology ? ecology->instances.size() : 0)
               << "\nframe_p50_ms=" << percentile(frameTimes, 0.5) << "\nframe_p95_ms=" << percentile(frameTimes, 0.95)
               << "\ntick_p95_ms=" << percentile(tickTimes, 0.95) << "\nchanged_update_p95_ms=" << percentile(updateTimes, 0.95)
               << "\nfinal_lod0_ready=" << fineCount() << "\ntriangles=" << triangles_
               << "\nwarmup_moving=" << opts_.invokerMovingLoadCaptures
               << "\nwarmup_simulation_s=" << warmupSimulationSeconds
               << "\nworking_set_mib=" << memory.WorkingSetSize / (1024.0 * 1024.0)
               << "\npeak_working_set_mib=" << memory.PeakWorkingSetSize / (1024.0 * 1024.0)
               << "\nprivate_commit_mib=" << memory.PrivateUsage / (1024.0 * 1024.0)
               << "\nclouds=" << opts_.render.cloudsEnabled << "\natmosphere=" << opts_.render.atmosphereEnabled
               << "\nshadows=" << opts_.render.shadowsEnabled << "\ntaa=" << opts_.render.taaEnabled
               << "\nvsync=" << opts_.render.vsyncEnabled << "\nwarp=" << renderer_->isWarp()
               << "\nscenarios=passed\n";
        return 0;
    }

    void verifyInvokerCenters() {
        std::ofstream report(opts_.captures / "center-meshes.csv");
        report << "invoker,attached,lod0,ground_lod,error_m,collision\n";
        for (std::size_t i = 0; i < invokers_.size(); ++i) {
            const Vec point = invokerLodSources_[i], up = unit(point);
            Key owner;
            const auto ground = meshRay(world_->chunks, point + up * 2, point - up * 2, nullptr, &owner);
            const auto collision = world_->physics.ray(point + up * 2, point - up * 2);
            const bool fine = world_->hasFinestLod(point);
            const double error = ground.state == Hit::State::Contact ? length(ground.position - point) : -1;
            report << i + 1 << ',' << controlling_ << ',' << fine << ',' << owner.level << ',' << error << ','
                   << (collision.state == Hit::State::Contact) << '\n';
            if (!fine || ground.state != Hit::State::Contact || owner.level != 0 || error > 0.03 ||
                collision.state != Hit::State::Contact)
                throw std::runtime_error("Invoker " + std::to_string(i + 1) + " did not publish actual LOD0 mesh and collision");
        }
        report.close();
        for (int number : {8, 9, 12, 32, 64}) {
            if (number > int(invokers_.size())) continue;
            const Vec point = invokerLodSources_[std::size_t(number - 1)], up = unit(point);
            auto view = camera();
            view.eye = point + up * (2 * world_->voxelDensity() * world_->lod0Cells());
            view.forward = up * -1;
            view.right = frameAt(up)[0];
            view.up = cross(view.right, view.forward);
            view.settings.taaEnabled = view.settings.cloudsEnabled = view.settings.atmosphereEnabled = view.settings.shadowsEnabled = false;
            view.wireframe = view.lodTint = true;
            drawTerrain(view, {}, opts_.captures / ("fine-invoker-" + std::to_string(number) + ".bmp"));
        }
    }

    int captureInvokerLoading() {
        // Reproduce the actual control path, including an old update in flight:
        // Classic -> Mars -> increase count -> follow 8, 9 and 12 in order.
        selectCaptureItem(TerrainStyle, int(TerrainPreset::Mars));
        if (!world_->requestUpdate(invokerLodSources_, true, camera().eye, true, terrainForecast()))
            throw std::runtime_error("Could not start the pre-existing terrain update");
        auto settings = opts_.invoker;
        settings.count = opts_.clipmapCaptureCount;
        applyInvokerSettings(settings);
        captureLoadingTargets("pending");
        std::ofstream progress(opts_.captures / "loading-progress.csv");
        progress << "target,elapsed_ms,requested_invokers,published_lod0,working_set_mib,triangles\n";
        const auto start = Clock::now();
        for (int number : {8, 9, 12}) {
            if (number > int(invokers_.size())) continue;
            selectCaptureItem(CameraTarget, number);
            const auto targetStart = Clock::now();
            for (;;) {
                tick();
                if (const auto published = world_->pollUpdate([&] { return stagePreparedTerrain(false); })) {
                    applyTerrain(*published, false);
                    PROCESS_MEMORY_COUNTERS memory{};
#if VOXEL_PROFILING
                    GetProcessMemoryInfo(GetCurrentProcess(), &memory, sizeof(memory));
#endif
                    progress << number << ',' << milliseconds(start) << ','
                             << invokers_.size() << ','
                             << world_->hasFinestLod(invokerLodSources_[selected_]) << ','
                             << memory.WorkingSetSize / (1024.0 * 1024.0) << ',' << triangles_ << '\n';
                    progress.flush();
                }
                const auto& windows = world_->clipmapWindows();
                const bool ownFineWindow = std::any_of(windows.begin(), windows.end(), [&](const ClipmapWindow& window) {
                    return window.invoker == selected_ && window.lod == 0;
                });
                if (ownFineWindow && world_->hasFinestLod(invokerLodSources_[selected_]) && !world_->updatePending()) break;
                const auto view = camera();
                trackClipmapMotion(view.eye, dt);
                requestTerrainUpdate(view.eye);
                drawTerrain(view, {});
                if (milliseconds(targetStart) > 180000)
                    throw std::runtime_error("Following Invoker " + std::to_string(number) + " did not publish its clipmap within three minutes");
            }
        }
        captureLoadingTargets("published");
        for (int number : {8, 9, 12}) if (number <= int(invokers_.size())) {
            const std::size_t index = std::size_t(number - 1);
            if (!world_->hasFinestLod(invokerLodSources_[index]) || !invokerGround_[index].ready || invokerGround_[index].owner.level != 0)
                throw std::runtime_error("A requested Invoker has no published fine ground after focus loading");
        }
        return 0;
    }

    int captureClipmaps() {
        setInvokerCount(opts_.clipmapCaptureCount);
        if (!world_->requestUpdate(invokerLodSources_, true, camera().eye, true))
            throw std::runtime_error("Could not request distributed Invoker terrain");
        const auto starting = invokers_;
        const bool newPending = invokers_.size() > 2 && !world_->hasFinestLod(invokerLodSources_[2]);
        for (int frame = 0; frame < 600; ++frame) tick();
        if (newPending && opts_.invoker.cruiseSpeed > 0 &&
            (length(invokers_[2] - starting[2]) == 0 || invokerRoutes_[2].phase() == 0))
            throw std::runtime_error("A pending Invoker incorrectly stopped cruising before LOD0 publication");
        for (;;) {
            if (const auto published = world_->pollUpdate([&] { return stagePreparedTerrain(true); })) {
                applyTerrain(*published, false);
                bool fine = true;
                for (Vec source : invokerLodSources_) fine &= world_->hasFinestLod(source);
                if (!world_->streamingStatus().pending() && fine) break;
                requestTerrainUpdate(camera().eye);
            }
            drawTerrain(camera(), {});
            Sleep(1);
        }
        const double pendingPhase = invokers_.size() > 2 ? invokerRoutes_[2].phase() : 0;
        for (int frame = 0; frame < 120; ++frame) tick();
        if (invokers_.size() > 2 && opts_.invoker.cruiseSpeed > 0 && invokerRoutes_[2].phase() == pendingPhase)
            throw std::runtime_error("A pending Invoker did not resume cruise after LOD0 publication");
        std::ofstream report(opts_.captures / "clipmaps.csv");
        report << "invoker,lod,mesh_chunks,triangles,center_lod,ground_lod,ground_error_m\n";
        Layout layout;
        for (const auto& [key, chunk] : world_->chunks) layout.emplace(key, chunk->lod);
        for (std::size_t i = 0; i < invokers_.size(); ++i) {
            const Vec target = invokerLodSources_[i], up = unit(target);
            const auto axes = frameAt(up);
            Key groundOwner;
            const auto hit = meshRay(world_->chunks, target + up * 20000, target - up * 65536, nullptr, &groundOwner);
            const auto leaf = leafAt(layout, target);
            if (!leaf || leaf->level != 0 || hit.state != Hit::State::Contact || groundOwner.level != 0 ||
                length(hit.position - target) > 2 * world_->voxelDensity())
                throw std::runtime_error("Invoker " + std::to_string(i + 1) + " is missing its fine surface mesh");
            for (int lod = 0; lod < 8; ++lod) {
                const double radius = lodSideLength(lod0Cells_, voxelDensityShift(opts_.voxelDensity), lod) / 2;
                const Box box{target - splat(2 * radius), target + splat(2 * radius)};
                std::size_t count = 0, triangles = 0;
                for (Key key : intersectingLeaves(layout, box)) {
                    const auto& chunk = *world_->chunks.at(key);
                    if (chunk.lod != lod || chunk.meshEmpty()) continue;
                    ++count;
                    triangles += chunk.triangleCount();
                }
                report << i + 1 << ',' << lod << ',' << count << ',' << triangles << ','
                       << (leaf ? leaf->level : -1) << ','
                       << (hit.state == Hit::State::Contact ? groundOwner.level : -1) << ','
                       << (hit.state == Hit::State::Contact ? length(hit.position - target) : -1) << '\n';
            }
            report.flush();
            if (i > 3 && i != 7 && i != 31 && i != 127 && i + 1 != invokers_.size() &&
                hit.state == Hit::State::Contact && length(hit.position - target) < 1) continue;
            Camera view = camera();
            view.eye = target + up * (lodSideLength(lod0Cells_, voxelDensityShift(opts_.voxelDensity)) * 3.5);
            view.forward = up * -1;
            view.right = axes[0];
            view.up = cross(view.right, view.forward);
            view.sunDirection = unit(up + axes[0] * 0.4);
            view.nearPlane = 0.5;
            view.settings = RenderSettings{};
            view.settings.atmosphereEnabled = view.settings.shadowsEnabled = false;
            view.settings.cloudsEnabled = false;
            view.settings.taaEnabled = false;
            view.lodTint = true;
            view.wireframe = false;
            drawTerrain(view, {}, opts_.captures / ("invoker-" + std::to_string(i + 1) + "-lod.bmp"));
            view.wireframe = true;
            drawTerrain(view, {}, opts_.captures / ("invoker-" + std::to_string(i + 1) + "-wire.bmp"));
        }
        return 0;
    }

    void captureLoadingTargets(const char* stage) {
        std::ofstream report(opts_.captures / (std::string(stage) + ".csv"));
        report << "invoker,requested_count,terrain,finest_published,ground_lod,source_altitude,marker_altitude,camera_altitude,triangles\n";
        for (int number : {8, 9, 12}) {
            if (number > int(invokers_.size())) continue;
            selectCaptureItem(CameraTarget, number);
            auto view = camera();
            for (int frame = 0; frame < 4; ++frame) drawTerrain(view, {});
            const auto stem = std::string(stage) + "-invoker-" + std::to_string(number);
            drawTerrain(view, {}, opts_.captures / (stem + "-actual.bmp"));
            auto actualWire = view;
            actualWire.lodTint = actualWire.wireframe = true;
            drawTerrain(actualWire, {}, opts_.captures / (stem + "-actual-wire.bmp"));
            const auto& ground = invokerGround_[selected_];
            report << number << ',' << invokers_.size() << ',' << name(planet_.preset()) << ','
                   << world_->hasFinestLod(invokerLodSources_[selected_]) << ',' << (ground.ready ? ground.owner.level : -1) << ','
                   << length(invokerLodSources_[selected_]) - planetRadius << ',' << length(invokers_[selected_]) - planetRadius << ','
                   << length(view.eye) - planetRadius << ',' << triangles_ << '\n';
            const Vec target = invokerLodSources_[selected_], up = unit(target);
            view.eye = target + up * (lodSideLength(lod0Cells_, voxelDensityShift(opts_.voxelDensity)) * 3.5);
            view.forward = up * -1;
            view.right = frameAt(up)[0];
            view.up = cross(view.right, view.forward);
            view.nearPlane = 0.5;
            view.sunDirection = unit(up + view.right * 0.4);
            view.settings.atmosphereEnabled = view.settings.cloudsEnabled = view.settings.shadowsEnabled = view.settings.taaEnabled = false;
            view.lodTint = view.wireframe = true;
            drawTerrain(view, {}, opts_.captures / (stem + "-wire.bmp"));
            report.flush();
        }
    }

    void captureRemoteMars() {
        constexpr std::array directions{Vec{0.34, -0.82, 0.46}, Vec{0.83, 0.52, -0.20}};
        for (std::size_t i = 0; i < directions.size(); ++i) {
            const Vec direction = unit(directions[i]);
            const Vec target = planet_.surface(direction);
            const auto local = frameAt(direction);
            Camera remote = camera();
            remote.eye = target + direction * 1760 + local[0] * 950;
            remote.forward = unit(target - remote.eye);
            remote.right = unit(cross(remote.forward, direction));
            remote.up = cross(remote.right, remote.forward);
            remote.nearPlane = 8;
            finishTerrainUpdate(world_->update({target}, true, remote.eye), false);
            if (!world_->hasFinestLod(target) ||
                world_->physics.ray(target + direction * 300, target - direction * 300).state != Hit::State::Contact)
                throw std::runtime_error("Remote Mars terrain did not publish fine collision coverage");
            drawTerrain(remote, {}, opts_.captures / ("grid-mars-remote-" + std::to_string(i + 1) + ".bmp"));
        }
    }

    void selectCaptureItem(int command, int item) {
        const HWND field = combo(command);
        if (SendMessageW(field, CB_SETCURSEL, WPARAM(item), 0) == CB_ERR)
            throw std::runtime_error("Unable to select a viewer dropdown item");
        SendMessageW(window_, WM_COMMAND, MAKEWPARAM(command, CBN_SELENDOK), reinterpret_cast<LPARAM>(field));
        if (std::exchange(pending_, 0) != command) throw std::runtime_error("Viewer dropdown did not dispatch its selection");
        action(command);
    }

    void captureInvokerControls() {
        const auto surfaceDistance = [](Vec a, Vec b) {
            const Vec u = unit(a), v = unit(b);
            return length(a) * std::atan2(length(cross(u, v)), dot(u, v));
        };
        const auto verifyGround = [&](std::size_t index) {
            const auto& ground = invokerGround_[index];
            if (!ground.ready) throw std::runtime_error("An Invoker did not find the published planetary surface");
            const Vec position = invokers_[index], up = unit(position);
            const Vec normal = unit(cross(ground.support.vertices[1] - ground.support.vertices[0],
                                          ground.support.vertices[2] - ground.support.vertices[0]));
            if (dot(up, normal) <= 0 ||
                std::abs(dot(position - up * invokerGroundClearance - ground.support.vertices[0], normal)) > 0.001)
                throw std::runtime_error("An Invoker was placed below or away from its visible terrain triangle");
        };
        for (std::size_t i = 0; i < invokers_.size(); ++i) verifyGround(i);
        // Exercise 10000 live navigation states and the last camera target,
        // then restore the small test scene before asking for terrain updates.
        // This is a count/state test, not a 10000-window terrain stress test.
        const auto originalSettings = opts_.invoker;
        const auto originalPositions = invokers_;
        const auto originalBodies = shapes_.size();
        auto maximum = originalSettings;
        maximum.count = maxInvokerCount;
        applyInvokerSettings(maximum);
        for (std::size_t i = 0; i < invokers_.size(); ++i) verifyGround(i);
        if (invokers_.size() != maxInvokerCount || returning_.size() != maxInvokerCount ||
            invokerRoutes_.size() != maxInvokerCount || shapes_.size() != originalBodies ||
            SendMessageW(combo(CameraTarget), CB_GETCOUNT, 0, 0) != maxInvokerCount + 1)
            throw std::runtime_error("10000 Invokers did not allocate coherent navigation states and camera targets");
        for (std::size_t i = 0; i < originalPositions.size(); ++i)
            if (length(invokers_[i] - originalPositions[i]) != 0)
                throw std::runtime_error("Growing the Invoker count moved an existing Invoker");
        selectCaptureItem(CameraTarget, maxInvokerCount);
        moveInvoker(1, 0, dt, false);
        const Vec last = invokers_.back();
        tick();
        if (selected_ != maxInvokerCount - 1 || !controlling_ || length(invokers_.back() - last) != 0)
            throw std::runtime_error("The 10000th Invoker could not be controlled independently");
        applyInvokerSettings(originalSettings);
        if (controlling_ || selected_ >= invokers_.size() || returning_.size() != invokers_.size() ||
            invokerRoutes_.size() != invokers_.size() || shapes_.size() != originalBodies)
            throw std::runtime_error("Shrinking the Invoker count did not safely detach the removed target");
        for (int frame = 0; frame < 60; ++frame) {
            const auto previous = invokers_;
            tick();
            for (std::size_t i = 0; i < invokers_.size(); ++i)
                if (surfaceDistance(previous[i], invokers_[i]) > opts_.invoker.cruiseSpeed * dt + 1e-5)
                    throw std::runtime_error("Automatic Invoker cruise exceeded configured speed");
        }
        const auto bodyCount = shapes_.size();
        const Vec first = invokers_.front();
        auto settings = opts_.invoker;
        settings.count = 3;
        applyInvokerSettings(settings);
        if (invokers_.size() != 3 || length(invokers_.front() - first) != 0 || shapes_.size() != bodyCount ||
            SendMessageW(combo(CameraTarget), CB_GETCOUNT, 0, 0) != 4)
            throw std::runtime_error("Changing Invoker count did not preserve the scene and update the camera list");
        const Vec pendingPosition = invokers_[2];
        const double pendingPhase = invokerRoutes_[2].phase();
        const bool pendingFine = !world_->hasFinestLod(invokerLodSources_[2]);
        tick();
        if (pendingFine && opts_.invoker.cruiseSpeed > 0 &&
            (length(invokers_[2] - pendingPosition) == 0 || invokerRoutes_[2].phase() == pendingPhase))
            throw std::runtime_error("Autonomous cruise was paused by a missing starting LOD0");
        updateTerrain(false);
        const double readyPhase = invokerRoutes_[2].phase();
        tick();
        if (opts_.invoker.cruiseSpeed > 0 && invokerRoutes_[2].phase() == readyPhase)
            throw std::runtime_error("Publishing LOD0 did not resume autonomous cruise");

        selectCaptureItem(CameraTarget, 2);
        if (!controlling_ || !surface_ || freeView_ || selected_ != 1 ||
            (GetActiveWindow() == window_ && GetFocus() != viewport_))
            throw std::runtime_error("Camera selection did not follow the selected Invoker");
        const Vec followed = invokers_[1];
        const double followedPhase = invokerRoutes_[1].phase();
        tick();
        if (manualControl_ || (opts_.invoker.cruiseSpeed > 0 &&
            (invokerRoutes_[1].phase() == followedPhase || length(invokers_[1] - followed) == 0)))
            throw std::runtime_error("Following an Invoker incorrectly paused its autonomous cruise");
        const Vec start = invokers_[1];
        const double baseSpeed = opts_.invoker.controlSpeed;
        if (!key(VK_ADD, true) || opts_.invoker.controlSpeed <= baseSpeed ||
            !key(VK_SUBTRACT, true) || std::abs(opts_.invoker.controlSpeed - baseSpeed) > 1e-10 ||
            length(invokers_[1] - start) != 0)
            throw std::runtime_error("Numpad +/- did not adjust controlled speed without moving the Invoker");
        moveInvoker(1, 1, 1, false);
        Vec driven = invokers_[1];
        const auto& support = invokerGround_[1];
        const Vec normal = unit(cross(support.support.vertices[1] - support.support.vertices[0],
                                      support.support.vertices[2] - support.support.vertices[0]));
        const double groundError = dot(driven - unit(driven) * invokerGroundClearance - support.support.vertices[0], normal);
        if (std::abs(surfaceDistance(start, driven) - baseSpeed) > 0.01 || !support.ready || std::abs(groundError) > 0.001)
            throw std::runtime_error("Invoker movement did not follow the ground at the configured speed; arc=" +
                std::to_string(surfaceDistance(start, driven)) + ", speed=" + std::to_string(baseSpeed) +
                ", mesh height error=" + std::to_string(groundError));
        const double heldPhase = invokerRoutes_[1].phase();
        tick();
        if (length(invokers_[1] - driven) != 0 || invokerRoutes_[1].phase() != heldPhase)
            throw std::runtime_error("Control did not pause the selected Invoker's route");

        updateTerrain(true);
        driven = invokers_[1];
        if (!world_->hasFinestLod(invokerLodSources_[1])) throw std::runtime_error("Controlled Invoker did not drive terrain LOD");
        buildObjects();
        drawTerrain(camera(), objects_, opts_.captures / "invoker-control.bmp");

        if (!key(VK_ESCAPE, true) || controlling_ || !returning_[1] || length(invokers_[1] - driven) != 0)
            throw std::runtime_error("Detaching did not start the Invoker's return from its current position");
        Vec route = planet_.surface(invokerRoutes_[1].direction(opts_.invoker));
        InvokerGround routeGround;
        groundOnTerrain(route, routeGround);
        if (opts_.invoker.returnSpeed == 0) {
            tick();
            if (length(invokers_[1] - driven) != 0) throw std::runtime_error("Zero return speed did not pause returning");
            settings = opts_.invoker;
            settings.returnSpeed = 3;
            applyInvokerSettings(settings);
        }
        const int returnFrames = int(std::ceil(surfaceDistance(driven, route) / opts_.invoker.returnSpeed / dt)) + 60;
        for (int i = 0; i < returnFrames && returning_[1]; ++i) {
            const Vec before = invokers_[1];
            tick();
            if (surfaceDistance(before, invokers_[1]) > opts_.invoker.returnSpeed * dt + 1e-5 ||
                invokerRoutes_[1].phase() != heldPhase)
                throw std::runtime_error("Returning did not respect its speed and frozen route");
        }
        if (returning_[1] || length(invokers_[1] - route) > 1e-5)
            throw std::runtime_error("Detached Invoker did not rejoin its route");

        const auto beforeMode = invokers_;
        settings = opts_.invoker;
        settings.mode = settings.mode == InvokerCruiseMode::Area ? InvokerCruiseMode::GreatCircle : InvokerCruiseMode::Area;
        settings.patrolRadius = 50;
        applyInvokerSettings(settings);
        for (std::size_t i = 0; i < invokers_.size(); ++i)
            if (length(invokers_[i] - beforeMode[i]) != 0)
                throw std::runtime_error("Changing cruise mode moved an existing Invoker");
        tick();
        for (std::size_t i = 0; i < invokers_.size(); ++i)
            if (surfaceDistance(beforeMode[i], invokers_[i]) > settings.cruiseSpeed * dt + 1e-5)
                throw std::runtime_error("Cruise mode transition exceeded the configured speed");
        selectCaptureItem(CameraTarget, 3);
        settings.count = 1;
        applyInvokerSettings(settings);
        if (controlling_ || selected_ != 0 || invokers_.size() != 1 || shapes_.size() != bodyCount ||
            SendMessageW(combo(CameraTarget), CB_GETCURSEL, 0, 0) != 0)
            throw std::runtime_error("Removing the controlled Invoker did not safely detach the camera");
    }

    void action(int command) {
        if (command >= Mesh && command <= Vdb) {
            if (!opts_.clipmap && command == Dag) return;
            opts_.clipmap = true;
            if (method_ != command - Mesh) {
                method_ = command - Mesh;
                rebuild();
            } else world_->setClipmapEnabled(true);
        } else if (command == UseClipmap) {
            opts_.clipmap = !opts_.clipmap;
            world_->setClipmapEnabled(opts_.clipmap);
#if VOXEL_PROFILING
        } else if (command == CpuStats) {
            if (cpuProfiler_) cpuProfiler_->toggle();
        } else if (command == GpuStats) {
            if (gpuProfiler_) gpuProfiler_->toggle();
        } else if (command == PerfCapture) {
            togglePerf();
#endif
        } else if (command == Trajectories) {
            openTrajectoryManager();
        } else if (command == Density) {
            const auto selected = SendMessageW(combo(Density), CB_GETCURSEL, 0, 0);
            if (selected >= 0 && selected < LRESULT(voxelDensities.size())) {
                opts_.voxelDensity = voxelDensities[std::size_t(selected)];
                world_->setVoxelDensity(opts_.voxelDensity);
            }
        } else if (command == CameraTarget) {
            const auto selected = SendMessageW(combo(CameraTarget), CB_GETCURSEL, 0, 0);
            if (selected >= 0) selectCameraTarget(std::size_t(selected));
        } else if (command == TerrainStyle) {
            const auto selected = SendMessageW(combo(TerrainStyle), CB_GETCURSEL, 0, 0);
            if (selected >= 0 && selected < LRESULT(terrainPresets.size())) {
                const auto preset = terrainPresets[std::size_t(selected)];
                if (preset != opts_.terrain) {
                    const bool wasEcology = opts_.terrain == TerrainPreset::Ecology;
                    if (preset == TerrainPreset::Ecology) standardShadowResolution_ = opts_.render.shadowResolution;
                    const auto defaults = defaultRenderSettings(preset);
                    if (opts_.render.cloudsEnabled && defaults.cloudSeaStrength>0)
                        renderer_->prepareCloudWeather(preset,opts_.cloudWeatherSeed.value_or(opts_.seed));
                    Planet next(opts_.seed, preset);
                    // The old streamer holds a reference to this planet. Join
                    // its work before installing the new procedural field.
                    birds_.reset();
                    wildlife_.reset();
                    ecology_.reset();
                    world_.reset();
                    planet_ = std::move(next);
                    opts_.terrain = preset;
                    renderer_->setMaterialEdits(materialPaint_[std::size_t(preset)]);
                    for (const auto field : terrainRenderFields) opts_.render.*field = defaults.*field;
                    if (preset == TerrainPreset::Ecology) opts_.render.shadowResolution = defaults.shadowResolution;
                    else if (wasEcology) opts_.render.shadowResolution = standardShadowResolution_;
                    freeView_ = false;
                    if (preset == TerrainPreset::Ecology) surface_ = true;
                    rebuild();
                }
            }
        } else if (command == RangeSettings) {
            if (editLodRanges(window_, lod0Cells_, voxelDensityShift(opts_.voxelDensity))) {
                setLod0Cells(lod0Cells_);
            }
        } else if (command == InvokerOptions) {
            auto settings = opts_.invoker;
            if (editInvokerSettings(window_, settings)) applyInvokerSettings(settings);
        } else if (command == GraphicsSettings) {
            auto next = opts_.render;
            if (editRenderSettings(window_, next, defaultRenderSettings(opts_.terrain))) {
                try {
                    renderer_->setShadowResolution(next.shadowResolution);
                    renderer_->resetTemporalHistory();
                    opts_.render = next;
                    flight_.setSurfaceMode(opts_.render.freeCameraSurfaceMode);
                    constrainFreeCamera();
                } catch (const std::exception& error) {
                    const auto message = std::string("Could not apply the requested shadow-map size.\n") + error.what();
                    MessageBoxA(window_, message.c_str(), "Render settings", MB_OK | MB_ICONERROR);
                }
            }
        } else if (command == View) {
            detachWolf(false);
            freeView_ = false;
            detachInvoker();
            surface_ = !surface_;
        } else if (command == FreeView) {
            if (!freeView_) {
                const Camera current = camera();
                detachWolf(false);
                detachInvoker();
                flight_.setSurfaceMode(opts_.render.freeCameraSurfaceMode);
                flight_.reset(current.eye, current.forward, current.up);
                const double altitude = length(current.eye) - length(planet_.surface(unit(current.eye)));
                flightSpeed_ = std::clamp(altitude * 0.05, 1.0, 1000000.0);
            }
            freeView_ = !freeView_;
            constrainFreeCamera();
        } else if (command == SurfaceFree) {
            opts_.render.freeCameraSurfaceMode = !opts_.render.freeCameraSurfaceMode;
            flight_.setSurfaceMode(opts_.render.freeCameraSurfaceMode);
        } else if (command == Tint) lodTint_ = !lodTint_;
        else if (command == Wireframe) wireframe_ = !wireframe_;
        else if (command == Atmosphere) opts_.render.atmosphereEnabled = !opts_.render.atmosphereEnabled;
        else if (command == Clouds) opts_.render.cloudsEnabled = !opts_.render.cloudsEnabled;
        else if (command == Shadows) opts_.render.shadowsEnabled = !opts_.render.shadowsEnabled;
        else if (command == Ranges) {
            showRanges_ = !showRanges_;
            refreshRanges();
        }
        else if (command == Pause) paused_ = !paused_;
        else if (command == Drop) {
            detachWolf(false);
            freeView_ = false;
            surface_ = true;
            spawn(int(selected_));
        } else if (command == Reset) {
            detachWolf(false);
            selectedWolf_ = 0;
            freeView_ = false;
            selected_ = 0;
            yaw_ = 0.13;
            pitch_ = 0.16;
            orbitDistance_ = 2.5 * planetRadius;
            surfaceDistance_ = defaultSurfaceDistance;
            followDistance_ = defaultFollowDistance;
            bearing_ = 0.42;
            elevation_ = 0.90;
            paused_ = false;
            rebuild();
        }
        syncCameraTarget();
        repaintButtons();
        updateFooter();
        SetFocus(viewport_);
    }

    std::filesystem::path modelFile(bool save) const {
        wchar_t path[4096]{};
        OPENFILENAMEW dialog{};
        dialog.lStructSize = sizeof(dialog);
        dialog.hwndOwner = window_;
        dialog.lpstrFile = path;
        dialog.nMaxFile = DWORD(std::size(path));
        dialog.lpstrFilter = save ? L"VoxelWorld model scene (*.vmodels)\0*.vmodels\0" : L"Wavefront OBJ (*.obj)\0*.obj\0";
        dialog.lpstrDefExt = save ? L"vmodels" : L"obj";
        dialog.Flags = OFN_EXPLORER | OFN_NOCHANGEDIR | OFN_PATHMUSTEXIST |
                       (save ? OFN_OVERWRITEPROMPT : OFN_FILEMUSTEXIST);
        return (save ? GetSaveFileNameW(&dialog) : GetOpenFileNameW(&dialog)) ? std::filesystem::path(path) : std::filesystem::path{};
    }

    void publishModelEdits() {
        world_->setModelInstances(modelInstances_);
        requestTerrainUpdate(camera().eye);
        navPreview_.clear();
    }

    void pickEcologyAt(POINT point) {
        if (wildlife_) {
            RECT rect{};
            GetClientRect(viewport_, &rect);
            const double w = std::max(1.0, double(rect.right - rect.left));
            const double h = std::max(1.0, double(rect.bottom - rect.top));
            const double yScale = Camera::projectionScale;
            const double xScale = Camera::projectionScale * h / w;
            const double ndcX = (2.0 * (double(point.x) + 0.5) / w) - 1.0;
            const double ndcY = 1.0 - (2.0 * (double(point.y) + 0.5) / h);
            const Camera view = camera();
            const Vec rayDir = unit(view.forward + view.right * (ndcX / xScale) + view.up * (ndcY / yScale));
            if (const auto wolfId = wildlife_->pickWolf(view.eye, rayDir, 160.0)) {
                selectedModel_ = selectedEcology_ = 0;
                selectedWolf_ = *wolfId;
                if (controllingWolf_) {
                    attachToWolf(*wolfId);
                } else {
                    const auto info = wildlife_->findWolf(*wolfId);
                    modelStatus_ = L"Selected Wolf #" + std::to_wstring(*wolfId) +
                        (info && info->isAlpha ? L" (Alpha)" : L"") +
                        L" | Press G to attach camera & control";
                    updateFooter();
                }
                return;
            }
            if (!controllingWolf_ && selectedWolf_ != 0) {
                selectedWolf_ = 0;
                modelStatus_.clear();
                updateFooter();
            }
        }
        if (!freeView_ || !ecology_ || !ecology_->snapshot()) return;
        const auto& snapshot = *ecology_->snapshot();
        const auto index = renderer_->pickEcology(point.x, point.y);
        selectedModel_ = selectedEcology_ = 0;
        modelStatus_.clear();
        if (index) {
            const auto it = std::lower_bound(snapshot.objects.begin(), snapshot.objects.end(), *index,
                [](EcologyObject object, std::uint32_t value) { return object.index < value; });
            if (it != snapshot.objects.end() && it->index == *index) {
                selectedEcology_ = it->id;
                const auto kind = PlantKind(snapshot.instances[*index].kind);
                modelStatus_ = (ecologyTree(kind) ? L"Selected tree " : L"Selected stone ") +
                    std::to_wstring(selectedEcology_);
            }
        }
        updateFooter();
    }

    void navigationPick(Hit hit) {
        if (hit.state != Hit::State::Contact) {
            modelStatus_ = L"Aim the camera at a walkable surface";
            return;
        }
        if (!navStart_) {
            navStart_ = hit.position;
            navPreview_ = {hit.position};
            modelStatus_ = L"Navigation start set. Aim at the goal and press F11";
            return;
        }
        const Vec start = *navStart_, end = hit.position;
        if (length(end - start) > 30) {
            modelStatus_ = L"Navigation preview supports goals within 30 m";
            return;
        }
        GroundNavigation navigation(*world_, navigationRegionBetween(start, end));
        auto path = navigation.path(start, end);
        const auto state = path.state;
        navPreview_ = std::move(path.points);
        if (state == NavigationPath::State::Found) {
            navStart_.reset();
            modelStatus_ = L"Navigation path: " + std::to_wstring(navPreview_.size()) + L" points";
        } else if (state == NavigationPath::State::Pending) {
            modelStatus_ = L"Navigation needs more collision data. Press F11 to retry";
        } else {
            navStart_.reset();
            modelStatus_ = L"No ground path inside the preview region";
        }
    }

    void modelCommand(WPARAM command) {
        try {
            if (command == VK_F5) {
                const auto file = modelFile(false);
                if (file.empty()) return;
                const bool cached = modelAsset_ && modelAsset_->source() == std::filesystem::absolute(file).lexically_normal();
                if (!cached) {
                    for (const auto& placed : modelInstances_) if (placed.asset->source() == std::filesystem::absolute(file).lexically_normal()) {
                        modelAsset_ = placed.asset;
                        break;
                    }
                    if (!modelAsset_ || modelAsset_->source() != std::filesystem::absolute(file).lexically_normal())
                        modelAsset_ = ModelAsset::loadObj(file, opts_.modelSpacing, opts_.modelCoarsestSpacing);
                }
                modelStatus_ = modelAsset_->source().filename().wstring() + L" ready. Aim at terrain and press F6";
            } else if (command == 'S') {
                const auto file = opts_.modelScene.empty() ? modelFile(true) : opts_.modelScene;
                if (file.empty()) return;
                saveModelScene(file, modelInstances_);
                opts_.modelScene = file;
                modelStatus_ = L"Saved " + file.filename().wstring();
            } else if (command == VK_F12) {
                navStart_.reset();
                navPreview_.clear();
                modelStatus_.clear();
            } else {
                const auto view = camera();
                const auto aim = view.eye + view.forward * (2 * planetRadius);
                if (command == VK_F7 || command == VK_F11) {
                    const auto hit = world_->physics.ray(view.eye, aim);
                    if (command == VK_F11) navigationPick(hit);
                    else {
                        const auto id = hit.state == Hit::State::Contact ? hit.instance : 0;
                        selectedModel_ = hit.ecology ? 0 : id;
                        selectedEcology_ = hit.ecology ? id : 0;
                        modelStatus_ = id ? L"Selected instance " + std::to_wstring(id) : L"No model under screen center";
                    }
                } else {
                    const auto selected = std::find_if(modelInstances_.begin(), modelInstances_.end(),
                        [&](const auto& model) { return model.id == selectedModel_; });
                    if (command == VK_F6 || command == VK_F8) {
                        const bool create = command == VK_F6;
                        if ((create && !modelAsset_) || (!create && selected == modelInstances_.end())) {
                            modelStatus_ = create ? L"Import an OBJ with F5" : L"Pick a model with F7";
                        } else {
                            const auto hit = (GetKeyState(VK_CONTROL) & 0x8000)
                                ? Hit{Hit::State::Contact, 0, view.eye + view.forward * 5}
                                : world_->physics.terrainRay(view.eye, aim);
                            if (hit.state != Hit::State::Contact) {
                                modelStatus_ = L"Aim the camera at terrain";
                            } else {
                                ModelInstance instance = create ? ModelInstance{nextModelId_, modelAsset_, {}} : *selected;
                                auto& pose = instance.transform;
                                const auto frame = frameAt(unit(hit.position));
                                const auto old = frameAt(unit(pose.position));
                                const double yaw = create ? 0 : std::atan2(dot(pose.axes[0], old[1]), dot(pose.axes[0], old[0]));
                                pose.axes = {frame[0] * std::cos(yaw) + frame[1] * std::sin(yaw),
                                             frame[1] * std::cos(yaw) - frame[0] * std::sin(yaw), frame[2]};
                                const auto box = instance.asset->bounds();
                                const Vec pivot{box.center().x, box.center().y, box.lo.z};
                                pose.position = hit.position - pose.direction(pivot) * pose.scale;
                                if (!pose.valid()) throw std::invalid_argument("Model placement is outside world bounds");
                                if (create && nextModelId_ == UINT64_MAX) throw std::overflow_error("Model ID space exhausted");
                                if (create) { modelInstances_.push_back(instance); ++nextModelId_; }
                                else *selected = instance;
                                selectedModel_ = instance.id;
                                selectedEcology_ = 0;
                                modelStatus_ = L"Placed instance " + std::to_wstring(instance.id);
                                publishModelEdits();
                            }
                        }
                    } else if (selected != modelInstances_.end()) {
                        if (command == VK_DELETE) {
                            modelInstances_.erase(selected);
                            selectedModel_ = 0;
                            modelStatus_ = L"Removed model";
                        } else {
                            auto& pose = selected->transform;
                            const auto box = selected->asset->bounds();
                            const Vec pivot{box.center().x, box.center().y, box.lo.z};
                            const auto center = pose.point(pivot);
                            const bool reverse = (GetKeyState(VK_SHIFT) & 0x8000) != 0;
                            if (command == VK_F9) {
                                const double angle = (reverse ? -1 : 1) * pi / 12;
                                const auto x = pose.axes[0], y = pose.axes[1];
                                pose.axes[0] = x * std::cos(angle) + y * std::sin(angle);
                                pose.axes[1] = y * std::cos(angle) - x * std::sin(angle);
                            } else pose.scale = std::clamp(pose.scale * (reverse ? 0.8 : 1.25), 0.01, 100.0);
                            pose.position = center - pose.direction(pivot) * pose.scale;
                            modelStatus_ = L"Updated instance " + std::to_wstring(selected->id);
                        }
                        publishModelEdits();
                    }
                }
            }
            updateFooter();
        } catch (const std::exception& e) {
            MessageBoxA(window_, e.what(), "VoxelWorld Models", MB_OK | MB_ICONERROR);
        }
    }

    bool key(WPARAM code, bool first) {
        if (first && code==VK_RETURN && freeView_ && opts_.terrain==TerrainPreset::Ecology &&
            (GetKeyState(VK_CONTROL)&0x8000)) {
            const auto view=camera();
            trajectory_.active=false;
            moveEcologyView(view,planet_.surface(unit(view.eye)));
            attachGroundInvoker(view.forward);
            requestTerrainUpdate(camera().eye);
            return true;
        }
#if VOXEL_PROFILING
        if (code=='P' && (GetKeyState(VK_CONTROL)&0x8000) && (GetKeyState(VK_SHIFT)&0x8000)) {
            if (first) togglePerf();
            return true;
        }
#endif
        if (first && opts_.terrain == TerrainPreset::Ecology && code == '0' &&
            (GetKeyState(VK_CONTROL) & 0x8000)) {
            toggleOrbitToCtrl6Trajectory();
            return true;
        }
        if (first && opts_.terrain == TerrainPreset::Ecology && code >= '1' && code <= '8' &&
            (GetKeyState(VK_CONTROL) & 0x8000)) {
            trajectory_.active = false;
            const auto [view,ground]=code<='5' ? [&] {
                const auto biome=biomes[std::size_t(code-'1')];
                return std::pair{ecologyView(biome),planet_.surface(planet_.ecologySite(biome))};
            }() : alpineView(int(code-'6'));
            moveEcologyView(view,ground);
            if (code=='3' && snowTrail_) attachGroundInvoker(snowTrail_->forward);
            requestTerrainUpdate(camera().eye);
            return true;
        }
        if (first && code == VK_F11 && !(GetKeyState(VK_CONTROL) & 0x8000)) {
            toggleFullscreen();
            return true;
        }
        if (first && ((code >= VK_F5 && code <= VK_F12) || code == VK_DELETE ||
                      (code == 'S' && (GetKeyState(VK_CONTROL) & 0x8000)))) {
            modelCommand(code);
            return true;
        }
        if (code == VK_ESCAPE) {
            if (first) {
                if (trajectory_.active) {
                    trajectory_.active = false;
                    trajectory_.paused = false;
                    updateFooter();
                } else if (controllingWolf_) {
                    const std::uint64_t id = selectedWolf_;
                    detachWolf(true);
                    modelStatus_ = L"Detached from Wolf #" + std::to_wstring(id) + L" | Press G to re-attach";
                    repaintButtons();
                    updateFooter();
                } else if (selectedWolf_ || selectedModel_ || selectedEcology_) {
                    selectedWolf_ = 0;
                    selectedModel_ = selectedEcology_ = 0;
                    modelStatus_.clear();
                    updateFooter();
                } else if (controlling_) action(View);
                else if (freeView_) return true;
                else PostMessageW(window_, WM_CLOSE, 0, 0);
            }
            return true;
        }
        if ((freeView_ || controlling_ || controllingWolf_) && (code == 'W' || code == 'A' || code == 'S' || code == 'D' || code == VK_SHIFT)) return true;
        if ((freeView_ || controllingWolf_) && (code == 'Q' || code == 'E')) return true;
        if (!first) return false;
        if (controlling_ && (code == VK_ADD || code == VK_SUBTRACT)) {
            opts_.invoker.controlSpeed = adjustedInvokerControlSpeed(opts_.invoker.controlSpeed, code == VK_ADD);
            updateFooter();
            return true;
        }
        if (code >= '1' && code <= '4') action(int(code - '1' + Mesh));
        else if (code == 'F') action(View);
        else if (code == 'L') action(Tint);
        else if (code == 'K') {
            if (!world_->clipmapEnabled() && (GetKeyState(VK_SHIFT) & 0x8000)) {
                const auto counts = world_->lodCounts();
                for (int i = 1; i <= lodCount; ++i) {
                    const int next = (rangeDebugLod_ + i) % lodCount;
                    if (counts[next]) { rangeDebugLod_ = next; break; }
                }
                showRanges_ = true;
                refreshRanges();
                repaintButtons();
                updateFooter();
            } else action(Ranges);
        }
        else if (code == VK_F2) action(Wireframe);
        else if (code == VK_F3) { opts_.render.vsyncEnabled = !opts_.render.vsyncEnabled; updateFooter(); }
        else if (code == VK_F4) {opts_.render.freeCameraGroundGuard=!opts_.render.freeCameraGroundGuard;constrainFreeCamera();updateFooter();}
        else if (code == 'P') {
            auto& paint=materialPaint_[std::size_t(opts_.terrain)];
            if(GetKeyState(VK_CONTROL)&0x8000)paint.clear();
            else {
                const auto view=camera();const auto hit=meshRay(world_->chunks,view.eye,view.eye+view.forward*100000.0);
                if(hit.state!=Hit::State::Contact)return true;
                paint.push_back({hit.position-view.planetCenter,opts_.render.surfaceBrushRadius,unsigned(opts_.render.surfacePaintLayer),1});
            }
            renderer_->setMaterialEdits(paint);updateFooter();
        }
        else if (code == 'Y' && (GetKeyState(VK_CONTROL)&0x8000)) {
            opts_.render.skyLightEnabled=!opts_.render.skyLightEnabled;
            updateFooter();
        }
        else if (code == 'G' && (GetKeyState(VK_CONTROL)&0x8000)) {
            if (GetKeyState(VK_SHIFT) & 0x8000) {
#if VOXEL_PROFILING
                if (gpuProfiler_) gpuProfiler_->toggle();
                repaintButtons();
#endif
            } else {
                opts_.render.renderDebug=RenderDebug((unsigned(opts_.render.renderDebug)+1)%unsigned(RenderDebug::Count));
                updateFooter();
            }
        }
        else if (code == 'G') {
            toggleWolfControl();
        }
        else if (code == 'O' && (GetKeyState(VK_CONTROL)&0x8000)) {
            opts_.render.renderDebug=opts_.render.renderDebug==RenderDebug::Overdraw?RenderDebug::Off:RenderDebug::Overdraw;
            updateFooter();
        }
        else if (code == 'H') action(Atmosphere);
        else if (code == 'V') action(Clouds);
        else if (code == 'J') action(Shadows);
        else if (code == VK_OEM_4 || code == VK_OEM_6) {
            opts_.render.exposureEV = std::clamp(opts_.render.exposureEV + (code == VK_OEM_6 ? 0.5 : -0.5),
                                                hdrParameters.front().minimum, hdrParameters.front().maximum);
            updateFooter();
        }
        else if (code == 'C') {
            if ((GetKeyState(VK_CONTROL) & 0x8000) && (GetKeyState(VK_SHIFT) & 0x8000)) {
#if VOXEL_PROFILING
                if (cpuProfiler_) cpuProfiler_->toggle();
                repaintButtons();
#endif
            } else if (!(GetKeyState(VK_CONTROL) & 0x8000)) {
                action(FreeView);
            }
        }
        else if (code == 'U') action(SurfaceFree);
        else if (code == 'B') action(Drop);
        else if (code == 'R' && (GetKeyState(VK_CONTROL) & 0x8000)) {
            if (recorder_.active) stopAndSaveRecording();
            else startRecordingTrajectory();
        }
        else if (code == 'T' && (GetKeyState(VK_CONTROL) & 0x8000)) {
            openTrajectoryManager();
        }
        else if (code == 'R') action(Reset);
        else if (code == VK_SPACE) {
            if (trajectory_.active) { trajectory_.paused = !trajectory_.paused; updateFooter(); }
            else action(Pause);
        }
        else if (code == VK_TAB) {
            SendMessageW(combo(CameraTarget), CB_SETCURSEL, (selected_ + 1) % invokers_.size() + 1, 0);
            action(CameraTarget);
        } else return false;
        return true;
    }

    void setUiControlsVisible(bool visible) {
        const int cmd = visible ? SW_SHOW : SW_HIDE;
        for (HWND button : buttons_) if (button) ShowWindow(button, cmd);
        for (const auto& control : combos_) {
            if (control.label) ShowWindow(control.label, cmd);
            if (control.field) ShowWindow(control.field, cmd);
        }
        for (HWND button : footerButtons_) if (button) ShowWindow(button, cmd);
        if (footerText_) ShowWindow(footerText_, cmd);
    }

    void toggleFullscreen() {
        if (!window_ || !viewport_) return;
        if (!fullscreen_) {
            windowedStyle_ = GetWindowLongPtrW(window_, GWL_STYLE);
            windowedExStyle_ = GetWindowLongPtrW(window_, GWL_EXSTYLE);
            windowedPlacement_.length = sizeof(WINDOWPLACEMENT);
            GetWindowPlacement(window_, &windowedPlacement_);
            MONITORINFO monitor{};
            monitor.cbSize = sizeof(monitor);
            GetMonitorInfoW(MonitorFromWindow(window_, MONITOR_DEFAULTTONEAREST), &monitor);
            fullscreen_ = true;
            setUiControlsVisible(false);
            SetWindowLongPtrW(window_, GWL_STYLE,
                              windowedStyle_ & ~(WS_CAPTION | WS_THICKFRAME | WS_MINIMIZEBOX | WS_MAXIMIZEBOX | WS_SYSMENU));
            SetWindowLongPtrW(window_, GWL_EXSTYLE,
                              windowedExStyle_ & ~(WS_EX_DLGMODALFRAME | WS_EX_WINDOWEDGE | WS_EX_CLIENTEDGE | WS_EX_STATICEDGE));
            SetWindowPos(window_, HWND_TOP,
                         monitor.rcMonitor.left, monitor.rcMonitor.top,
                         monitor.rcMonitor.right - monitor.rcMonitor.left,
                         monitor.rcMonitor.bottom - monitor.rcMonitor.top,
                         SWP_NOOWNERZORDER | SWP_FRAMECHANGED | SWP_SHOWWINDOW);
            arrange();
            SetFocus(viewport_);
        } else {
            fullscreen_ = false;
            SetWindowLongPtrW(window_, GWL_STYLE, windowedStyle_);
            SetWindowLongPtrW(window_, GWL_EXSTYLE, windowedExStyle_);
            SetWindowPlacement(window_, &windowedPlacement_);
            SetWindowPos(window_, nullptr, 0, 0, 0, 0,
                         SWP_NOMOVE | SWP_NOSIZE | SWP_NOZORDER | SWP_NOOWNERZORDER | SWP_FRAMECHANGED);
            setUiControlsVisible(true);
            arrange();
            repaintButtons();
            updateFooter();
            SetFocus(viewport_);
        }
    }

    void arrange() {
        if (!viewport_) return;
        RECT client{};
        GetClientRect(window_, &client);
        if (fullscreen_) {
            MoveWindow(viewport_, 0, 0, client.right, client.bottom, TRUE);
            return;
        }
        int x = 12, y = 9;
        for (int i = 0; i < int(buttons_.size()); ++i) {
            const int width = toolbarButtons[i].width;
            if (x > 12 && x + width > client.right - 12) { x = 12; y += 40; }
            MoveWindow(buttons_[i], x, y, width, 34, TRUE);
            x += width + (i == 3 ? 21 : 6);
        }
        for (const auto& control : combos_) {
            if (!control.field) continue;
            const int width = control.labelWidth + control.fieldWidth;
            if (x > 12 && x + width > client.right - 12) { x = 12; y += 40; }
            MoveWindow(control.label, x, y + 8, control.labelWidth, 24, TRUE);
            MoveWindow(control.field, x + control.labelWidth, y + 4, control.fieldWidth, 220, TRUE);
            x += width + 12;
        }
        const int toolbarHeight = y + 43;
        const int height = std::max(0L, client.bottom - toolbarHeight - footerHeight);
        MoveWindow(viewport_, 0, toolbarHeight, client.right, height, TRUE);
        arrangeFooter();
        InvalidateRect(window_, nullptr, TRUE);
    }

    void repaintButtons() {
        SetWindowTextW(buttons_[View - 1], surface_ ? L"Orbit [F]" : L"Surface [F]");
        SetWindowTextW(buttons_[Pause - 1], paused_ ? L"Resume" : L"Pause");
        for (auto button : buttons_) InvalidateRect(button, nullptr, TRUE);
    }

    void createFooter(HINSTANCE instance) {
        for (int page = 0; page < FooterPageCount; ++page) {
            footerButtons_[page] = CreateWindowExW(0, L"BUTTON", footerPageLabels[page],
                WS_VISIBLE | WS_CHILD | WS_TABSTOP | BS_OWNERDRAW, 0, 0, 1, 1, window_,
                reinterpret_cast<HMENU>(INT_PTR(footerCommandFirst + page)), instance, nullptr);
            if (!footerButtons_[page]) throw std::runtime_error("Create status page button failed");
            SendMessageW(footerButtons_[page], WM_SETFONT, reinterpret_cast<WPARAM>(font_), FALSE);
        }
        footerText_ = CreateWindowExW(0, L"EDIT", L"Starting renderer...",
            WS_VISIBLE | WS_CHILD | WS_TABSTOP | WS_VSCROLL | ES_MULTILINE | ES_READONLY |
            ES_AUTOVSCROLL | ES_NOHIDESEL, 0, 0, 1, 1, window_, nullptr, instance, nullptr);
        if (!footerText_) throw std::runtime_error("Create status detail panel failed");
        SendMessageW(footerText_, WM_SETFONT, reinterpret_cast<WPARAM>(font_), FALSE);
        SendMessageW(footerText_, EM_SETMARGINS, EC_LEFTMARGIN | EC_RIGHTMARGIN, MAKELPARAM(1, 4));
        SetWindowLongPtrW(footerText_, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(this));
        footerTextProcedure_ = reinterpret_cast<WNDPROC>(SetWindowLongPtrW(footerText_, GWLP_WNDPROC,
            reinterpret_cast<LONG_PTR>(footerTextProcedure)));
        if (!footerTextProcedure_) throw std::runtime_error("Create status text input handler failed");
    }

    void arrangeFooter() {
        if (!footerText_) return;
        RECT client{};
        GetClientRect(window_, &client);
        const auto panel = cameraPanelRect();
        const int top = std::max(0L, client.bottom - footerHeight);
        int x = 12;
        for (int page = 0; page < FooterPageCount; ++page) {
            MoveWindow(footerButtons_[page], x, top + 4, footerPageWidths[page], 24, TRUE);
            x += footerPageWidths[page] + 4;
        }
        MoveWindow(footerText_, 12, top + 33, std::max(1L, panel.left - 28),
                   std::max(1L, client.bottom - top - 39), TRUE);
    }

    void refreshFooterText(bool resetScroll = false) {
        if (!footerText_ || fullscreen_) return;
        // A live update must not destroy a selected range while it is copied.
        DWORD selectionStart = 0, selectionEnd = 0;
        SendMessageW(footerText_, EM_GETSEL, reinterpret_cast<WPARAM>(&selectionStart), reinterpret_cast<LPARAM>(&selectionEnd));
        if (!resetScroll && GetFocus() == footerText_ && selectionStart != selectionEnd) return;
        const auto& text = footerPages_[footerPage_];
        if (!resetScroll && text == displayedFooterText_) return;
        const auto firstLine = resetScroll ? 0 : SendMessageW(footerText_, EM_GETFIRSTVISIBLELINE, 0, 0);
        SendMessageW(footerText_, WM_SETREDRAW, FALSE, 0);
        SetWindowTextW(footerText_, text.c_str());
        if (!resetScroll) SendMessageW(footerText_, EM_SETSEL, selectionStart, selectionEnd);
        SendMessageW(footerText_, EM_LINESCROLL, 0, firstLine - SendMessageW(footerText_, EM_GETFIRSTVISIBLELINE, 0, 0));
        SendMessageW(footerText_, WM_SETREDRAW, TRUE, 0);
        displayedFooterText_ = text;
        InvalidateRect(footerText_, nullptr, TRUE);
    }

    void selectFooterPage(int page) {
        if (page < 0 || page >= FooterPageCount) return;
        footerPage_ = page;
        refreshFooterText(true);
        for (auto button : footerButtons_) InvalidateRect(button, nullptr, TRUE);
        SetFocus(footerText_);
    }

    static LRESULT CALLBACK footerTextProcedure(HWND window, UINT message, WPARAM w, LPARAM l) {
        auto* app = reinterpret_cast<App*>(GetWindowLongPtrW(window, GWLP_USERDATA));
        if (message == WM_KEYDOWN) {
            if (w == 'A' && (GetKeyState(VK_CONTROL) & 0x8000)) {
                SendMessageW(window, EM_SETSEL, 0, -1);
                return 0;
            }
            if (w == VK_ESCAPE) {
                SetFocus(app->viewport_);
                return 0;
            }
        }
        return CallWindowProcW(app->footerTextProcedure_, window, message, w, l);
    }

    void updateFooter() {
        updateCameraInfo(camera());
        const auto counts = world_->lodCounts();
        const auto streaming = world_->streamingStatus();
        int coarse = 0;
        for (int lod = 4; lod < lodCount; ++lod) coarse += counts[lod];
        std::size_t fineReady = 0;
        for (const Vec point : invokerLodSources_) fineReady += world_->hasFinestLod(point);
        std::wostringstream info;
        // Preserve the complete diagnostic summary for capture reports. The UI
        // groups these values into scrollable pages instead of truncating it.
        info << L"Moving " << (paused_ ? 0 : movingInvokerCount_) << L"/" << invokers_.size()
             << L"   |   Invoker LOD0 " << fineReady << L"/" << invokers_.size();
        if (fineReady < invokers_.size()) info << (world_->updatePending() ? L" loading" : L" queued");
        info << L"   |   LOD blocks 0/1/2/3/4+  " << counts[0] << L" / " << counts[1] << L" / " << counts[2]
             << L" / " << counts[3] << L" / " << coarse
             << L"   |   LOD0 " << world_->lod0Cells() << L" cells/edge ("
             << world_->lod0Cells() * world_->voxelDensity() << L" m side)";
        if (world_->lod0Cells() != lod0Cells_ || world_->voxelDensity() != opts_.voxelDensity)
            info << L" -> " << lod0Cells_ << L" cells, " << lod0Cells_ * opts_.voxelDensity << L" m (building)";
        info << L"   |   " << terrainModeLabel() << L"   |   " << terrainLabels[std::size_t(opts_.terrain)];
        info << L"   |   Step " << world_->voxelDensity() << L"x ("
             << chunkSize / fineCells * world_->voxelDensity() << L" m)";
        if (world_->voxelDensity() != opts_.voxelDensity) info << L" -> " << opts_.voxelDensity << L"x building";
        const auto pendingGround = std::count_if(invokerGround_.begin(), invokerGround_.end(),
            [](const InvokerGround& ground) { return !ground.ready; });
        if (pendingGround) info << L"   |   Surface pending " << pendingGround;
        const auto pendingFine = invokers_.size() - fineReady;
        if (pendingFine) info << L"   |   LOD0 data pending " << pendingFine;
        if (freeView_) info << (opts_.render.freeCameraSurfaceMode ? L"   |   Free (Surface) " : L"   |   Free ")
                            << std::fixed << std::setprecision(0) << flightSpeed_ << L" m/s";
        info << L"   |   Invoker " << selected_ + 1 << L"/" << opts_.invoker.count << L" + camera"
             << (controlling_ ? (manualControl_ ? L" (manual)" : L" (following cruise)") : L"")
             << (world_->hasFinestLod(invokerLodSources_[selected_]) ? L"" : L" (LOD0 pending)")
             << L"   |   " << triangles_ << L" triangles   |   " << shapes_.size() << L" bodies   |   "
             << std::fixed << std::setprecision(1) << streamMs_ << L" ms LOD update (" << streamBuilt_ << L" built)";
#if VOXEL_PROFILING
        if (fps_ > 0) info << L"   |   " << std::setprecision(0) << fps_ << L" FPS";
#endif
        if (paused_) info << L"   |   Paused";
        if (renderer_->isWarp()) info << L"   |   WARP";
        status_ = info.str();
        const double spacing = chunkSize / fineCells * world_->voxelDensity();
        std::wostringstream legend;
        legend << L"LOD 0 Cyan " << spacing << L" m / 1 Green " << spacing * 2
               << L" m / 2 Gold " << spacing * 4 << L" m / 3 Violet " << spacing * 8
               << L" m / 4+ Red to Blue, x2 per LOD";
        lodLegend_ = legend.str();

        constexpr double mib = 1024.0 * 1024.0;
#if VOXEL_PROFILING
        PROCESS_MEMORY_COUNTERS_EX process{};
        process.cb = sizeof(process);
        std::wostringstream processInfo;
        processInfo << std::fixed << std::setprecision(1) << L"Process MiB: ";
        const bool haveProcessMemory = GetProcessMemoryInfo(GetCurrentProcess(),
            reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&process), DWORD(sizeof(process))) != FALSE;
        if (haveProcessMemory) {
            processInfo << L"RAM " << process.WorkingSetSize / mib
                        << L"   |   Private commit " << process.PrivateUsage / mib
                        << L"   |   Peak RAM " << process.PeakWorkingSetSize / mib;
        } else {
            processInfo << L"N/A";
        }
        processInfo << L"   |   HDR EV " << opts_.render.exposureEV << L"   |   CSM ";
        if (opts_.render.shadowsEnabled) processInfo << opts_.render.shadowResolution << L" x " << opts_.render.shadowResolution << L" [J]";
        else processInfo << L"Off [J]";
        processMemory_ = processInfo.str();

        // These are resident terrain allocations, not an additional process total.
        // Background builds, dynamic bodies, renderer resources and allocator overhead
        // are represented by the process counters above, not this estimate.
        const auto memory = world_->terrainMemory();
        std::wostringstream terrainInfo;
        terrainInfo << std::fixed << std::setprecision(1)
                    << L"Terrain est. MiB: Total " << memory.total() / mib
                    << L"   |   Fields " << memory.fields / mib
                    << L"   |   Meshes " << memory.meshes / mib
                    << L"   |   Collision " << memory.physics / mib
                    << L"   |   Metadata " << memory.metadata / mib;
        terrainMemory_ = terrainInfo.str();
        const auto gpu=renderer_->materialGpuTiming();
#endif
        std::wostringstream fpsInfo;
#if VOXEL_PROFILING
        if (fps_ > 0) fpsInfo << std::fixed << std::setprecision(0) << fps_ << L" FPS";
        else fpsInfo << L"-- FPS";
        fpsInfo << L" | CPU " << std::fixed << std::setprecision(2) << cpuLastMs_
                << L" ms | GPU " << gpu.totalMs
                << L" ms | VSync " << (opts_.render.vsyncEnabled ? L"On" : L"Off");
#else
        fpsInfo << L"VSync " << (opts_.render.vsyncEnabled ? L"On" : L"Off");
#endif
        footerFps_ = fpsInfo.str();

#if VOXEL_PROFILING
        const auto gpuMemory = renderer_->gpuMemoryInfo();
#endif
        std::wostringstream overview;
        overview << terrainModeLabel();
        if (world_->clipmapEnabled() != opts_.clipmap) overview << L" (switching)";
        overview << L" | " << terrainLabels[std::size_t(opts_.terrain)]
                 << (paused_ ? L" | Paused" : L" | Running") << (renderer_->isWarp() ? L" | WARP" : L"") << L"\r\n"
                 << L"Invoker " << selected_ + 1 << L"/" << opts_.invoker.count;
        if (controllingWolf_) {
            overview << L" | Controlling Wolf #" << selectedWolf_;
            if (wildlife_) if (const auto w = wildlife_->findWolf(selectedWolf_)) {
                overview << L" (" << (w->sprinting ? L"Gallop " : (w->actualSpeed > 0.3 ? L"Trot " : L"Idle "))
                         << std::fixed << std::setprecision(1) << w->actualSpeed << L" m/s)";
            }
        }
        else if (freeView_) overview << (opts_.render.freeCameraSurfaceMode ? L" | Free camera (planet surface) " : L" | Free camera ")
                                << std::fixed << std::setprecision(0) << flightSpeed_ << L" m/s";
        else if (controlling_) overview << (manualControl_ ? L" (manual)" : L" (following cruise)");
        else overview << L" | Camera detached";
        overview << L" | Moving " << (paused_ ? 0 : movingInvokerCount_) << L"/" << invokers_.size()
                 << L" | LOD0 ready " << fineReady << L"/" << invokers_.size()
                 << L" | Full ranges " << streaming.fullRanges << L"/" << invokers_.size() << L"\r\n"
                 << L"LOD update " << std::fixed << std::setprecision(1);
        if (const auto progress = world_->terrainUpdateProgress())
            overview << (progress->uploading ? L"Uploading " : L"Building ") << progress->elapsedMs << L" ms";
        else overview << L"Idle";
        if (streamMs_ > 0) overview << L" | Last " << streamMs_ << L" ms (" << streamBuilt_ << L" built)";
#if VOXEL_PROFILING
        const auto sdf = world_->sdfThreadStatus();
        overview << L" | SDF build threads " << sdf.active << L"/" << sdf.limit << L" active (";
        if (sdf.requested) overview << L"requested " << sdf.requested;
        else overview << L"auto";
        overview << L", " << sdf.available << L" available";
        if (lastSdfWorkerPeak_) overview << L", last peak " << lastSdfWorkerPeak_;
        overview << L")";
#endif
        overview << L"\r\nGeometry " << triangles_ << L" triangles | " << shapes_.size() << L" bodies | "
                 << std::defaultfloat << std::setprecision(6)
                 << L"Voxel step " << world_->voxelDensity() << L" m | LOD0 " << world_->lod0Cells()
                 << L" cells/edge (" << world_->lod0Cells() * world_->voxelDensity() << L" m side)";
        if (world_->lod0Cells() != lod0Cells_ || world_->voxelDensity() != opts_.voxelDensity)
            overview << L" | New range/step building (see LOD)";
#if VOXEL_PROFILING
        const bool meshBackend = world_->clipmapEnabled() && methods[method_] == Method::Mesh;
        overview << std::fixed << std::setprecision(1) << L"\r\n"
                 << (meshBackend ? L"Mesh AABB " : L"Voxel data ") << (meshBackend ? memory.meshAabb : memory.fields) / mib
                 << L" MiB | CPU surface mesh " << memory.meshes / mib << L" MiB | Process RAM ";
        if (haveProcessMemory)
            overview << process.WorkingSetSize / mib << L" MiB | Commit " << process.PrivateUsage / mib << L" MiB";
        else overview << L"N/A";
        if (gpuMemory.available)
            overview << (gpuMemory.shared ? L" | GPU shared " : L" | GPU local ")
                     << gpuMemory.usage / mib << L" / " << gpuMemory.budget / mib << L" MiB";
        else overview << L" | GPU memory N/A";
#endif
        const auto* models = world_->models();
        if (!modelInstances_.empty()) {
            const auto resident = models ? std::count_if(models->instances().begin(), models->instances().end(),
                [](const auto& model) { return !model.instance.ecology && model.voxels; }) : 0;
            overview << L"\r\nModels " << resident << L"/" << modelInstances_.size()
                     << L" resident | Model LOD data " << (models ? (models->voxelBytes() - models->ecologyVoxelBytes()) / mib : 0) << L" MiB";
            if (world_->modelsPending()) overview << L" | Pending";
        }
        if (!modelStatus_.empty()) overview << L"\r\n" << modelStatus_;
        if (opts_.terrain == TerrainPreset::Ecology) {
            if (models && models->residentEcology())
                overview << L"\r\nTree and rock colliders " << models->residentEcology()
                         << L" | Shared voxel data " << models->ecologyVoxelBytes() / mib << L" MiB";
            const Vec site = unit(camera().eye);
            const double height = planet_.elevation(site);
            const auto weather = planet_.climate(site, height);
            const std::string biome = name(weather.biome());
            const auto* ec = ecology_ ? ecology_->snapshot() : nullptr;
            overview << L"\r\n" << std::wstring(biome.begin(), biome.end()) << L" | "
                     << weather.temperature << L" C | Elevation " << height << L" m | Moisture " << weather.moisture * 100
                     << L"% | Ecology " << (ec ? ec->activeTiles : 0) << L" tiles / "
                     << (ec ? ec->instances.size() : 0) << L" instances";
            if (wildlifeStats_.activeWolves) {
                overview << L" | Wolves " << wildlifeStats_.activeWolves << L" (" << wildlifeStats_.activePacks << L" packs";
                if (wildlifeStats_.dormantWolves) overview << L", " << wildlifeStats_.dormantWolves << L" idle-far";
#if VOXEL_PROFILING
                overview << L", anim " << wildlifeStats_.animation.updateMs << L" ms / "
                         << wildlifeStats_.animation.workerThreads << L"T)";
#else
                overview << L")";
#endif
            }
            if (birdStats_.activeBirds) {
                overview << L" | Birds " << birdStats_.activeBirds << L" (" << birdStats_.activeFlocks << L" flocks";
                if (birdStats_.dormantBirds) overview << L", " << birdStats_.dormantBirds << L" idle-far";
                overview << L")";
            }
        }
        if (trajectory_.active) {
            overview << L"\r\n[PLAY] " << (trajectory_.name.empty() ? L"Trajectory" : trajectory_.name)
                     << L" " << std::fixed << std::setprecision(1) << trajectory_.elapsed << L" / " << trajectory_.duration
                     << L" s" << (trajectory_.paused ? L" (Paused)" : L"") << L" | Space: pause | Esc / Ctrl+0: stop";
        } else if (recorder_.active) {
            overview << L"\r\n[REC] Recording trajectory " << std::fixed << std::setprecision(1) << recorder_.elapsed
                     << L" s (" << recorder_.poses.size() << L" frames) | Ctrl+R or Trajectories...: stop & save";
        } else if (!trajectoryNotice_.empty()) {
            overview << L"\r\n" << trajectoryNotice_;
        }
        footerPages_[FooterOverview] = overview.str();

        std::wostringstream lodInfo;
        lodInfo << L"LOD blocks 0 / 1 / 2 / 3 / 4+: " << counts[0] << L" / " << counts[1] << L" / "
                << counts[2] << L" / " << counts[3] << L" / " << coarse << L"\r\n"
                << L"Invoker LOD0 ready " << fineReady << L"/" << invokers_.size()
                << L" | Surface pending " << pendingGround << L" | LOD0 data pending " << pendingFine;
        if (pendingFine) lodInfo << (world_->updatePending() ? L" (loading)" : L" (queued)");
        lodInfo << L"\r\nApplied: " << world_->lod0Cells() << L" cells/edge | " << world_->voxelDensity()
                << L" m step | " << world_->lod0Cells() * world_->voxelDensity() << L" m side\r\n"
                << L"Requested: " << lod0Cells_ << L" cells/edge | " << opts_.voxelDensity
                << L" m step | " << lod0Cells_ * opts_.voxelDensity << L" m side";
        lodInfo << L"\r\nFull ranges published " << streaming.fullRanges << L"/" << invokers_.size();
        if (streaming.pending() || streaming.invokers != invokers_.size()) lodInfo << L" | Fine centers first, outer rings expanding";
        if (!world_->clipmapEnabled() && showRanges_)
            lodInfo << L"\r\nLeaf boundaries at LOD " << rangeDebugLod_ << L" [Shift+K]";
        footerPages_[FooterLod] = lodInfo.str();

#if VOXEL_PROFILING
        std::wostringstream memoryInfo;
        memoryInfo << std::fixed << std::setprecision(1);
        if (gpuMemory.available)
            memoryInfo << (gpuMemory.shared ? L"GPU shared" : L"GPU local") << L" MiB (process): "
                       << gpuMemory.usage / mib << L" / " << gpuMemory.budget / mib << L" budget\r\n";
        else memoryInfo << L"GPU memory (process): N/A\r\n";
        memoryInfo << L"Process MiB: ";
        if (haveProcessMemory)
            memoryInfo << L"RAM " << process.WorkingSetSize / mib << L" | Private commit " << process.PrivateUsage / mib
                       << L" | Peak RAM " << process.PeakWorkingSetSize / mib;
        else memoryInfo << L"N/A";
        memoryInfo << L"\r\nTerrain est. MiB: Total " << memory.total() / mib
                   << L" | Voxel data " << memory.fields / mib << L" | CPU surface mesh " << memory.meshes / mib
                   << L"\r\nTerrain est. MiB: Collision " << memory.physics / mib << L" (Mesh AABB " << memory.meshAabb / mib
                   << L") | Metadata " << memory.metadata / mib
                   << L"\r\nGPU allocations MiB: Material detail " << gpu.materialBytes / mib << L" | Atlas " << gpu.atlasBytes / mib;
        if (models && models->residentEcology())
            memoryInfo << L"\r\nTree and rock shared voxel data " << models->ecologyVoxelBytes() / mib << L" MiB";
        footerPages_[FooterMemory] = memoryInfo.str();
#endif

        std::wostringstream rendering;
        rendering << terrainMaterialLabels[int(opts_.render.terrainMaterial)] << L" | " << materialAtlasLabels[int(opts_.render.materialAtlas)];
#if VOXEL_PROFILING
        if (gpu.graphErrors || gpu.packFailures) rendering << L" | DIRECT FALLBACK";
#endif
        if(!opts_.render.surfaceEnabled || opts_.render.terrainMaterial==TerrainMaterial::Legacy)rendering<<L"\r\nSurface: original reference";
        else rendering << L"\r\nSurface: " << detilingLabels[opts_.render.surfaceDetiling] << L" | Layers "
                  << (opts_.render.surfaceLayers?opts_.render.surfaceLayerLimit:1) << L" | Height " << (opts_.render.surfaceHeightBlend?L"On":L"Off")
                  << L" | Paint volumes " << materialPaint_[std::size_t(opts_.terrain)].size();
        rendering << std::fixed << std::setprecision(3)
#if VOXEL_PROFILING
                  << L"\r\nGPU frame " << gpu.totalMs << L" ms | Uploads " << gpu.uploadMs << L" ms | CSM " << gpu.shadowMs << L" ms"
                  << L"\r\nGPU ms: GBuffer " << gpu.geometryMs << L" | Atlas " << gpu.atlasMs
                  << L" | Material " << gpu.materialMs << L" | Light " << gpu.lightingMs << L" | Pipeline " << gpu.frameMs
                  << L"\r\nCharts " << gpu.charts << L" | Scale " << gpu.atlasScale
                  << L" | Graph errors " << gpu.graphErrors << L" | Pack failures " << gpu.packFailures
#endif
                  << std::setprecision(1) << L"\r\nHDR EV " << opts_.render.exposureEV << L" | CSM ";
        if (opts_.render.shadowsEnabled) rendering << opts_.render.shadowResolution << L" x " << opts_.render.shadowResolution;
        else rendering << L"Off";
        rendering << L" | Atmosphere " << (opts_.render.atmosphereEnabled ? L"On" : L"Off")
                  << L" | Clouds " << (opts_.render.cloudsEnabled ? L"On" : L"Off")
                  << L" | TAA " << (opts_.render.taaEnabled ? L"On" : L"Off")
                  << L" | VSync " << (opts_.render.vsyncEnabled ? L"On" : L"Off") << L" [F3]";
        rendering << L"\r\nSky Light " << (opts_.render.skyLightEnabled?L"On":L"Off") << L" [Ctrl+Y] | Render debug "
                  << renderDebugNames[unsigned(opts_.render.renderDebug)] << L" [Ctrl+G]";
        if (opts_.render.renderDebug==RenderDebug::Overdraw)
            rendering << L"\r\nFragments/pixel | blue 1 | cyan 3 | green 8 | yellow 23 | red 64+";
        if (opts_.render.renderDebug==RenderDebug::CloudSteps)
            rendering << L"\r\nCloud ray samples | cyan 3 | green 15 | yellow 63 | red 255+";
        if (opts_.render.cloudsEnabled && opts_.render.cloudSeaStrength>0) {
            const auto seed=opts_.cloudWeatherSeed.value_or(opts_.seed);
            rendering << L"\r\nCloud weather seed " << seed;
            if (!renderer_->cloudWeatherInfo(opts_.terrain,seed)) rendering << L" | Generating";
        }
        footerPages_[FooterRendering] = rendering.str();

        std::wostringstream controls;
        if (controllingWolf_) controls << L"Wolf #" << selectedWolf_ << L" control: WASD move | Shift gallop | Alt walk | E howl\r\n"
                                       << L"Drag: orbit camera | Wheel: zoom | Left click: switch wolf | G / Esc: detach";
        else if (freeView_) controls << (opts_.render.freeCameraSurfaceMode
                                    ? L"WASD: move along surface | Q/E: radial down/up | Shift: x5 | Wheel: speed\r\n"
                                    : L"WASD: move | Q/E: down/up | Shift: x5 | Wheel: speed\r\n")
                                << L"Drag: look | C: free camera | U: planet surface " << (opts_.render.freeCameraSurfaceMode?L"On":L"Off")
                                << L" | F4: terrain guard " << (opts_.render.freeCameraGroundGuard?L"On":L"Off")
                                << L"\r\nLeft click: select wolf, tree or stone | G: attach & control wolf | Esc: clear";
        else if (controlling_)
            controls << (manualControl_ ? L"Manual: " : L"Cruise follow; WASD takes control: ")
                     << std::setprecision(5) << opts_.invoker.controlSpeed << L" m/s | Numpad +/-: speed | Shift: x3\r\n"
                     << L"WASD: move | Drag: look | Wheel: zoom | Left click: select wolf | G: control wolf | Tab: next Invoker";
        else controls << L"Drag: orbit | Wheel: zoom | Tab: next Invoker | Space: pause | B: drop | C: free camera | G: control wolf";
        if (opts_.terrain == TerrainPreset::Ecology) controls << L"\r\nCtrl+1 to Ctrl+5: grassland, forest, snow, desert, Gobi"
            << L" | Ctrl+Enter in free view: place Invoker on terrain below camera"
            << L"\r\nCtrl+6 to Ctrl+8: gorge, overlook, summits | Ctrl+0: Orbit -> Ctrl+6 (60s descent)";
        controls << L"\r\nTrajectories: Ctrl+T manager UI | Ctrl+R start/stop & save recording | Space pause | Esc stop";
        controls << L"\r\nF11: fullscreen (hide UI & taskbar) | F2: wireframe | F3: VSync | H/J/V: atmosphere/shadows/clouds | [ / ]: exposure"
                 << L"\r\nCtrl+Y: Sky Light | Ctrl+G: render debug | Ctrl+O: overdraw"
                 << L"\r\nP: paint material at screen center | Ctrl+P: clear paint | Render settings > Surface\r\n" << lodLegend_
                 << L"\r\nModels: F5 import OBJ | F6 place | F7 pick | F8 move | F9 rotate | F10 scale | Delete remove"
                 << L"\r\nCtrl+F6/F8 place in air | Shift reverses rotation/scale | Ctrl+S save scene"
                 << L"\r\nCtrl+F11 pick path endpoints | F12 clear path"
#if VOXEL_PROFILING
                 << L" | Ctrl+Shift+C: CPU chart | Ctrl+Shift+G: GPU chart | Ctrl+Shift+P: perf capture"
#endif
                 << L"\r\nStatus panel: wheel to scroll | Ctrl+A/C: select/copy | Esc: return to viewport";
        footerPages_[FooterControls] = controls.str();
        refreshFooterText();
        if (fullscreen_) return;
        RECT footer{};
        GetClientRect(window_, &footer);
        footer.top = std::max(0L, footer.bottom - footerHeight);
        InvalidateRect(window_, &footer, FALSE);
    }

    RECT cameraPanelRect() const {
        RECT client{};
        GetClientRect(window_, &client);
        return {std::max(13L, client.right - cameraPanelWidth), client.bottom - cameraPanelHeight - 6,
                client.right - 12, client.bottom - 6};
    }

    double cameraTerrainRadius(Vec eye) {
        const Vec direction=unit(eye);
        if(!cameraTerrain_.valid || length(direction-cameraTerrain_.direction)*planetRadius>0.001) {
            cameraTerrain_.analyticRadius=planetRadius+planet_.elevation(direction);
            cameraTerrain_.direction=direction;
        }
        if(!cameraTerrain_.valid || length(eye-cameraTerrain_.eye)>1e-8 || cameraTerrain_.revision!=cameraTerrainRevision_) {
            Vec meshPoint=eye;
            const bool nearSurface=length(eye)<planetRadius+planet_.elevationRange().upper+10000;
            const bool mesh=nearSurface && world_ && groundOnTerrain(meshPoint,cameraTerrain_.support);
            cameraTerrain_.radius=std::max(cameraTerrain_.analyticRadius,mesh?length(meshPoint)-invokerGroundClearance:0.0);
            cameraTerrain_.eye=eye;cameraTerrain_.revision=cameraTerrainRevision_;cameraTerrain_.valid=true;
        }
        return cameraTerrain_.radius;
    }
    bool constrainFreeCamera() {
        if(!freeView_ || !opts_.render.freeCameraGroundGuard || !world_)return false;
        const Vec eye=flight_.position();const double minimum=cameraTerrainRadius(eye)+opts_.render.cameraClearanceM;
        if(length(eye)>=minimum)return false;
        flight_.setPosition(unit(eye)*minimum);
        return true;
    }
    void resolveFreeCameraMovement(Vec before) {
        if(!freeView_ || !opts_.render.freeCameraGroundGuard || !world_)return;
        if(length(flight_.position()-before)>1e-9) {
            const auto hit=meshRay(world_->chunks,before,flight_.position());
            if(hit.state==Hit::State::Contact)
                flight_.setPosition(hit.position+unit(hit.position)*opts_.render.cameraClearanceM);
        }
        constrainFreeCamera();
    }
    void updateCameraInfo(const Camera& view) {
        const auto mode = controllingWolf_ ? (L"Wolf #" + std::to_wstring(selectedWolf_))
            : freeView_ ? std::wstring(opts_.render.freeCameraSurfaceMode ? L"Free (Surface)" : L"Free")
            : controlling_ ? L"Invoker " + std::to_wstring(selected_ + 1)
            : surface_ ? std::wstring(L"Surface") : std::wstring(L"Orbit");
        const Vec localEye=view.eye-view.planetCenter;
        const double agl=length(localEye)-cameraTerrainRadius(localEye);
        const auto title = agl < -0.01 ? L"Camera (m) | "+mode+L" | BELOW TERRAIN" : L"Camera world (m) | " + mode;
        const std::array<double, 5> values{view.eye.x, view.eye.y, view.eye.z,
            length(localEye) - planetRadius,agl};
        std::array<std::wstring, 5> text;
        for (std::size_t i = 0; i < values.size(); ++i) {
            std::wostringstream value;
            value << std::fixed << std::setprecision(3) << values[i];
            text[i] = value.str();
        }
        if (cameraTitle_ == title && cameraValues_ == text) return;
        cameraTitle_ = title;
        cameraValues_ = std::move(text);
        if (fullscreen_) return;
        const auto panel = cameraPanelRect();
        InvalidateRect(window_, &panel, FALSE);
    }

    void paint() const {
        PAINTSTRUCT paintInfo{};
        HDC dc = BeginPaint(window_, &paintInfo);
        RECT client{};
        GetClientRect(window_, &client);
        FillRect(dc, &paintInfo.rcPaint, background_);
        if (fullscreen_) {
            EndPaint(window_, &paintInfo);
            return;
        }
        SelectObject(dc, font_);
        SetBkMode(dc, TRANSPARENT);
        SetTextColor(dc, RGB(220, 231, 243));
        const auto panel = cameraPanelRect();
        int footerTabsRight = 12;
        for (int width : footerPageWidths) footerTabsRight += width + 4;
        RECT fpsRow{footerTabsRight + 8, client.bottom - footerHeight + 5, panel.left - 16, client.bottom - footerHeight + 27};
        SetTextColor(dc, RGB(117, 211, 231));
        DrawTextW(dc, footerFps_.c_str(), -1, &fpsRow, DT_SINGLELINE | DT_VCENTER | DT_RIGHT | DT_NOPREFIX);
        RECT cameraRow{panel.left, panel.top, panel.right, panel.top + 18};
        SetTextColor(dc, RGB(117, 211, 231));
        DrawTextW(dc, cameraTitle_.c_str(), -1, &cameraRow, DT_SINGLELINE | DT_VCENTER | DT_NOPREFIX);
        constexpr const wchar_t* labels[]{L"X", L"Y", L"Z", L"Alt (sphere)", L"AGL (terrain)"};
        for (std::size_t i = 0; i < cameraValues_.size(); ++i) {
            cameraRow.top += 18; cameraRow.bottom += 18;
            SetTextColor(dc, RGB(152, 170, 193));
            DrawTextW(dc, labels[i], -1, &cameraRow, DT_SINGLELINE | DT_VCENTER | DT_NOPREFIX);
            RECT valueRow = cameraRow;
            valueRow.left += 98;
            SetTextColor(dc, RGB(220, 231, 243));
            DrawTextW(dc, cameraValues_[i].c_str(), -1, &valueRow, DT_SINGLELINE | DT_VCENTER | DT_RIGHT | DT_NOPREFIX);
        }
        EndPaint(window_, &paintInfo);
    }

    std::wstring terrainModeLabel() const {
        const wchar_t* dagMode = opts_.dagEncoding == DagEncoding::Scomdag ? L"SCom DAG" :
                                 opts_.dagEncoding == DagEncoding::Ssvdag ? L"SSVDAG" : L"SVDAG";
        if (!world_->clipmapEnabled()) return std::wstring(L"Adaptive HashDAG / ") + dagMode;
        if (methods[method_] == Method::Dag) return std::wstring(dagMode) + L" + 3D Clipmap";
        return std::wstring(methodLabels[method_]) + L" + 3D Clipmap";
    }

    void paintButton(const DRAWITEMSTRUCT& item) const {
        const int button = int(item.CtlID);
        const bool active = (button >= footerCommandFirst && button < footerCommandFirst + FooterPageCount &&
                             button - footerCommandFirst == footerPage_) || button == (opts_.clipmap ? method_ + Mesh : Dag) ||
                            (button == UseClipmap && opts_.clipmap) || (button == View && surface_) ||
                            (button == Tint && lodTint_) || (button == Ranges && showRanges_) ||
                            (button == Wireframe && wireframe_) || (button == Pause && paused_) ||
                            (button == Atmosphere && opts_.render.atmosphereEnabled) || (button == FreeView && freeView_) ||
                            (button == SurfaceFree && opts_.render.freeCameraSurfaceMode) ||
#if VOXEL_PROFILING
                            (button == PerfCapture && recording) ||
                            (button == CpuStats && cpuProfiler_ && cpuProfiler_->visible()) ||
                            (button == GpuStats && gpuProfiler_ && gpuProfiler_->visible()) ||
#endif
                            (button == Trajectories && (trajectory_.active || recorder_.active)) ||
                            (button == Shadows && opts_.render.shadowsEnabled) || (button == Clouds && opts_.render.cloudsEnabled);
        const bool pressed = (item.itemState & ODS_SELECTED) != 0;
        const HBRUSH fill = CreateSolidBrush(active ? RGB(34, 72, 88) : pressed ? RGB(52, 65, 84) : RGB(31, 42, 58));
        FillRect(item.hDC, &item.rcItem, fill);
        DeleteObject(fill);
        RECT edge = item.rcItem;
        const HBRUSH border = CreateSolidBrush(active ? RGB(85, 200, 222) : RGB(52, 65, 84));
        FrameRect(item.hDC, &edge, border);
        DeleteObject(border);
        SetBkMode(item.hDC, TRANSPARENT);
        SetTextColor(item.hDC, active ? RGB(190, 248, 255) : RGB(213, 224, 239));
        SelectObject(item.hDC, font_);
        wchar_t title[64]{};
        GetWindowTextW(item.hwndItem, title, 64);
        DrawTextW(item.hDC, title, -1, &edge, DT_VCENTER | DT_CENTER | DT_SINGLELINE | DT_NOPREFIX);
        if ((item.itemState & ODS_FOCUS) != 0) {
            InflateRect(&edge, -3, -3);
            DrawFocusRect(item.hDC, &edge);
        }
    }

    static App* attach(HWND window, UINT message, LPARAM parameter) {
        if (message == WM_NCCREATE) {
            auto* instance = static_cast<App*>(reinterpret_cast<CREATESTRUCTW*>(parameter)->lpCreateParams);
            SetWindowLongPtrW(window, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(instance));
            return instance;
        }
        return reinterpret_cast<App*>(GetWindowLongPtrW(window, GWLP_USERDATA));
    }

    static LRESULT CALLBACK windowProcedure(HWND window, UINT message, WPARAM w, LPARAM l) {
        auto* app = attach(window, message, l);
        if (!app) return DefWindowProcW(window, message, w, l);
        switch (message) {
            case WM_GETMINMAXINFO: {
                auto* limits = reinterpret_cast<MINMAXINFO*>(l);
                limits->ptMinTrackSize = {1080, 560};
                return 0;
            }
            case WM_COMMAND: {
                const int command = LOWORD(w), notification = HIWORD(w);
                if (command >= footerCommandFirst && command < footerCommandFirst + FooterPageCount && notification == BN_CLICKED) {
                    app->selectFooterPage(command - footerCommandFirst);
                } else if (command >= Density && command <= TerrainStyle) {
                    if (notification == CBN_SELENDOK || (notification == CBN_SELCHANGE &&
                        !SendMessageW(app->combo(command), CB_GETDROPPEDSTATE, 0, 0))) app->pending_ = command;
                } else if (command >= Mesh && command <= Trajectories && notification == BN_CLICKED) app->pending_ = command;
                return 0;
            }
            case WM_CTLCOLOREDIT:
            case WM_CTLCOLORSTATIC:
                if (message == WM_CTLCOLOREDIT && reinterpret_cast<HWND>(l) != app->footerText_)
                    return DefWindowProcW(window, message, w, l);
                SetTextColor(reinterpret_cast<HDC>(w), RGB(220, 231, 243));
                SetBkMode(reinterpret_cast<HDC>(w), reinterpret_cast<HWND>(l) == app->footerText_ ? OPAQUE : TRANSPARENT);
                if (reinterpret_cast<HWND>(l) == app->footerText_)
                    SetBkColor(reinterpret_cast<HDC>(w), RGB(17, 23, 33));
                return reinterpret_cast<LRESULT>(app->background_);
            case WM_DRAWITEM: app->paintButton(*reinterpret_cast<DRAWITEMSTRUCT*>(l)); return TRUE;
            case WM_PAINT:
                if (!app->window_) return DefWindowProcW(window, message, w, l);
                app->paint();
                return 0;
            case WM_SIZE: app->arrange(); return 0;
            case WM_CLOSE: app->closed_ = true; return 0;
            case WM_DESTROY: PostQuitMessage(0); return 0;
            default: return DefWindowProcW(window, message, w, l);
        }
    }

    static LRESULT CALLBACK viewportProcedure(HWND window, UINT message, WPARAM w, LPARAM l) {
        auto* app = attach(window, message, l);
        if (!app) return DefWindowProcW(window, message, w, l);
        switch (message) {
            case WM_ERASEBKGND: return 1;
            case WM_LBUTTONDOWN:
            case WM_RBUTTONDOWN:
                if (message == WM_RBUTTONDOWN && !app->freeView_) break;
                SetCapture(window);
                SetFocus(window);
                app->dragging_ = true;
                app->clickEcology_ = message == WM_LBUTTONDOWN && (app->wildlife_ || (app->freeView_ && app->ecology_));
                app->mouse_ = {GET_X_LPARAM(l), GET_Y_LPARAM(l)};
                return 0;
            case WM_MOUSEMOVE:
                if (app->dragging_) {
                    const POINT next{GET_X_LPARAM(l), GET_Y_LPARAM(l)};
                    if (app->clickEcology_) {
                        if (std::abs(next.x - app->mouse_.x) <= 3 && std::abs(next.y - app->mouse_.y) <= 3) return 0;
                        app->clickEcology_ = false;
                    }
                    const double dx = (next.x - app->mouse_.x) * 0.006, dy = (next.y - app->mouse_.y) * 0.006;
                    if (app->controllingWolf_) {
                        app->wolfCamBearing_ = std::remainder(app->wolfCamBearing_ - dx, 2 * pi);
                        app->wolfCamElevation_ = std::clamp(app->wolfCamElevation_ + dy, -0.15, 1.35);
                    } else if (app->freeView_) {
                        app->flight_.look(dx, -dy);
                    } else if (app->surface_) {
                        app->bearing_ = std::remainder(app->bearing_ - dx, 2 * pi);
                        app->elevation_ = std::clamp(app->elevation_ + dy, -1.48, 1.48);
                    } else {
                        app->yaw_ = std::remainder(app->yaw_ - dx, 2 * pi);
                        app->pitch_ = std::clamp(app->pitch_ + dy, -1.35, 1.35);
                    }
                    app->mouse_ = next;
                }
                return 0;
            case WM_LBUTTONUP: {
                const bool click = app->clickEcology_ && GetCapture() == window;
                if (GetCapture() == window) ReleaseCapture();
                if (click) {
                    try {
                        app->pickEcologyAt({GET_X_LPARAM(l), GET_Y_LPARAM(l)});
                    } catch (const std::exception& error) {
                        MessageBoxA(app->window_, error.what(), "VoxelWorld selection", MB_OK | MB_ICONERROR);
                    }
                }
                return 0;
            }
            case WM_RBUTTONUP: if (GetCapture() == window) ReleaseCapture(); return 0;
            case WM_CAPTURECHANGED: app->dragging_ = app->clickEcology_ = false; return 0;
            case WM_MOUSEWHEEL: {
                const double factor = std::pow(0.84, double(GET_WHEEL_DELTA_WPARAM(w)) / WHEEL_DELTA);
                if (app->controllingWolf_) app->wolfCamDistance_ = std::clamp(app->wolfCamDistance_ * factor, 2.0, 18.0);
                else if (app->freeView_) app->flightSpeed_ = std::clamp(app->flightSpeed_ / factor, 1.0, 10000000.0);
                else if (app->controlling_) app->followDistance_ = std::clamp(app->followDistance_ * factor, 1.5, 10500.0);
                else if (app->surface_) app->surfaceDistance_ = std::clamp(app->surfaceDistance_ * factor, 2.5, 10500.0);
                else app->orbitDistance_ = std::clamp(app->orbitDistance_ * factor, 1.02 * planetRadius, 8 * planetRadius);
                if (app->freeView_) app->updateFooter();
                return 0;
            }
            default: return DefWindowProcW(window, message, w, l);
        }
        return DefWindowProcW(window, message, w, l);
    }

    Options opts_;
    std::array<std::vector<SurfaceMaterialEdit>, terrainPresets.size()> materialPaint_;
    std::unique_ptr<EcologyStream> ecology_;
    std::unique_ptr<WildlifeManager> wildlife_;
    WildlifeStats wildlifeStats_{};
    std::unique_ptr<BirdFlockManager> birds_;
    BirdFlockStats birdStats_{};
    std::vector<GpuSkinnedInstance> skinnedInstances_;
    std::vector<GpuSkinMatrix> skinnedBones_;
    int standardShadowResolution_{shadowResolutions.front()};
    struct CameraTerrainCache {Vec eye{},direction{};double analyticRadius{},radius{};std::uint64_t revision{};InvokerGround support;bool valid{};};
    CameraTerrainCache cameraTerrain_;
    std::uint64_t cameraTerrainRevision_{};
    Planet planet_;
    int method_, pending_{}, rangeDebugLod_{};
    HWND window_{}, viewport_{};
    bool fullscreen_{};
    WINDOWPLACEMENT windowedPlacement_{sizeof(WINDOWPLACEMENT)};
    LONG_PTR windowedStyle_{};
    LONG_PTR windowedExStyle_{};
    std::array<HWND, toolbarButtons.size()> buttons_{};
    std::array<ToolbarCombo, TerrainStyle - Density + 1> combos_{};
    std::array<HWND, FooterPageCount> footerButtons_{};
    HWND footerText_{};
    WNDPROC footerTextProcedure_{};
    int footerPage_{FooterOverview};
    std::array<std::wstring, FooterPageCount> footerPages_;
    std::wstring displayedFooterText_, footerFps_;
    HFONT font_{};
    HBRUSH background_{};
    std::unique_ptr<Dx12Renderer> renderer_;
#if VOXEL_PROFILING
    std::unique_ptr<perf::Recorder> recording;
    perf::Frame* trace{};
    std::wstring normalTitle;
    std::unique_ptr<GpuProfilerWindow> gpuProfiler_;
    std::unique_ptr<CpuProfilerWindow> cpuProfiler_;
    double fps_{}, cpuLastMs_{}, lastWildlifeMs_{}, lastBirdsMs_{}, lastEcologyStreamMs_{};
#endif
    std::unique_ptr<World> world_;
    std::vector<Vec> invokers_;
    std::vector<Vec> invokerLodSources_;
    std::vector<InvokerGround> invokerGround_;
    SnowTracks snowTracks_;
    std::optional<SnowTrail> snowTrail_;
    std::optional<SnowTrailScenery> snowScenery_;
    bool snowSceneryResident_{};
    std::vector<SnowTracks::Invoker> invokerSnow_;
    std::size_t movingInvokerCount_{};
    mutable InvokerGround cameraGround_;
    std::vector<Vec> clipmapPositions_;
    ClipmapForecast clipmapForecast_;
    std::vector<std::uint8_t> returning_;
    std::vector<InvokerRoute> invokerRoutes_;
    std::uint32_t lod0Cells_{defaultLod0Cells};
    std::vector<VisibleBody> shapes_;
    std::vector<Vertex> objects_;
    std::map<Key, TerrainPage> terrainPages_;
    std::set<Key> residentTerrainPages_;
    Camera terrainBakeCamera_{};
    std::vector<PreparedTerrainPage> preparedTerrain_;
    std::size_t nextTerrainUpload_{};
    bool fullTerrainBuild_{};
    std::size_t selected_{}, triangles_{};
    std::wstring status_, processMemory_, terrainMemory_, lodLegend_;
    std::wstring cameraTitle_;
    std::array<std::wstring, 5> cameraValues_;
    bool closed_{}, dragging_{}, clickEcology_{}, surface_{}, lodTint_{}, showRanges_{}, wireframe_{}, paused_{};
    bool freeView_{}, controlling_{}, manualControl_{};
    FreeCamera flight_;
    TrajectoryPlayback trajectory_;
    TrajectoryRecorder recorder_;
    std::wstring trajectoryNotice_;
    double flightSpeed_{200};
    POINT mouse_{};
    double simulationTime_{}, streamMs_{};
    int streamBuilt_{};
#if VOXEL_PROFILING
    int lastSdfWorkerPeak_{};
#endif
    ModelInstances modelInstances_;
    std::shared_ptr<const ModelAsset> modelAsset_;
    InstanceId nextModelId_{1}, selectedModel_{}, selectedEcology_{};
    std::uint64_t selectedWolf_{};
    bool controllingWolf_{};
    double wolfCamBearing_{}, wolfCamElevation_{0.24}, wolfCamDistance_{5.2};
    std::vector<Vec> prevInvokerPos_, invokerWakePos_;
    std::vector<GrassInteractor> grassInteractors_;
    std::wstring modelStatus_;
    std::optional<Vec> navStart_;
    std::vector<Vec> navPreview_;
    std::vector<Vertex> modelDrawObjects_;
    std::map<InstanceId, ModelRenderPage> modelRenderPages_;
    double yaw_{0.13}, pitch_{0.16}, orbitDistance_{2.5 * planetRadius}, bearing_{0.42}, elevation_{0.90}, surfaceDistance_{defaultSurfaceDistance};
    double followDistance_{defaultFollowDistance};
};

}  // namespace
}  // namespace voxel

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE, PWSTR, int show) {
    bool capture = false;
    std::filesystem::path errorPath;
    try {
        SetProcessDPIAware();
        auto options = voxel::readOptions();
        capture = !options.captures.empty();
        if (capture) {
            std::filesystem::create_directories(options.captures);
            errorPath = options.captures / "error.txt";
#if VOXEL_PROFILING
        } else if (!options.perfPath.empty()) {
            capture = true;
            errorPath = options.perfPath;
            errorPath += L".error.txt";
        } else if (!options.streamProfile.empty()) {
            capture = true;
            errorPath = options.streamProfile;
            errorPath += L".error.txt";
#endif
        }
        const bool offline=options.flightExport.enabled || options.snowCapture || options.invokerSnowCapture ||
            options.liveSnowCapture || options.ecologyPoseCapture || options.alpineLookoutCapture || options.alpineNativeCapture;
        voxel::App app(std::move(options));
        app.create(instance, offline ? SW_HIDE : show==SW_HIDE ? SW_SHOWNORMAL : show);
        return app.run();
    } catch (const std::exception& e) {
        if (capture && !errorPath.empty()) std::ofstream(errorPath) << e.what() << '\n';
        else MessageBoxA(nullptr, e.what(), "VoxelWorld Viewer", MB_OK | MB_ICONERROR);
        return 1;
    }
}
