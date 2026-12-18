#include "dx12_renderer.hpp"
#include "perf_capture.hpp"
#include <cstdio>
#include "precompiled_shaders.hpp"
#include "shaders.hpp"
#include "shadow_cascades.hpp"
#include "cloud_noise.hpp"
#include "terrain_material_data.hpp"
#include "surface_coordinates.hpp"
#include "atlas_layout.hpp"
#include "temporal_math.hpp"
#include "ecology_mesh.hpp"
#include "ecology_shadow.hpp"
#include "snow_tracks.hpp"
#include "world.hpp"

#include <d3d12.h>
#include <d3dcompiler.h>
#include <d3d12sdklayers.h>
#include <dxgi1_5.h>
#include <wincodec.h>
#include <wrl/client.h>

#include <cstring>
#include <cstddef>
#include <bitset>
#include <fstream>
#include <future>
#include <limits>
#include <type_traits>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace voxel {
namespace {

using Microsoft::WRL::ComPtr;

constexpr UINT buffers = 2;
#if VOXEL_PROFILING
constexpr UINT gpuTimingQueryCount = 11;
#endif
constexpr DXGI_FORMAT pixelFormat = DXGI_FORMAT_R8G8B8A8_UNORM;
constexpr DXGI_FORMAT depthFormat = DXGI_FORMAT_D32_FLOAT;
constexpr DXGI_FORMAT hdrFormat = DXGI_FORMAT_R16G16B16A16_FLOAT;
constexpr double terrainTransitionMs=420;
// Match stormLightGrid and numthreads in cloud_storm.hlsli.
constexpr UINT stormLightWidth=48, stormLightHeight=32, stormLightDepth=32, stormLightSlots=3;
constexpr UINT stormOpticalSrv=33, stormOpticalUav=41;
constexpr UINT cloudWeatherSrv=38;
constexpr UINT overdrawSrv=39, overdrawRtv=buffers+19;
constexpr UINT ecologyPbrSrv=43;
constexpr DXGI_FORMAT overdrawFormat=DXGI_FORMAT_R16_FLOAT;
constexpr UINT ecologyPixelTag = 0x80000000u; // Matches the ecology tag in deferred.hlsl.
static_assert(unsigned(PlantKind::Broadleaf)==9 && unsigned(PlantKind::Silvergrass)==15 &&
              unsigned(PlantKind::Maple)==20 && unsigned(PlantKind::Foxtail)==22 && plantKinds==23,
              "Plant groups match ecology.hlsl");
struct FrameConstants {
    float camera[40]{};
    float shadowRows[4][3][4]{};
    float splits[4]{}, texels[4]{}, biases[4]{}, shadow[4]{}, render[4]{}, scattering[4]{}, terrain[4]{};
    float cloudLayer[4]{}, cloudShape[4]{}, cloudRender[4]{}, cloudWind[4]{};
    float previousRight[4]{}, previousUp[4]{}, previousForward[4]{}, eyeDeltaHi[4]{}, eyeDeltaLo[4]{};
    float jitter[4]{}, taa[4]{}, taaFilter[4]{}, cloudTemporal[4]{}, cloudTemporalFilter[4]{}, windDelta[4]{};
    float materialMode[4]{}, materialDetail[4]{}, materialAtlas[4]{}, materialOrigin[4]{};
    float surfaceMode[4]{}, surfaceParams[4]{}, surfaceLod[4]{};
    float tilePhase[3][4]{}; int tileCell[3][4]{};
    float macroPhase[4]{}; int macroCell[4]{};
    int detailCell[4]{};
    float ecology[4]{};
    float wind[4]{};
    float ecologyField[4]{}, ecologyFieldRows[3][4]{};
    float meadowPhase[4]{};
    float alpineRows[3][4]{}, alpineFog[4]{};
    float alpineProfile[4]{};
    float stormCenter[3][4]{}, stormAxis[3][4]{}, stormState[3][4]{};
    UINT ecologySelection[4]{};
    float cloudWeather[4]{};
    std::int32_t meadowCommunityCell[3]{};
    UINT meadowSeed{};
    float meadowCommunityOrigin[4]{};
    float debugLighting[4]{};
    float tsrDisplay[4]{}, tsrParams[4]{};
    float grassInteract[4]{};
    float grassField[4]{};
    float grassFieldBounds[4]{};
};
static_assert(sizeof(FrameConstants) == 364 * sizeof(float));

struct GpuGrassInteractor {
    float posRadius[4]{};
    float prevPosStrength[4]{};
    float velPad[4]{};
};
static_assert(sizeof(GpuGrassInteractor) == 48);
constexpr std::size_t maxGrassInteractors = 32;
constexpr UINT grassFieldCells = 96;
constexpr UINT grassFieldTiles = 32;
constexpr UINT grassFieldSrv = 47;

struct EcologyDrawCommand {
    UINT visibleBase, tier;
    D3D12_DRAW_INDEXED_ARGUMENTS draw;
};
static_assert(sizeof(EcologyDrawCommand) == 28);
constexpr UINT ecologyMeshTiers = ecologyTiers + 1;
constexpr UINT ecologyCommandCount = (2 * ecologyMeshTiers + 4) * plantKinds;
constexpr UINT ecologyArgsBytes = ecologyCommandCount * (sizeof(EcologyDrawCommand) + sizeof(UINT));
constexpr UINT ecologyVisibleStride = 12 * sizeof(float);
constexpr UINT ecologyPoseWorkBytes = 8192u * 32u + 12u * 1024u * 1024u;
constexpr UINT ecologyArgsReadBytes = ecologyArgsBytes + (3u + 1u) * sizeof(UINT);
struct EcologyPoseRange {
    UINT first{}, count{};
    float rootRadius{};
    UINT pad{};
};
static_assert(sizeof(EcologyPoseRange) == 16);
constexpr UINT ecologyArgsPayloadBytes=ecologyArgsReadBytes+ecologyMeshTiers*plantKinds*sizeof(EcologyPoseRange);

struct RelativeBounds {
    Vec center, extent;
    RelativeBounds(Box box, Vec eye) : center(box.center() - eye), extent((box.hi - box.lo) * 0.5) {
        // Allow for the GPU's final conversion of camera-relative coordinates to float.
        extent = extent + splat(1.0 + 4e-7 * length(center));
    }
    double projectionRadius(Vec axis) const { return dot(extent, abs(axis)); }
    double maximum(Vec axis) const { return dot(center, axis) + projectionRadius(axis); }
    bool visible(const Camera& camera, double xScale, double yScale) const {
        return maximum(camera.forward) >= camera.nearPlane && -maximum(camera.forward * -1) <= camera.farPlane &&
               maximum(camera.forward * 1.01 + camera.right * xScale) >= 0 && maximum(camera.forward * 1.01 - camera.right * xScale) >= 0 &&
               maximum(camera.forward * 1.01 + camera.up * yScale) >= 0 && maximum(camera.forward * 1.01 - camera.up * yScale) >= 0;
    }
    bool visible(const ShadowCascade& cascade) const {
        for (int axis = 0; axis < 3; ++axis) {
            const auto& row = cascade.rows[axis];
            const Vec direction{row[0], row[1], row[2]};
            const double p = dot(center, direction) + row[3], r = projectionRadius(direction);
            if (p - r > 1 || p + r < (axis == 2 ? 0 : -1)) return false;
        }
        return true;
    }
};

double halfValue(std::uint16_t bits) {
    const unsigned exponent = (bits >> 10) & 31, mantissa = bits & 1023;
    const double sign = bits & 0x8000 ? -1.0 : 1.0;
    if (exponent == 31) return mantissa ? std::numeric_limits<double>::quiet_NaN() : sign * std::numeric_limits<double>::infinity();
    return sign * (exponent ? std::ldexp(1.0 + mantissa / 1024.0, int(exponent) - 15)
                           : std::ldexp(double(mantissa), -24));
}

void require(HRESULT result, const char* operation) {
    if (SUCCEEDED(result)) return;
    std::ostringstream error;
    error << operation << " (HRESULT 0x" << std::hex << static_cast<std::uint32_t>(result) << ')';
    throw std::runtime_error(error.str());
}

struct ShaderBlob {
    ComPtr<ID3DBlob> owned;
    const void* data{};
    std::size_t size{};
    D3D12_SHADER_BYTECODE bytecode() const { return {data, size}; }
};

ShaderBlob compile(const char* entry, const char* profile) {
    constexpr UINT flags = D3DCOMPILE_ENABLE_STRICTNESS | D3DCOMPILE_IEEE_STRICTNESS | D3DCOMPILE_OPTIMIZATION_LEVEL3;
    static const std::uint64_t expectedHash =
        hashShaderSource(std::string_view(shaderSource, sizeof(shaderSource) - 1), flags);
    if (const auto precompiled = findPrecompiledShader(entry, profile, expectedHash);
        precompiled.data && precompiled.size) {
        return {{}, precompiled.data, precompiled.size};
    }
    ComPtr<ID3DBlob> shader, message;
    const HRESULT result = D3DCompile(shaderSource, sizeof(shaderSource) - 1, "VoxelWorld", nullptr, nullptr,
                                      entry, profile, flags, 0, shader.GetAddressOf(), message.GetAddressOf());
    if (FAILED(result) && message) {
        throw std::runtime_error(std::string(static_cast<const char*>(message->GetBufferPointer()), message->GetBufferSize()));
    }
    require(result, entry);
    return {shader, shader->GetBufferPointer(), shader->GetBufferSize()};
}

D3D12_HEAP_PROPERTIES heap(D3D12_HEAP_TYPE type) {
    return {type, D3D12_CPU_PAGE_PROPERTY_UNKNOWN, D3D12_MEMORY_POOL_UNKNOWN, 1, 1};
}

D3D12_RESOURCE_DESC buffer(UINT64 size) {
    D3D12_RESOURCE_DESC desc{};
    desc.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER;
    desc.Width = size;
    desc.Height = 1;
    desc.DepthOrArraySize = 1;
    desc.MipLevels = 1;
    desc.SampleDesc.Count = 1;
    desc.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR;
    return desc;
}

void transition(ID3D12GraphicsCommandList& list, ID3D12Resource* resource,
                D3D12_RESOURCE_STATES before, D3D12_RESOURCE_STATES after) {
    if(before==after)return;
    D3D12_RESOURCE_BARRIER barrier{};
    barrier.Type = D3D12_RESOURCE_BARRIER_TYPE_TRANSITION;
    barrier.Transition = {resource, D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES, before, after};
    list.ResourceBarrier(1, &barrier);
}

void writeBitmap(const std::filesystem::path& path, const std::uint8_t* bytes, UINT stride, UINT width, UINT height) {
    BITMAPFILEHEADER header{};
    BITMAPINFOHEADER info{};
    info.biSize = sizeof(info);
    info.biWidth = LONG(width);
    info.biHeight = -LONG(height);
    info.biPlanes = 1;
    info.biBitCount = 32;
    info.biCompression = BI_RGB;
    info.biSizeImage = width * height * 4;
    header.bfType = 0x4d42;
    header.bfOffBits = sizeof(header) + sizeof(info);
    header.bfSize = header.bfOffBits + info.biSizeImage;
    std::ofstream file;
    file.exceptions(std::ios::badbit | std::ios::failbit);
    file.open(path, std::ios::binary);
    file.write(reinterpret_cast<const char*>(&header), sizeof(header));
    file.write(reinterpret_cast<const char*>(&info), sizeof(info));
    std::vector<std::uint8_t> row(std::size_t(width) * 4);
    for (UINT y = 0; y < height; ++y) {
        std::memcpy(row.data(), bytes + std::size_t(y) * stride, row.size());
        for (std::size_t x = 0; x < row.size(); x += 4) std::swap(row[x], row[x + 2]);
        file.write(reinterpret_cast<const char*>(row.data()), std::streamsize(row.size()));
    }
}

void writePng(const std::filesystem::path& path,const std::uint8_t* bytes,UINT stride,UINT width,UINT height) {
    struct Apartment {
        HRESULT initialized=CoInitializeEx(nullptr,COINIT_MULTITHREADED);
        ~Apartment() { if (SUCCEEDED(initialized)) CoUninitialize(); }
    } apartment;
    if (apartment.initialized!=RPC_E_CHANGED_MODE) require(apartment.initialized,"Initialize PNG encoder");
    ComPtr<IWICImagingFactory> factory;
    require(CoCreateInstance(CLSID_WICImagingFactory,nullptr,CLSCTX_INPROC_SERVER,IID_PPV_ARGS(&factory)),"Create PNG factory");
    ComPtr<IWICStream> stream;
    require(factory->CreateStream(&stream),"Create PNG stream");
    require(stream->InitializeFromFilename(path.c_str(),GENERIC_WRITE),"Open PNG output");
    ComPtr<IWICBitmapEncoder> encoder;
    require(factory->CreateEncoder(GUID_ContainerFormatPng,nullptr,&encoder),"Create PNG encoder");
    require(encoder->Initialize(stream.Get(),WICBitmapEncoderNoCache),"Initialize PNG stream");
    ComPtr<IWICBitmapFrameEncode> frame;
    require(encoder->CreateNewFrame(&frame,nullptr),"Create PNG frame");
    require(frame->Initialize(nullptr),"Initialize PNG frame");
    require(frame->SetSize(width,height),"Set PNG dimensions");
    WICPixelFormatGUID format=GUID_WICPixelFormat24bppBGR;
    require(frame->SetPixelFormat(&format),"Set PNG pixel format");
    if (!IsEqualGUID(format,GUID_WICPixelFormat24bppBGR)) throw std::runtime_error("Unexpected PNG pixel format");
    const UINT rowBytes=width*3;
    std::vector<std::uint8_t> bgr(std::size_t(rowBytes)*height);
    for (UINT y=0;y<height;++y) {
        const auto* source=bytes+std::size_t(y)*stride;
        auto* target=bgr.data()+std::size_t(y)*rowBytes;
        for (UINT x=0;x<width;++x) {
            target[3*x]=source[4*x+2];
            target[3*x+1]=source[4*x+1];
            target[3*x+2]=source[4*x];
        }
    }
    require(frame->WritePixels(height,rowBytes,UINT(bgr.size()),bgr.data()),"Write PNG pixels");
    require(frame->Commit(),"Commit PNG frame");
    require(encoder->Commit(),"Commit PNG file");
}

}  // namespace

struct Dx12Renderer::Impl {
    struct Upload {
        ComPtr<ID3D12Resource> resource;
        UINT64 capacity{};
        D3D12_VERTEX_BUFFER_VIEW view{};
        UINT count{};
    };
    struct TerrainPage {
        Box bounds;
        Upload staging;
        ComPtr<ID3D12Resource> vertices;
        D3D12_VERTEX_BUFFER_VIEW view{};
        bool dirty{};
        unsigned fadeGeneration{};
        bool outgoing{};
        unsigned snowDivisions{};
        std::vector<GpuVertex> snowSource;
        Upload snowMesh;
        std::vector<std::uint32_t> snowAffected;
        std::uint64_t snowSelectionRevision{};
        std::uint64_t snowMeshRevision{};
        unsigned snowMeshDivisions{};
        bool snowDraw{};
#if VOXEL_PROFILING
        TerrainLodHistogram lodTriangles{};
        bool profileModel{};
#endif
    };
    struct Readback { ComPtr<ID3D12Resource> resource; D3D12_PLACED_SUBRESOURCE_FOOTPRINT footprint{}; };

    Impl(HWND target, bool forceWarp, bool debug, Mode mode) : window(target) {
        const bool studio=mode==Mode::Studio;
        // Generate pure-CPU procedural textures in parallel with D3D12 device/PSO init.
        auto cloudNoiseJob = studio ? std::future<std::vector<CloudNoiseMip>>{}
                                    : std::async(std::launch::async, makeCloudNoise);
        auto planeMaterialJob = std::async(std::launch::async, [] { return makeTerrainMaterial(false, 512); });
        auto solidMaterialJob = std::async(std::launch::async, [] { return makeTerrainMaterial(true); });
        auto surfaceLibraryJob = std::async(std::launch::async, [] { return makeSurfaceLibrary(512); });
        ComPtr<ID3D12Debug> layer;
        if (debug && SUCCEEDED(D3D12GetDebugInterface(IID_PPV_ARGS(&layer)))) {
            layer->EnableDebugLayer();
            debugLayer = true;
            ComPtr<ID3D12DeviceRemovedExtendedDataSettings> dred;
            if (!forceWarp && SUCCEEDED(D3D12GetDebugInterface(IID_PPV_ARGS(&dred)))) {
                dred->SetAutoBreadcrumbsEnablement(D3D12_DRED_ENABLEMENT_FORCED_ON);
                dred->SetPageFaultEnablement(D3D12_DRED_ENABLEMENT_FORCED_ON);
            }
        }
        ComPtr<IDXGIFactory4> factory;
        require(CreateDXGIFactory2(0, IID_PPV_ARGS(factory.GetAddressOf())), "Create DXGI factory");
        warp = forceWarp || FAILED(D3D12CreateDevice(nullptr, D3D_FEATURE_LEVEL_11_0, IID_PPV_ARGS(device.GetAddressOf())));
        if (warp) {
            ComPtr<IDXGIAdapter> adapter;
            require(factory->EnumWarpAdapter(IID_PPV_ARGS(adapter.GetAddressOf())), "Find Direct3D 12 WARP adapter");
            require(D3D12CreateDevice(adapter.Get(), D3D_FEATURE_LEVEL_11_0, IID_PPV_ARGS(device.GetAddressOf())), "Create Direct3D 12 WARP device");
        }
#if VOXEL_PROFILING
        ComPtr<IDXGIAdapter1> actualAdapter;
        if (SUCCEEDED(factory->EnumAdapterByLuid(device->GetAdapterLuid(), IID_PPV_ARGS(&actualAdapter))))
            actualAdapter.As(&memoryAdapter);
#endif
        ComPtr<IDXGIFactory5> factory5;
        BOOL tearing = FALSE;
        if (SUCCEEDED(factory.As(&factory5)) && SUCCEEDED(factory5->CheckFeatureSupport(
                DXGI_FEATURE_PRESENT_ALLOW_TEARING, &tearing, sizeof(tearing))) && tearing)
            swapFlags = DXGI_SWAP_CHAIN_FLAG_ALLOW_TEARING;
        if (debugLayer) require(device.As(&infoQueue), "Get D3D12 validation queue");
        D3D12_COMMAND_QUEUE_DESC queueDesc{};
        require(device->CreateCommandQueue(&queueDesc, IID_PPV_ARGS(queue.GetAddressOf())), "Create command queue");
        D3D12_COMMAND_QUEUE_DESC computeQueueDesc{};
        computeQueueDesc.Type = D3D12_COMMAND_LIST_TYPE_COMPUTE;
        require(device->CreateCommandQueue(&computeQueueDesc, IID_PPV_ARGS(computeQueue.GetAddressOf())), "Create compute command queue");
        D3D12_COMMAND_QUEUE_DESC copyQueueDesc{};
        copyQueueDesc.Type = D3D12_COMMAND_LIST_TYPE_COPY;
        require(device->CreateCommandQueue(&copyQueueDesc, IID_PPV_ARGS(copyQueue.GetAddressOf())), "Create copy command queue");
        RECT rect{};
        GetClientRect(window, &rect);
        width = std::max<LONG>(1, rect.right);
        height = std::max<LONG>(1, rect.bottom);
        renderWidth = width;
        renderHeight = height;
        DXGI_SWAP_CHAIN_DESC1 swapDesc{};
        swapDesc.Width = width;
        swapDesc.Height = height;
        swapDesc.Format = pixelFormat;
        swapDesc.SampleDesc.Count = 1;
        swapDesc.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
        swapDesc.BufferCount = buffers;
        swapDesc.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
        swapDesc.Flags = swapFlags;
        ComPtr<IDXGISwapChain1> initialSwap;
        require(factory->CreateSwapChainForHwnd(queue.Get(), window, &swapDesc, nullptr, nullptr, initialSwap.GetAddressOf()), "Create swap chain");
        require(factory->MakeWindowAssociation(GetAncestor(window, GA_ROOT), DXGI_MWA_NO_ALT_ENTER), "Set DXGI window association");
        require(initialSwap.As(&swap), "Get DXGI swap chain interface");

        D3D12_DESCRIPTOR_HEAP_DESC desc{};
        desc.Type = D3D12_DESCRIPTOR_HEAP_TYPE_RTV;
        desc.NumDescriptors = overdrawRtv + 1;
        require(device->CreateDescriptorHeap(&desc, IID_PPV_ARGS(rtv.GetAddressOf())), "Create render target descriptor heap");
        rtvSize = device->GetDescriptorHandleIncrementSize(desc.Type);
        desc.Type = D3D12_DESCRIPTOR_HEAP_TYPE_DSV;
        desc.NumDescriptors = 2 + shadowCascadeCount;
        require(device->CreateDescriptorHeap(&desc, IID_PPV_ARGS(dsv.GetAddressOf())), "Create depth descriptor heap");
        dsvSize = device->GetDescriptorHandleIncrementSize(desc.Type);
        desc.Type = D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV;
        desc.NumDescriptors = 64;
        desc.Flags = D3D12_DESCRIPTOR_HEAP_FLAG_SHADER_VISIBLE;
        require(device->CreateDescriptorHeap(&desc, IID_PPV_ARGS(srv.GetAddressOf())), "Create shader resource heap");
        srvSize = device->GetDescriptorHandleIncrementSize(desc.Type);
        createTargets();
        createPipelines(studio);
        require(device->CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT, IID_PPV_ARGS(allocator.GetAddressOf())), "Create command allocator");
        require(device->CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT, allocator.Get(), nullptr, IID_PPV_ARGS(list.GetAddressOf())), "Create command list");
        require(list->Close(), "Close initial command list");
        require(device->CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_COMPUTE, IID_PPV_ARGS(computeAllocator.GetAddressOf())), "Create compute allocator");
        require(device->CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_COMPUTE, computeAllocator.Get(), nullptr, IID_PPV_ARGS(computeList.GetAddressOf())), "Create compute command list");
        require(computeList->Close(), "Close initial compute command list");
        require(device->CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_COPY, IID_PPV_ARGS(copyAllocator.GetAddressOf())), "Create copy allocator");
        require(device->CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_COPY, copyAllocator.Get(), nullptr, IID_PPV_ARGS(copyList.GetAddressOf())), "Create copy command list");
        require(copyList->Close(), "Close initial copy command list");
        require(device->CreateFence(0, D3D12_FENCE_FLAG_NONE, IID_PPV_ARGS(fence.GetAddressOf())), "Create frame fence");
        require(device->CreateFence(0, D3D12_FENCE_FLAG_NONE, IID_PPV_ARGS(computeFence.GetAddressOf())), "Create compute fence");
        require(device->CreateFence(0, D3D12_FENCE_FLAG_NONE, IID_PPV_ARGS(copyFence.GetAddressOf())), "Create copy fence");
        completed = CreateEventW(nullptr, FALSE, FALSE, nullptr);
        if (!completed) throw std::runtime_error("Create frame event failed");
        createCloudTextureView(nullptr,1,true,cloudWeatherSrv);
        if (!studio) uploadCloudTexture(cloudNoiseJob.get(),false,6,cloudNoise);
        createTerrainMaterials(planeMaterialJob.get(), solidMaterialJob.get(), surfaceLibraryJob.get());
#if VOXEL_PROFILING
        D3D12_QUERY_HEAP_DESC materialQueries{};
        materialQueries.Type=D3D12_QUERY_HEAP_TYPE_TIMESTAMP;materialQueries.Count=maxTimingQueries;
        require(device->CreateQueryHeap(&materialQueries,IID_PPV_ARGS(&materialTimestamps)),"Create material timing queries");
        const auto readHeap=heap(D3D12_HEAP_TYPE_READBACK);const auto queryBytes=buffer(maxTimingQueries*sizeof(UINT64));
        require(device->CreateCommittedResource(&readHeap,D3D12_HEAP_FLAG_NONE,&queryBytes,D3D12_RESOURCE_STATE_COPY_DEST,
            nullptr,IID_PPV_ARGS(&materialTimestampReadback)),"Create material timing readback");
        require(queue->GetTimestampFrequency(&timestampFrequency),"Get GPU timestamp frequency");
        {
            D3D12_QUERY_HEAP_DESC computeQueries{};
            computeQueries.Type = D3D12_QUERY_HEAP_TYPE_TIMESTAMP;
            computeQueries.Count = 2;
            require(device->CreateQueryHeap(&computeQueries, IID_PPV_ARGS(&computeTimestamps)), "Create compute timing queries");
            const auto pairBytes = buffer(2 * sizeof(UINT64));
            require(device->CreateCommittedResource(&readHeap, D3D12_HEAP_FLAG_NONE, &pairBytes, D3D12_RESOURCE_STATE_COPY_DEST,
                nullptr, IID_PPV_ARGS(&computeTimestampReadback)), "Create compute timing readback");
            require(computeQueue->GetTimestampFrequency(&computeTimestampFrequency), "Get compute timestamp frequency");
            D3D12_FEATURE_DATA_D3D12_OPTIONS3 options3{};
            if (SUCCEEDED(device->CheckFeatureSupport(D3D12_FEATURE_D3D12_OPTIONS3, &options3, sizeof(options3))) &&
                options3.CopyQueueTimestampQueriesSupported) {
                D3D12_QUERY_HEAP_DESC copyQueries{};
                copyQueries.Type = D3D12_QUERY_HEAP_TYPE_COPY_QUEUE_TIMESTAMP;
                copyQueries.Count = 2;
                if (SUCCEEDED(device->CreateQueryHeap(&copyQueries, IID_PPV_ARGS(&copyTimestamps))) &&
                    SUCCEEDED(device->CreateCommittedResource(&readHeap, D3D12_HEAP_FLAG_NONE, &pairBytes, D3D12_RESOURCE_STATE_COPY_DEST,
                        nullptr, IID_PPV_ARGS(&copyTimestampReadback))) &&
                    SUCCEEDED(copyQueue->GetTimestampFrequency(&copyTimestampFrequency)) && copyTimestampFrequency > 0) {
                    copyQueueTimingSupported = true;
                } else {
                    copyTimestamps.Reset();
                    copyTimestampReadback.Reset();
                }
            }
        }
#endif
    }

    ~Impl() {
        // Drain Direct, Compute, and Copy queues before releasing allocators and buffers.
        try { wait(); } catch (...) {}
        CloseHandle(completed);
    }

    D3D12_CPU_DESCRIPTOR_HANDLE target(UINT index) const {
        auto handle = rtv->GetCPUDescriptorHandleForHeapStart();
        handle.ptr += SIZE_T(index) * rtvSize;
        return handle;
    }
    D3D12_CPU_DESCRIPTOR_HANDLE depthTarget(UINT index) const {
        auto h = dsv->GetCPUDescriptorHandleForHeapStart(); h.ptr += SIZE_T(index) * dsvSize; return h;
    }
    D3D12_CPU_DESCRIPTOR_HANDLE shaderView(UINT index) const {
        auto h = srv->GetCPUDescriptorHandleForHeapStart(); h.ptr += SIZE_T(index) * srvSize; return h;
    }

    void texture(ComPtr<ID3D12Resource>& resource, UINT w, UINT h, UINT16 layers, DXGI_FORMAT format,
                 D3D12_RESOURCE_FLAGS flags, const D3D12_CLEAR_VALUE& clear) {
        auto desc = buffer(w);
        desc.Dimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D;
        desc.Height = h; desc.DepthOrArraySize = layers; desc.Format = format;
        desc.Layout = D3D12_TEXTURE_LAYOUT_UNKNOWN; desc.Flags = flags;
        const auto properties = heap(D3D12_HEAP_TYPE_DEFAULT);
        require(device->CreateCommittedResource(&properties, D3D12_HEAP_FLAG_NONE, &desc,
            D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, &clear, IID_PPV_ARGS(resource.ReleaseAndGetAddressOf())), "Create render texture");
    }

    std::array<UINT, 2> desiredRenderSize(const RenderSettings& settings) const {
        if (settings.taaEnabled && settings.tsrEnabled && settings.renderDebug == RenderDebug::Off &&
            settings.tsrScreenPercentage < 99.9) {
            const double scale = std::clamp(settings.tsrScreenPercentage / 100.0, 0.5, 1.0);
            const UINT rw = std::min(width, std::max<UINT>(64, UINT(std::lround(width * scale))));
            const UINT rh = std::min(height, std::max<UINT>(64, UINT(std::lround(height * scale))));
            return {rw, rh};
        }
        return {width, height};
    }

    void createTargets() {
        renderWidth = std::max<UINT>(1, renderWidth ? std::min(renderWidth, width) : width);
        renderHeight = std::max<UINT>(1, renderHeight ? std::min(renderHeight, height) : height);
        fragmentCounts.Reset();
        textureView(nullptr,overdrawFormat,overdrawSrv);
        for (UINT i = 0; i < buffers; ++i) {
            require(swap->GetBuffer(i, IID_PPV_ARGS(back[i].GetAddressOf())), "Get swap chain buffer");
            device->CreateRenderTargetView(back[i].Get(), nullptr, target(i));
        }
        D3D12_CLEAR_VALUE clear{};
        clear.Format = pixelFormat;
        texture(albedo, renderWidth, renderHeight, 1, pixelFormat, D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET, clear);
        device->CreateRenderTargetView(albedo.Get(), nullptr, target(buffers));
        clear.Format = hdrFormat;
        texture(normal, renderWidth, renderHeight, 1, hdrFormat, D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET, clear);
        device->CreateRenderTargetView(normal.Get(), nullptr, target(buffers + 1));
        texture(hdr, renderWidth, renderHeight, 1, hdrFormat, D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET, clear);
        device->CreateRenderTargetView(hdr.Get(), nullptr, target(buffers + 2));
        clear = {}; clear.Format = depthFormat; clear.DepthStencil.Depth = 0;
        texture(depth, renderWidth, renderHeight, 1, DXGI_FORMAT_R32_TYPELESS, D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL, clear);
        D3D12_DEPTH_STENCIL_VIEW_DESC view{};
        view.Format = depthFormat; view.ViewDimension = D3D12_DSV_DIMENSION_TEXTURE2D;
        device->CreateDepthStencilView(depth.Get(), &view, depthTarget(0));
        D3D12_SHADER_RESOURCE_VIEW_DESC shader{};
        shader.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        shader.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
        shader.Texture2D.MipLevels = 1;
        shader.Format = pixelFormat;
        device->CreateShaderResourceView(albedo.Get(), &shader, shaderView(0));
        shader.Format = hdrFormat;
        device->CreateShaderResourceView(normal.Get(), &shader, shaderView(1));
        device->CreateShaderResourceView(hdr.Get(), &shader, shaderView(4));
        shader.Format = DXGI_FORMAT_R32_FLOAT;
        device->CreateShaderResourceView(depth.Get(), &shader, shaderView(2));
        clear.Format=hdrFormat;
        texture(materialColor,renderWidth,renderHeight,1,hdrFormat,D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET,clear);
        texture(materialNormal,renderWidth,renderHeight,1,hdrFormat,D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET,clear);
        device->CreateRenderTargetView(materialColor.Get(),nullptr,target(buffers+14));
        device->CreateRenderTargetView(materialNormal.Get(),nullptr,target(buffers+15));
        shader.Format=hdrFormat;
        device->CreateShaderResourceView(materialColor.Get(),&shader,shaderView(22));
        device->CreateShaderResourceView(materialNormal.Get(),&shader,shaderView(23));
        clear.Format=DXGI_FORMAT_R32_UINT;
        texture(triangleIds,renderWidth,renderHeight,1,DXGI_FORMAT_R32_UINT,D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET,clear);
        device->CreateRenderTargetView(triangleIds.Get(),nullptr,target(buffers+16));
        shader.Format=DXGI_FORMAT_R32_UINT;
        device->CreateShaderResourceView(triangleIds.Get(),&shader,shaderView(25));
        const UINT cloudW = (renderWidth + 1) / 2, cloudH = (renderHeight + 1) / 2;
        texture(cloudLight, cloudW, cloudH, 1, hdrFormat, D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET,
                D3D12_CLEAR_VALUE{hdrFormat, {0, 0, 0, 1}});
        device->CreateRenderTargetView(cloudLight.Get(), nullptr, target(buffers + 3));
        D3D12_CLEAR_VALUE cloudClear{}; cloudClear.Format = DXGI_FORMAT_R32G32B32A32_FLOAT;
        texture(cloudDepth, cloudW, cloudH, 1, DXGI_FORMAT_R32G32B32A32_FLOAT,
                D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET, cloudClear);
        device->CreateRenderTargetView(cloudDepth.Get(), nullptr, target(buffers + 4));
        shader.Format = hdrFormat;
        device->CreateShaderResourceView(cloudLight.Get(), &shader, shaderView(7));
        shader.Format = DXGI_FORMAT_R32G32B32A32_FLOAT;
        device->CreateShaderResourceView(cloudDepth.Get(), &shader, shaderView(8));
        shader.Format = pixelFormat;
        device->CreateShaderResourceView(nullptr, &shader, shaderView(5)); // Reserved by D3D11 precision tests.
        texture(motion, renderWidth, renderHeight, 1, DXGI_FORMAT_R32G32B32A32_FLOAT, D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET, cloudClear);
        device->CreateRenderTargetView(motion.Get(), nullptr, target(buffers + 5));
        textureView(motion.Get(), DXGI_FORMAT_R32G32B32A32_FLOAT, 9);
        for (UINT i = 0; i < 2; ++i) {
            D3D12_CLEAR_VALUE colorClear{}; colorClear.Format = hdrFormat;
            // TSR / TAA history buffers always stay at native display resolution.
            texture(taaColor[i], width, height, 1, hdrFormat, D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET, colorClear);
            device->CreateRenderTargetView(taaColor[i].Get(), nullptr, target(buffers + 6 + 2 * i));
            D3D12_CLEAR_VALUE depthClear{}; depthClear.Format = DXGI_FORMAT_R32G32_FLOAT;
            texture(taaDepth[i], width, height, 1, DXGI_FORMAT_R32G32_FLOAT, D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET, depthClear);
            device->CreateRenderTargetView(taaDepth[i].Get(), nullptr, target(buffers + 7 + 2 * i));
            texture(cloudColor[i], cloudW, cloudH, 1, hdrFormat, D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET, colorClear);
            device->CreateRenderTargetView(cloudColor[i].Get(), nullptr, target(buffers + 10 + 2 * i));
            texture(cloudMetadata[i], cloudW, cloudH, 1, DXGI_FORMAT_R32G32B32A32_FLOAT,
                    D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET, cloudClear);
            device->CreateRenderTargetView(cloudMetadata[i].Get(), nullptr, target(buffers + 11 + 2 * i));
        }
        textureView(cloudLight.Get(), hdrFormat, 15);
        textureView(cloudDepth.Get(), DXGI_FORMAT_R32G32B32A32_FLOAT, 16);
        resetHistory();
    }

    void textureView(ID3D12Resource* resource, DXGI_FORMAT format, UINT slot) {
        D3D12_SHADER_RESOURCE_VIEW_DESC view{};
        view.Format = format; view.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
        view.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING; view.Texture2D.MipLevels = 1;
        device->CreateShaderResourceView(resource, &view, shaderView(slot));
    }

    void resetHistory() {
        historyValid = false;
        temporalFrame = 0;
        for (auto& entry : shadowCache) entry.valid = false;
    }

    void historyViews(UINT read, UINT write, bool taaEnabled, bool cloudEnabled) {
        textureView(taaColor[read].Get(), hdrFormat, 10);
        textureView(taaDepth[read].Get(), DXGI_FORMAT_R32G32_FLOAT, 11);
        textureView(cloudColor[read].Get(), hdrFormat, 12);
        textureView(cloudMetadata[read].Get(), DXGI_FORMAT_R32G32B32A32_FLOAT, 13);
        textureView(taaEnabled ? taaColor[write].Get() : hdr.Get(), hdrFormat, 14);
        textureView(cloudEnabled ? cloudColor[write].Get() : cloudLight.Get(), hdrFormat, 7);
        textureView(cloudEnabled ? cloudMetadata[write].Get() : cloudDepth.Get(), DXGI_FORMAT_R32G32B32A32_FLOAT, 8);
    }

    void uploadPreviousObjects(const std::vector<Vertex>& vertices, const Camera& camera) {
        // Zero-allocation O(N) contiguous-run motion lookup (1 hash lookup per object instead of 4 per vertex).
        nextMotionRanges.clear();
        nextMotionPositions.resize(vertices.size());
        scratchMotionOut.resize(std::max<std::size_t>(1, vertices.size()));

        const bool havePrevCam = previousCamera.has_value();
        const Vec prevEye = havePrevCam ? previousCamera->eye : Vec{};
        const Vec curEye = camera.eye;

        std::size_t i = 0;
        const std::size_t n = vertices.size();
        while (i < n) {
            const std::uint64_t mid = vertices[i].motionId;
            std::size_t runEnd = i + 1;
            while (runEnd < n && vertices[runEnd].motionId == mid) ++runEnd;
            const std::size_t runLen = runEnd - i;

            for (std::size_t k = 0; k < runLen; ++k) {
                nextMotionPositions[i + k] = vertices[i + k].position;
            }
            nextMotionRanges[mid] = {i, runLen};

            const auto prevIt = havePrevCam ? prevMotionRanges.find(mid) : prevMotionRanges.end();
            const bool valid = havePrevCam && prevIt != prevMotionRanges.end() && prevIt->second.second == runLen;
            if (valid) {
                const std::size_t prevBase = prevIt->second.first;
                for (std::size_t k = 0; k < runLen; ++k) {
                    const Vec p = prevMotionPositions[prevBase + k] - prevEye;
                    scratchMotionOut[i + k] = {float(p.x), float(p.y), float(p.z), 1.0f};
                }
            } else {
                for (std::size_t k = 0; k < runLen; ++k) {
                    const Vec p = vertices[i + k].position - curEye;
                    scratchMotionOut[i + k] = {float(p.x), float(p.y), float(p.z), 0.0f};
                }
            }
            i = runEnd;
        }
        if (n == 0) scratchMotionOut[0] = {};

        const auto size = UINT64(scratchMotionOut.size() * sizeof(scratchMotionOut.front()));
        if (previousObjectUpload.capacity < size) {
            const auto properties = heap(D3D12_HEAP_TYPE_UPLOAD);
            const auto desc = buffer(std::max(size, previousObjectUpload.capacity + previousObjectUpload.capacity / 2));
            require(device->CreateCommittedResource(&properties, D3D12_HEAP_FLAG_NONE, &desc,
                D3D12_RESOURCE_STATE_GENERIC_READ, nullptr, IID_PPV_ARGS(previousObjectUpload.resource.ReleaseAndGetAddressOf())), "Create object motion upload");
            previousObjectUpload.capacity = desc.Width;
        }
        void* pointer = nullptr; const D3D12_RANGE noReads{0, 0};
        require(previousObjectUpload.resource->Map(0, &noReads, &pointer), "Map object motion upload");
        std::memcpy(pointer, scratchMotionOut.data(), SIZE_T(size)); previousObjectUpload.resource->Unmap(0, nullptr);
        D3D12_SHADER_RESOURCE_VIEW_DESC view{};
        view.ViewDimension = D3D12_SRV_DIMENSION_BUFFER; view.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        view.Buffer.NumElements = UINT(scratchMotionOut.size()); view.Buffer.StructureByteStride = sizeof(scratchMotionOut.front());
        device->CreateShaderResourceView(previousObjectUpload.resource.Get(), &view, shaderView(17));
        prevMotionRanges.swap(nextMotionRanges);
        prevMotionPositions.swap(nextMotionPositions);
    }

    void createCloudTextureView(ID3D12Resource* resource,UINT levels,bool cube,UINT slot) {
        D3D12_SHADER_RESOURCE_VIEW_DESC view{};
        view.Format=pixelFormat;
        view.Shader4ComponentMapping=D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        if (cube) {
            view.ViewDimension=D3D12_SRV_DIMENSION_TEXTURECUBE;
            view.TextureCube.MipLevels=levels;
        } else {
            view.ViewDimension=D3D12_SRV_DIMENSION_TEXTURE3D;
            view.Texture3D.MipLevels=levels;
        }
        device->CreateShaderResourceView(resource,&view,shaderView(slot));
    }

    void uploadCloudTexture(const std::vector<CloudNoiseMip>& mips,bool cube,UINT slot,ComPtr<ID3D12Resource>& texture) {
        const UINT faces=cube?6:1, levels=UINT(mips.size()), count=faces*levels;
        auto desc = buffer(mips.front().edge);
        desc.Dimension = cube?D3D12_RESOURCE_DIMENSION_TEXTURE2D:D3D12_RESOURCE_DIMENSION_TEXTURE3D;
        desc.Height = mips.front().edge; desc.DepthOrArraySize = UINT16(cube?faces:mips.front().edge);
        desc.MipLevels = UINT16(levels); desc.Format = pixelFormat;
        desc.Layout = D3D12_TEXTURE_LAYOUT_UNKNOWN;
        const auto properties = heap(D3D12_HEAP_TYPE_DEFAULT);
        ComPtr<ID3D12Resource> next;
        require(device->CreateCommittedResource(&properties, D3D12_HEAP_FLAG_NONE, &desc,
            D3D12_RESOURCE_STATE_COPY_DEST, nullptr, IID_PPV_ARGS(&next)), "Create cloud texture");
        std::vector<D3D12_PLACED_SUBRESOURCE_FOOTPRINT> layouts(count);
        UINT64 bytes = 0;
        device->GetCopyableFootprints(&desc, 0, count, 0, layouts.data(), nullptr, nullptr, &bytes);
        ComPtr<ID3D12Resource> staging;
        const auto uploadHeap = heap(D3D12_HEAP_TYPE_UPLOAD);
        const auto uploadDesc = buffer(bytes);
        require(device->CreateCommittedResource(&uploadHeap, D3D12_HEAP_FLAG_NONE, &uploadDesc,
            D3D12_RESOURCE_STATE_GENERIC_READ, nullptr, IID_PPV_ARGS(&staging)), "Create cloud noise upload");
        void* data = nullptr; const D3D12_RANGE noReads{0, 0};
        require(staging->Map(0, &noReads, &data), "Map cloud noise upload");
        for (UINT i=0;i<count;++i) {
            const auto& mip=mips[i%levels];
            const auto& layout=layouts[i];
            const UINT slices=cube?1:mip.edge;
            const auto* source=mip.rgba.data()+SIZE_T(i/levels)*mip.edge*mip.edge*4;
            for (unsigned z=0;z<slices;++z) for (unsigned y=0;y<mip.edge;++y)
                std::memcpy(static_cast<std::uint8_t*>(data) + layout.Offset +
                    (SIZE_T(z) * mip.edge + y) * layout.Footprint.RowPitch,
                    source+(SIZE_T(z)*mip.edge+y)*mip.edge*4,mip.edge*4);
        }
        staging->Unmap(0, nullptr);
        require(allocator->Reset(), "Reset cloud upload allocator");
        require(list->Reset(allocator.Get(), nullptr), "Reset cloud upload commands");
        for (UINT i=0;i<count;++i) {
            D3D12_TEXTURE_COPY_LOCATION from{}, to{};
            from.pResource = staging.Get(); from.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
            from.PlacedFootprint = layouts[i];
            to.pResource = next.Get(); to.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX; to.SubresourceIndex = i;
            list->CopyTextureRegion(&to, 0, 0, 0, &from, nullptr);
        }
        transition(*list.Get(),next.Get(),D3D12_RESOURCE_STATE_COPY_DEST,
                   D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE|D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        require(list->Close(), "Close cloud upload commands");
        ID3D12CommandList* commands[]{list.Get()}; queue->ExecuteCommandLists(1, commands); submitted = true;
        wait();
        createCloudTextureView(next.Get(),levels,cube,slot);
        texture=std::move(next);
    }

    void prepareCloudWeather(CloudWeatherKey key) {
        if (weatherInstalled==key || weatherJob.valid()) return;
        weatherBuilding=key;
        weatherJob=std::async(std::launch::async,[key] { return makeCloudWeather(key); });
    }

    double cloudWeatherVisibility() const {
        const double t=std::clamp(milliseconds(weatherPublished)/720,0.0,1.0);
        return t*t*(3-2*t);
    }

    void updateCloudWeather(CloudWeatherKey key) {
        if (weatherJob.valid() && weatherJob.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
            const auto map=weatherJob.get();
            if (weatherBuilding==key && weatherInstalled!=key) {
                uploadCloudTexture(map.mips,true,cloudWeatherSrv,weatherTexture);
                weatherInstalled=key;
                weatherInfo={map.denseRegion,map.generationMs,0};
                weatherPublished=Clock::now();
                resetHistory();
            }
        }
        prepareCloudWeather(key);
    }

    void createStormOpticalCache() {
        auto desc=buffer(stormLightWidth);
        desc.Dimension=D3D12_RESOURCE_DIMENSION_TEXTURE3D;
        desc.Height=stormLightHeight;
        desc.DepthOrArraySize=stormLightDepth*stormLightSlots;
        desc.MipLevels=1;
        desc.Format=DXGI_FORMAT_R32_FLOAT;
        desc.Layout=D3D12_TEXTURE_LAYOUT_UNKNOWN;
        desc.Flags=D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS;
        const auto properties=heap(D3D12_HEAP_TYPE_DEFAULT);
        require(device->CreateCommittedResource(&properties,D3D12_HEAP_FLAG_NONE,&desc,
            D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE,nullptr,IID_PPV_ARGS(&stormOptical)),"Create storm optical cache");

        D3D12_SHADER_RESOURCE_VIEW_DESC read{};
        read.Format=desc.Format;
        read.ViewDimension=D3D12_SRV_DIMENSION_TEXTURE3D;
        read.Shader4ComponentMapping=D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        read.Texture3D.MipLevels=1;
        device->CreateShaderResourceView(stormOptical.Get(),&read,shaderView(stormOpticalSrv));
        D3D12_UNORDERED_ACCESS_VIEW_DESC write{};
        write.Format=desc.Format;
        write.ViewDimension=D3D12_UAV_DIMENSION_TEXTURE3D;
        write.Texture3D.WSize=desc.DepthOrArraySize;
        device->CreateUnorderedAccessView(stormOptical.Get(),nullptr,&write,shaderView(stormOpticalUav));

        const auto shader=compile("stormOpticalCS","cs_5_0");
        D3D12_COMPUTE_PIPELINE_STATE_DESC compute{};
        compute.pRootSignature=root.Get();
        compute.CS=shader.bytecode();
        require(device->CreateComputePipelineState(&compute,IID_PPV_ARGS(&stormOpticalPipeline)),"Create storm optical pipeline");
    }

    void updateStormOpticalCache(unsigned dirty) {
        transition(*list.Get(),stormOptical.Get(),D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE,D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        list->SetComputeRootSignature(root.Get());
        list->SetComputeRootConstantBufferView(0,frameUpload->GetGPUVirtualAddress());
        list->SetComputeRootDescriptorTable(2,srv->GetGPUDescriptorHandleForHeapStart());
        list->SetPipelineState(stormOpticalPipeline.Get());
        for (UINT slot=0;slot<stormLightSlots;++slot) {
            if (!(dirty&(1u<<slot))) continue;
            list->SetComputeRoot32BitConstant(1,slot,0);
            list->Dispatch(stormLightWidth/8,stormLightHeight/4,stormLightDepth/4);
        }
        transition(*list.Get(),stormOptical.Get(),D3D12_RESOURCE_STATE_UNORDERED_ACCESS,D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
    }

    #include "renderer_materials.inl"
    #include "renderer_atlas.inl"

    void setShadowResolution(int resolution) {
        if (!validShadowResolution(resolution)) throw std::invalid_argument("Shadow resolution must be 1024, 2048 or 4096");
        if (shadowResolution == UINT(resolution)) return;
        completeFrame();
        for (auto& entry : shadowCache) entry.valid = false;
        D3D12_CLEAR_VALUE clear{};
        clear.Format = depthFormat;
        clear.DepthStencil.Depth = 1;
        ComPtr<ID3D12Resource> next;
        texture(next, UINT(resolution), UINT(resolution), shadowCascadeCount, DXGI_FORMAT_R32_TYPELESS,
                D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL, clear);
        D3D12_DEPTH_STENCIL_VIEW_DESC view{};
        view.Format = depthFormat;
        view.ViewDimension = D3D12_DSV_DIMENSION_TEXTURE2DARRAY;
        view.Texture2DArray.ArraySize = 1;
        for (UINT i = 0; i < shadowCascadeCount; ++i) {
            view.Texture2DArray.FirstArraySlice = i;
            device->CreateDepthStencilView(next.Get(), &view, depthTarget(i + 1));
        }
        D3D12_SHADER_RESOURCE_VIEW_DESC shader{};
        shader.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        shader.Format = DXGI_FORMAT_R32_FLOAT;
        shader.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2DARRAY;
        shader.Texture2DArray.MipLevels = 1;
        shader.Texture2DArray.ArraySize = shadowCascadeCount;
        device->CreateShaderResourceView(next.Get(), &shader, shaderView(3));
        shadows = std::move(next);
        shadowResolution = UINT(resolution);
    }

    void createPipelines(bool studio) {
        D3D12_DESCRIPTOR_RANGE ranges[8]{};
        ranges[0].RangeType=D3D12_DESCRIPTOR_RANGE_TYPE_SRV;ranges[0].NumDescriptors=29;
        ranges[1].RangeType=D3D12_DESCRIPTOR_RANGE_TYPE_SRV;ranges[1].NumDescriptors=4;
        ranges[1].BaseShaderRegister=30;ranges[1].OffsetInDescriptorsFromTableStart=30;
        ranges[2].RangeType=D3D12_DESCRIPTOR_RANGE_TYPE_UAV;ranges[2].NumDescriptors=1;
        ranges[2].OffsetInDescriptorsFromTableStart=40;
        ranges[3].RangeType=D3D12_DESCRIPTOR_RANGE_TYPE_SRV;ranges[3].NumDescriptors=1;
        ranges[3].BaseShaderRegister=36;ranges[3].OffsetInDescriptorsFromTableStart=36;
        ranges[4].RangeType=D3D12_DESCRIPTOR_RANGE_TYPE_UAV;ranges[4].NumDescriptors=1;
        ranges[4].BaseShaderRegister=3;ranges[4].OffsetInDescriptorsFromTableStart=stormOpticalUav;
        ranges[5].RangeType=D3D12_DESCRIPTOR_RANGE_TYPE_SRV;ranges[5].NumDescriptors=1;
        ranges[5].BaseShaderRegister=cloudWeatherSrv;ranges[5].OffsetInDescriptorsFromTableStart=cloudWeatherSrv;
        ranges[6]=ranges[5];
        ranges[6].BaseShaderRegister=overdrawSrv;ranges[6].OffsetInDescriptorsFromTableStart=overdrawSrv;
        ranges[7]=ranges[5];
        ranges[7].BaseShaderRegister=ecologyPbrSrv;ranges[7].OffsetInDescriptorsFromTableStart=ecologyPbrSrv;
        D3D12_ROOT_PARAMETER parameters[19]{};
        parameters[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_CBV;
        parameters[0].Descriptor.ShaderRegister = 0;
        parameters[1].ParameterType = D3D12_ROOT_PARAMETER_TYPE_32BIT_CONSTANTS;
        parameters[1].Constants.ShaderRegister = 1; parameters[1].Constants.Num32BitValues = 5;
        parameters[2].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
        parameters[2].DescriptorTable.NumDescriptorRanges = UINT(std::size(ranges)); parameters[2].DescriptorTable.pDescriptorRanges = ranges;
        parameters[3].ParameterType=D3D12_ROOT_PARAMETER_TYPE_SRV;parameters[3].Descriptor.ShaderRegister=29;
        parameters[4].ParameterType=D3D12_ROOT_PARAMETER_TYPE_CBV;parameters[4].Descriptor.ShaderRegister=2;
        parameters[5].ParameterType=D3D12_ROOT_PARAMETER_TYPE_SRV;parameters[5].Descriptor.ShaderRegister=34;
        parameters[6].ParameterType=D3D12_ROOT_PARAMETER_TYPE_SRV;parameters[6].Descriptor.ShaderRegister=35;
        parameters[7].ParameterType=D3D12_ROOT_PARAMETER_TYPE_UAV;parameters[7].Descriptor.ShaderRegister=1;
        parameters[8].ParameterType=D3D12_ROOT_PARAMETER_TYPE_UAV;parameters[8].Descriptor.ShaderRegister=2;
        parameters[9].ParameterType=D3D12_ROOT_PARAMETER_TYPE_SRV;parameters[9].Descriptor.ShaderRegister=37;
        for (unsigned i=0;i<3;++i) {
            parameters[10+i].ParameterType=D3D12_ROOT_PARAMETER_TYPE_SRV;
            parameters[10+i].Descriptor.ShaderRegister=40+i;
        }
        parameters[13].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV; parameters[13].Descriptor.ShaderRegister = 44;
        parameters[14].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV; parameters[14].Descriptor.ShaderRegister = 45;
        parameters[15].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV; parameters[15].Descriptor.ShaderRegister = 46;
        parameters[16].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV; parameters[16].Descriptor.ShaderRegister = grassFieldSrv;
        parameters[17].ParameterType = D3D12_ROOT_PARAMETER_TYPE_UAV; parameters[17].Descriptor.ShaderRegister = 4;
        parameters[18].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV; parameters[18].Descriptor.ShaderRegister = 48;
        D3D12_STATIC_SAMPLER_DESC sampler{};
        sampler.Filter = D3D12_FILTER_COMPARISON_MIN_MAG_LINEAR_MIP_POINT;
        sampler.AddressU = sampler.AddressV = sampler.AddressW = D3D12_TEXTURE_ADDRESS_MODE_BORDER;
        sampler.ComparisonFunc = D3D12_COMPARISON_FUNC_LESS_EQUAL;
        sampler.BorderColor = D3D12_STATIC_BORDER_COLOR_OPAQUE_WHITE;
        sampler.MaxLOD = D3D12_FLOAT32_MAX;
        sampler.ShaderVisibility = D3D12_SHADER_VISIBILITY_PIXEL;
        D3D12_ROOT_SIGNATURE_DESC desc{};
        desc.NumParameters = UINT(std::size(parameters)); desc.pParameters = parameters;
        D3D12_STATIC_SAMPLER_DESC samplers[]{sampler, sampler, sampler, sampler};
        samplers[1].ShaderRegister = 1;
        samplers[1].Filter = D3D12_FILTER_MIN_MAG_MIP_LINEAR;
        samplers[1].AddressU = samplers[1].AddressV = samplers[1].AddressW = D3D12_TEXTURE_ADDRESS_MODE_WRAP;
        samplers[1].ComparisonFunc = D3D12_COMPARISON_FUNC_ALWAYS;
        samplers[1].ShaderVisibility=D3D12_SHADER_VISIBILITY_ALL;
        samplers[2] = samplers[1]; samplers[2].ShaderRegister = 2;
        samplers[2].AddressU = samplers[2].AddressV = samplers[2].AddressW = D3D12_TEXTURE_ADDRESS_MODE_CLAMP;
        samplers[2].ShaderVisibility=D3D12_SHADER_VISIBILITY_PIXEL;
        samplers[3]=samplers[1];samplers[3].ShaderRegister=3;
        samplers[3].ShaderVisibility=D3D12_SHADER_VISIBILITY_PIXEL;
        samplers[3].Filter=D3D12_FILTER_ANISOTROPIC;samplers[3].MaxAnisotropy=16;
        desc.NumStaticSamplers = UINT(std::size(samplers)); desc.pStaticSamplers = samplers;
        desc.Flags = D3D12_ROOT_SIGNATURE_FLAG_ALLOW_INPUT_ASSEMBLER_INPUT_LAYOUT;
        ComPtr<ID3DBlob> data;
        require(D3D12SerializeRootSignature(&desc, D3D_ROOT_SIGNATURE_VERSION_1, &data, nullptr), "Serialize root signature");
        require(device->CreateRootSignature(0, data->GetBufferPointer(), data->GetBufferSize(), IID_PPV_ARGS(&root)), "Create root signature");
        if (!studio) createStormOpticalCache();
        const auto properties = heap(D3D12_HEAP_TYPE_UPLOAD);
        const auto constantDesc = buffer((sizeof(FrameConstants) + 255) & ~UINT64(255));
        require(device->CreateCommittedResource(&properties, D3D12_HEAP_FLAG_NONE, &constantDesc,
            D3D12_RESOURCE_STATE_GENERIC_READ, nullptr, IID_PPV_ARGS(&frameUpload)), "Allocate frame constants");
        static constexpr D3D12_INPUT_ELEMENT_DESC inputs[] = {
            {"POSITION",0,DXGI_FORMAT_R32G32B32_FLOAT,0,0,D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA,0},
            {"POSITION",1,DXGI_FORMAT_R32G32B32_FLOAT,0,12,D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA,0},
            {"NORMAL",0,DXGI_FORMAT_R32G32B32_FLOAT,0,24,D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA,0},
            {"COLOR",0,pixelFormat,0,36,D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA,0}
        };
        static_assert(sizeof(GpuVertex) == 40);
        const auto vs = compile("surfaceVS", "vs_5_0"), ps = compile("surfacePS", "ps_5_0");
        D3D12_GRAPHICS_PIPELINE_STATE_DESC state{};
        state.pRootSignature = root.Get();
        state.VS = vs.bytecode();
        state.PS = ps.bytecode();
        state.SampleMask = std::numeric_limits<UINT>::max();
        state.RasterizerState.FillMode = D3D12_FILL_MODE_SOLID;
        state.RasterizerState.CullMode = D3D12_CULL_MODE_NONE;
        state.RasterizerState.DepthClipEnable = TRUE;
        state.BlendState.RenderTarget[0] = {FALSE,FALSE,D3D12_BLEND_ONE,D3D12_BLEND_ZERO,D3D12_BLEND_OP_ADD,
            D3D12_BLEND_ONE,D3D12_BLEND_ZERO,D3D12_BLEND_OP_ADD,D3D12_LOGIC_OP_NOOP,D3D12_COLOR_WRITE_ENABLE_ALL};
        state.BlendState.RenderTarget[1] = state.BlendState.RenderTarget[0];
        state.BlendState.RenderTarget[2] = state.BlendState.RenderTarget[0];
        state.BlendState.RenderTarget[3] = state.BlendState.RenderTarget[0];
        state.DepthStencilState.DepthEnable = TRUE;
        state.DepthStencilState.DepthWriteMask = D3D12_DEPTH_WRITE_MASK_ALL;
        state.DepthStencilState.DepthFunc = D3D12_COMPARISON_FUNC_GREATER_EQUAL;
        state.DepthStencilState.FrontFace = {D3D12_STENCIL_OP_KEEP,D3D12_STENCIL_OP_KEEP,D3D12_STENCIL_OP_KEEP,D3D12_COMPARISON_FUNC_ALWAYS};
        state.DepthStencilState.BackFace = state.DepthStencilState.FrontFace;
        state.InputLayout = {inputs, UINT(std::size(inputs))};
        state.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE;
        state.NumRenderTargets = 4; state.RTVFormats[0] = pixelFormat; state.RTVFormats[1] = hdrFormat;
        state.RTVFormats[2] = DXGI_FORMAT_R32G32B32A32_FLOAT;
        state.RTVFormats[3] = DXGI_FORMAT_R32_UINT;
        state.DSVFormat = depthFormat; state.SampleDesc.Count = 1;
        auto create = [&](const D3D12_GRAPHICS_PIPELINE_STATE_DESC& pso, ComPtr<ID3D12PipelineState>& output, const char* name) {
            require(device->CreateGraphicsPipelineState(&pso, IID_PPV_ARGS(output.ReleaseAndGetAddressOf())), name);
        };
        create(state, surfacePipeline, "Create G-buffer pipeline");
        auto countState=state;
        countState.DepthStencilState.DepthEnable=FALSE;
        countState.DepthStencilState.DepthWriteMask=D3D12_DEPTH_WRITE_MASK_ZERO;
        countState.DSVFormat=DXGI_FORMAT_UNKNOWN;
        countState.NumRenderTargets=1;
        std::fill(std::begin(countState.RTVFormats),std::end(countState.RTVFormats),DXGI_FORMAT_UNKNOWN);
        countState.RTVFormats[0]=overdrawFormat;
        auto& blend=countState.BlendState.RenderTarget[0];
        blend.BlendEnable=TRUE;
        blend.DestBlend=D3D12_BLEND_ONE;
        blend.RenderTargetWriteMask=D3D12_COLOR_WRITE_ENABLE_RED;
        ecologyOverdrawDescription=countState;
        const auto countPS=compile("surfaceOverdrawPS","ps_5_0");
        countState.PS=countPS.bytecode();
        create(countState,surfaceOverdraw,"Create surface overdraw pipeline");
        const auto fadeSurface=compile("surfaceTransitionPS","ps_5_0");
        const auto fadeDepth=compile("terrainDepthPS","ps_5_0");
        auto fadeState=state;
        fadeState.PS=fadeSurface.bytecode();
        create(fadeState,surfaceTransitionPipeline,"Create terrain overlap G-buffer pipeline");
        ecologyDrawDescription = state;
        ecologyDrawDescription.VS = {}; ecologyDrawDescription.PS = {};
        auto depthOnly = state;
        depthOnly.PS = {}; depthOnly.NumRenderTargets = 0;
        for (auto& format : depthOnly.RTVFormats) format = DXGI_FORMAT_UNKNOWN;
        create(depthOnly, depthPipeline, "Create reverse-Z depth prepass");
        auto fadeDepthState=depthOnly;
        fadeDepthState.PS=fadeDepth.bytecode();
        create(fadeDepthState,depthTransitionPipeline,"Create terrain overlap depth prepass");
        const auto shadowVS = compile("shadowVS", "vs_5_0");
        depthOnly.VS = shadowVS.bytecode();
        depthOnly.DepthStencilState.DepthFunc = D3D12_COMPARISON_FUNC_LESS_EQUAL;
        depthOnly.RasterizerState.DepthBias = 2; depthOnly.RasterizerState.SlopeScaledDepthBias = 1.5f;
        create(depthOnly, shadowPipeline, "Create CSM depth pipeline");
        fadeDepthState=depthOnly;
        fadeDepthState.PS=fadeDepth.bytecode();
        create(fadeDepthState,shadowTransitionPipeline,"Create terrain overlap CSM pipeline");
        ecologyShadowDescription = depthOnly;
        ecologyShadowDescription.VS = {};
        auto wire = state;
        wire.RasterizerState.FillMode = D3D12_FILL_MODE_WIREFRAME;
        wire.RasterizerState.DepthBias = 2; wire.RasterizerState.SlopeScaledDepthBias = 1;
        create(wire, wireframePipeline, "Create G-buffer wireframe pipeline");

        // GPU Hardware Skinning pipelines (static bind-pose mesh in VRAM + per-frame bone palette SRV)
        static constexpr D3D12_INPUT_ELEMENT_DESC skinnedInputs[] = {
            {"POSITION",     0, DXGI_FORMAT_R32G32B32_FLOAT,    0,  0, D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
            {"NORMAL",       0, DXGI_FORMAT_R32G32B32_FLOAT,    0, 12, D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
            {"COLOR",        0, DXGI_FORMAT_R8G8B8A8_UNORM,     0, 24, D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
            {"BLENDINDICES", 0, DXGI_FORMAT_R8G8B8A8_UINT,      0, 28, D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
            {"BLENDWEIGHT",  0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 32, D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0},
        };
        const auto skinVS = compile("skinnedSurfaceVS", "vs_5_0");
        const auto skinShadowVS = compile("skinnedShadowVS", "vs_5_0");
        auto skinState = state;
        skinState.InputLayout = {skinnedInputs, UINT(std::size(skinnedInputs))};
        skinState.VS = skinVS.bytecode();
        create(skinState, skinnedPipeline, "Create GPU skinning G-buffer pipeline");
        auto skinWire = skinState;
        skinWire.RasterizerState.FillMode = D3D12_FILL_MODE_WIREFRAME;
        skinWire.RasterizerState.DepthBias = 2; skinWire.RasterizerState.SlopeScaledDepthBias = 1;
        create(skinWire, skinnedWireframePipeline, "Create GPU skinning wireframe pipeline");
        auto skinShadow = depthOnly;
        skinShadow.InputLayout = {skinnedInputs, UINT(std::size(skinnedInputs))};
        skinShadow.VS = skinShadowVS.bytecode();
        create(skinShadow, skinnedShadowPipeline, "Create GPU skinning CSM shadow pipeline");
        auto overlay = state;
        overlay.NumRenderTargets = 1; overlay.RTVFormats[0] = hdrFormat;
        for (int i = 1; i < 8; ++i) overlay.RTVFormats[i] = DXGI_FORMAT_UNKNOWN;
        overlay.DepthStencilState.DepthEnable = FALSE;
        overlay.DepthStencilState.DepthWriteMask = D3D12_DEPTH_WRITE_MASK_ZERO;
        overlay.DSVFormat = DXGI_FORMAT_UNKNOWN;
        overlay.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_LINE;
        const auto linePS = compile("linePS", "ps_5_0");
        overlay.PS = linePS.bytecode();
        create(overlay, linePipeline, "Create HDR line overlay pipeline");
        if (!studio) {
            auto powder=overlay;
            const auto powderVS=compile("snowPowderVS","vs_5_0"), powderPS=compile("snowPowderPS","ps_5_0");
            powder.VS=powderVS.bytecode();
            powder.PS=powderPS.bytecode();
            powder.PrimitiveTopologyType=D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE;
            auto& powderBlend=powder.BlendState.RenderTarget[0];
            powderBlend.BlendEnable=TRUE;
            powderBlend.DestBlend=D3D12_BLEND_INV_SRC_ALPHA;
            powderBlend.DestBlendAlpha=D3D12_BLEND_INV_SRC_ALPHA;
            create(powder,snowPowderPipeline,"Create snow powder pipeline");
        }
        overlay.InputLayout = {};
        overlay.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE;
        const auto screenVS = compile("skyVS", "vs_5_0"), lightingPS = compile(studio?"modelStudioPS":"deferredPS", "ps_5_0");
        overlay.VS = screenVS.bytecode();
        overlay.PS = lightingPS.bytecode();
        create(overlay, lightingPipeline, "Create deferred HDR lighting pipeline");
        auto materialState=overlay;
        const auto materialPS=compile("materialPS","ps_5_0");
        materialState.PS=materialPS.bytecode();
        materialState.NumRenderTargets=2;materialState.RTVFormats[0]=materialState.RTVFormats[1]=hdrFormat;
        create(materialState,materialPipeline,"Create terrain material comparison pipeline");
        auto clouds = overlay;
        clouds.NumRenderTargets = 2; clouds.RTVFormats[1] = DXGI_FORMAT_R32G32B32A32_FLOAT;
        if (!studio) {
            atlasGeometryDescription = state;
            atlasGeometryDescription.VS = {}; atlasGeometryDescription.PS = {};
            atlasScreenDescription = materialState;
            atlasScreenDescription.VS = {}; atlasScreenDescription.PS = {};
            const auto cloudPS = compile("cloudPS", "ps_5_0");
            clouds.PS = cloudPS.bytecode();
            create(clouds, cloudPipeline, "Create half-resolution planetary cloud pipeline");
            const auto cloudResolve = compile("cloudResolvePS", "ps_5_0");
            clouds.PS = cloudResolve.bytecode();
            create(clouds, cloudResolvePipeline, "Create cloud temporal reconstruction pipeline");
        }
        const auto temporal = compile("temporalPS", "ps_5_0");
        clouds.PS = temporal.bytecode();
        clouds.RTVFormats[1] = DXGI_FORMAT_R32G32_FLOAT;
        create(clouds, temporalPipeline, "Create HDR temporal anti-aliasing pipeline");
        const auto postPS = compile("toneMapPS", "ps_5_0");
        overlay.PS = postPS.bytecode();
        overlay.RTVFormats[0] = pixelFormat;
        create(overlay, tonePipeline, "Create HDR tone mapping pipeline");
        const auto debugPS=compile("renderDebugPS","ps_5_0");
        overlay.PS=debugPS.bytecode();
        create(overlay,renderDebugPipeline,"Create render debug display pipeline");
    }

    void createEcologyPipelines() {
        static constexpr D3D12_INPUT_ELEMENT_DESC inputs[] = {
            {"POSITION",0,DXGI_FORMAT_R32G32B32_FLOAT,0,0,D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA,0},
            {"NORMAL",0,DXGI_FORMAT_R32G32B32_FLOAT,0,12,D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA,0},
            {"TEXCOORD",0,DXGI_FORMAT_R32G32_FLOAT,0,24,D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA,0},
            {"COLOR",0,pixelFormat,0,32,D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA,0},
            {"BLENDINDICES",0,DXGI_FORMAT_R32_UINT,0,36,D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA,0}
        };
        const auto cs = compile("ecologyCullCS", "cs_5_0");
        D3D12_COMPUTE_PIPELINE_STATE_DESC compute{};
        compute.pRootSignature = root.Get();
        compute.CS = cs.bytecode();
        require(device->CreateComputePipelineState(&compute, IID_PPV_ARGS(&ecologyCull)), "Create ecology culling pipeline");
        const auto deform=compile("ecologyDeformCS","cs_5_0");
        compute.CS=deform.bytecode();
        require(device->CreateComputePipelineState(&compute,IID_PPV_ARGS(&ecologyDeform)),"Create ecology pose pipeline");
        D3D12_INDIRECT_ARGUMENT_DESC dispatchArgument{};
        dispatchArgument.Type=D3D12_INDIRECT_ARGUMENT_TYPE_DISPATCH;
        D3D12_COMMAND_SIGNATURE_DESC dispatchSignature{sizeof(D3D12_DISPATCH_ARGUMENTS),1,&dispatchArgument,0};
        require(device->CreateCommandSignature(&dispatchSignature,nullptr,IID_PPV_ARGS(&ecologyDeformSignature)),
                "Create ecology pose dispatch signature");
        const auto build = [&](D3D12_GRAPHICS_PIPELINE_STATE_DESC desc, const ShaderBlob& vs, const char* pixel,
                               ComPtr<ID3D12PipelineState>& pipeline) {
            const auto ps = compile(pixel, "ps_5_0");
            desc.InputLayout = {inputs, UINT(std::size(inputs))};
            desc.VS = vs.bytecode();
            desc.PS = ps.bytecode();
            require(device->CreateGraphicsPipelineState(&desc, IID_PPV_ARGS(&pipeline)), "Create ecology draw pipeline");
        };
        const auto ecoVS = compile("ecologyVS", "vs_5_0");
        const auto ecoShadowVS = compile("ecologyShadowVS", "vs_5_0");
        build(ecologyDrawDescription, ecoVS, "ecologyPS", ecologyDraw);
        build(ecologyDrawDescription, ecoVS, "ecologyOpaquePS", ecologyDrawOpaque);
        auto ecologyDepth=ecologyDrawDescription;
        ecologyDepth.NumRenderTargets=0;
        std::fill(std::begin(ecologyDepth.RTVFormats),std::end(ecologyDepth.RTVFormats),DXGI_FORMAT_UNKNOWN);
        build(ecologyDepth,ecoVS,"ecologyDepthPS",ecologyDepthDither);
        ecologyDepth.InputLayout={inputs,UINT(std::size(inputs))};
        ecologyDepth.VS=ecoVS.bytecode();
        require(device->CreateGraphicsPipelineState(&ecologyDepth,IID_PPV_ARGS(&ecologyDepthOpaque)),
                "Create opaque ecology depth prepass");
        auto ecologyEqual=ecologyDrawDescription;
        ecologyEqual.DepthStencilState.DepthWriteMask=D3D12_DEPTH_WRITE_MASK_ZERO;
        ecologyEqual.DepthStencilState.DepthFunc=D3D12_COMPARISON_FUNC_EQUAL;
        build(ecologyEqual,ecoVS,"ecologyDepthEqualPS",ecologyEqualDither);
        build(ecologyEqual,ecoVS,"ecologyOpaquePS",ecologyEqualOpaque);
        {
            auto ecoWire = ecologyDrawDescription;
            ecoWire.RasterizerState.FillMode = D3D12_FILL_MODE_WIREFRAME;
            ecoWire.RasterizerState.DepthBias = 2;
            ecoWire.RasterizerState.SlopeScaledDepthBias = 1;
            build(ecoWire, ecoVS, "ecologyPS", ecologyWireframe);
            build(ecoWire, ecoVS, "ecologyOpaquePS", ecologyWireframeOpaque);
        }
        build(ecologyOverdrawDescription, ecoVS, "ecologyOverdrawPS", ecologyOverdraw);
        build(ecologyShadowDescription, ecoShadowVS, "ecologyShadowPS", ecologyShadow);
        {
            auto desc = ecologyShadowDescription;
            desc.InputLayout = {inputs, UINT(std::size(inputs))};
            desc.VS = ecoShadowVS.bytecode();
            desc.PS = {};
            require(device->CreateGraphicsPipelineState(&desc, IID_PPV_ARGS(&ecologyShadowOpaque)),
                    "Create opaque ecology shadow pipeline");
        }
        D3D12_INDIRECT_ARGUMENT_DESC args[2]{};
        args[0].Type = D3D12_INDIRECT_ARGUMENT_TYPE_CONSTANT;
        args[0].Constant = {1, 2, 2};
        args[1].Type = D3D12_INDIRECT_ARGUMENT_TYPE_DRAW_INDEXED;
        D3D12_COMMAND_SIGNATURE_DESC argumentSignature{};
        argumentSignature.ByteStride = sizeof(EcologyDrawCommand);
        argumentSignature.NumArgumentDescs = UINT(std::size(args));
        argumentSignature.pArgumentDescs = args;
        require(device->CreateCommandSignature(&argumentSignature, root.Get(), IID_PPV_ARGS(&ecologySignature)),
                "Create ecology indirect signature");
        uploadEcologyGeometry();
        const auto pbrSet = makeEcologyPbrSet();
        auto uploadEcoArray = [&](ComPtr<ID3D12Resource>& dest, const EcologyTextures& tex, unsigned slot) {
            std::vector<TextureUploadSource> sources;
            for (const auto& layer : tex) for (const auto& mip : layer)
                sources.push_back({mip.edge, mip.edge, 1, &mip.pixels});
            uploadColorTexture(dest, sources, tex[0][0].edge, tex[0][0].edge, unsigned(tex.size()),
                               unsigned(tex[0].size()), false, slot);
        };
        uploadEcoArray(ecologyAlbedo, pbrSet.albedo, 36);
        uploadEcoArray(ecologyPbr, pbrSet.pbr, ecologyPbrSrv);
    }

    void ecologyBuffer(ComPtr<ID3D12Resource>& resource, UINT64 size, D3D12_HEAP_TYPE type,
                       D3D12_RESOURCE_STATES state, D3D12_RESOURCE_FLAGS flags = D3D12_RESOURCE_FLAG_NONE) {
        if (resource && resource->GetDesc().Width >= size) return;
        auto desc = buffer((size + 65535) & ~UINT64(65535));
        desc.Flags = flags;
        const auto properties = heap(type);
        require(device->CreateCommittedResource(&properties, D3D12_HEAP_FLAG_NONE, &desc, state, nullptr,
            IID_PPV_ARGS(resource.ReleaseAndGetAddressOf())), "Allocate ecology buffer");
    }

    void writeEcologyUpload(ComPtr<ID3D12Resource>& destination, const void* source, UINT64 size) {
        ecologyBuffer(destination, size, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ);
        void* mapped = nullptr;
        const D3D12_RANGE noReads{0,0};
        require(destination->Map(0, &noReads, &mapped), "Map ecology upload");
        std::memcpy(mapped, source, std::size_t(size));
        const D3D12_RANGE written{0, SIZE_T(size)};
        destination->Unmap(0, &written);
    }

    void uploadEcologyGeometry() {
        using Key = std::array<std::uint32_t, sizeof(EcologyVertex) / sizeof(std::uint32_t)>;
        struct Hash {
            std::size_t operator()(const Key& key) const {
                std::uint64_t hash=14695981039346656037ull;
                for (const auto word : key) hash=(hash^word)*1099511628211ull;
                return std::size_t(hash);
            }
        };
        std::vector<EcologyVertex> vertices;
        std::vector<std::uint32_t> indices;
        std::vector<EcologyPivot> pivots(1);
        for (unsigned tier=0;tier<ecologyMeshTiers;++tier) for (unsigned kind=0;kind<plantKinds;++kind) {
            auto mesh=tier<ecologyTiers ? makeEcologyMesh(PlantKind(kind),tier) : makeEcologyImpostorMesh(PlantKind(kind));
            const auto offset=std::uint32_t(pivots.size()-1);
            if (offset+mesh.pivots.size()>65536) throw std::runtime_error("Ecology pivot buffer exceeds 16-bit indexing");
            auto& poseRange=ecologyPoseRanges[tier*plantKinds+kind];
            poseRange={offset+1,UINT(mesh.pivots.size()-1)};
            for (std::size_t i=1;i<mesh.pivots.size();++i) {
                auto pivot=mesh.pivots[i];
                poseRange.rootRadius=std::max(poseRange.rootRadius,std::hypot(pivot.center[0],pivot.center[1]));
                if (pivot.parent) pivot.parent+=offset;
                pivots.push_back(pivot);
            }
            ecologyRanges[tier*plantKinds+kind]={std::uint32_t(indices.size()),std::uint32_t(mesh.vertices.size())};
            std::unordered_map<Key,std::uint32_t,Hash> shared;
            shared.reserve(mesh.vertices.size()/3);
            for (auto v : mesh.vertices) {
                if (v.surfaceAndPivot&65535) v.surfaceAndPivot+=offset;
                Key key;
                std::memcpy(key.data(),&v,sizeof(v));
                const auto [it,inserted]=shared.try_emplace(key,std::uint32_t(vertices.size()));
                if (inserted) vertices.push_back(v);
                indices.push_back(it->second);
            }
        }
        const auto vertexBytes=UINT64(vertices.size())*sizeof(EcologyVertex);
        const auto indexBytes=UINT64(indices.size())*sizeof(std::uint32_t);
        const auto pivotBytes=UINT64(pivots.size())*sizeof(EcologyPivot);
        if (vertexBytes>UINT_MAX || indexBytes>UINT_MAX) throw std::runtime_error("Ecology geometry exceeds D3D12 buffer limits");
        ComPtr<ID3D12Resource> vertexUpload,indexUpload,pivotUpload;
        writeEcologyUpload(vertexUpload,vertices.data(),vertexBytes);
        writeEcologyUpload(indexUpload,indices.data(),indexBytes);
        writeEcologyUpload(pivotUpload,pivots.data(),pivotBytes);
        ecologyBuffer(ecologyGeometry,vertexBytes,D3D12_HEAP_TYPE_DEFAULT,D3D12_RESOURCE_STATE_COPY_DEST);
        ecologyBuffer(ecologyIndices,indexBytes,D3D12_HEAP_TYPE_DEFAULT,D3D12_RESOURCE_STATE_COPY_DEST);
        ecologyBuffer(ecologyPivots,pivotBytes,D3D12_HEAP_TYPE_DEFAULT,D3D12_RESOURCE_STATE_COPY_DEST);
        require(allocator->Reset(),"Reset ecology geometry allocator");
        require(list->Reset(allocator.Get(),nullptr),"Reset ecology geometry command list");
        list->CopyBufferRegion(ecologyGeometry.Get(),0,vertexUpload.Get(),0,vertexBytes);
        list->CopyBufferRegion(ecologyIndices.Get(),0,indexUpload.Get(),0,indexBytes);
        list->CopyBufferRegion(ecologyPivots.Get(),0,pivotUpload.Get(),0,pivotBytes);
        transition(*list.Get(),ecologyGeometry.Get(),D3D12_RESOURCE_STATE_COPY_DEST,D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER);
        transition(*list.Get(),ecologyIndices.Get(),D3D12_RESOURCE_STATE_COPY_DEST,D3D12_RESOURCE_STATE_INDEX_BUFFER);
        transition(*list.Get(),ecologyPivots.Get(),D3D12_RESOURCE_STATE_COPY_DEST,D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        require(list->Close(),"Close ecology geometry command list");
        ID3D12CommandList* commands[]{list.Get()};
        queue->ExecuteCommandLists(1,commands);
        submitted=true;
        wait();
        ecologyVertexView={ecologyGeometry->GetGPUVirtualAddress(),UINT(vertexBytes),sizeof(EcologyVertex)};
        ecologyIndexView={ecologyIndices->GetGPUVirtualAddress(),UINT(indexBytes),DXGI_FORMAT_R32_UINT};
    }

    void uploadEcology(const EcologySnapshot* snapshot) {
        completeFrame();
        ecologyPickReady = false;
        if (!snapshot || snapshot->instances.empty()) {
            ecologyCount = 0;
            ecologyUploadPending = false;
            ecologyReadStats = {};
            ecologyInput.Reset(); ecologyStaging.Reset(); ecologyVisible.Reset();
            ecologyArgs.Reset(); ecologyTemplate.Reset(); ecologyPoseWork.Reset();
            std::vector<EcologyGpuInstance>().swap(ecologyCasters);
            ecologyField = {};
            for (auto& buffer : ecologyFieldBuffers) buffer.Reset();
            ecologyFieldDirty = true;
            return;
        }
        if (!ecologyCull) createEcologyPipelines();
        ecologyCount = UINT(snapshot->instances.size());
        const UINT64 bytes = UINT64(ecologyCount) * sizeof(EcologyGpuInstance);
        writeEcologyUpload(ecologyStaging, snapshot->instances.data(), bytes);
        ecologyCasters.clear();
        std::copy_if(snapshot->instances.begin(), snapshot->instances.end(), std::back_inserter(ecologyCasters),
                     ecologyDistanceCaster);
        ecologyFieldDirty = true;
        ecologyBuffer(ecologyInput, bytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_COMMON);
        struct EcologyArgsPayload {
            std::array<EcologyDrawCommand, ecologyCommandCount> commands{};
            std::array<UINT, ecologyCommandCount> capacities{};
            D3D12_DISPATCH_ARGUMENTS deform{0,1,1};
            UINT poseBytes{};
            std::array<EcologyPoseRange, ecologyMeshTiers*plantKinds> poseRanges{};
        } payload{};
        static_assert(offsetof(EcologyArgsPayload,deform)==ecologyArgsBytes);
        static_assert(offsetof(EcologyArgsPayload,poseRanges)==ecologyArgsReadBytes);
        static_assert(sizeof(EcologyArgsPayload)==ecologyArgsPayloadBytes);
        payload.poseRanges=ecologyPoseRanges;
        const auto capFor = [](UINT count, UINT num, UINT den, UINT floorCap) -> UINT {
            if (!count) return 0;
            return std::min(count, std::max(floorCap, UINT((UINT64(count) * num + den - 1) / den)));
        };
        UINT visibleSlots = 0;
        for (UINT group = 0; group < 2 * ecologyMeshTiers + 4; ++group) {
            const bool shadowGroup = group >= 2 * ecologyMeshTiers;
            const bool ditherGroup = !shadowGroup && group >= ecologyMeshTiers;
            // Use LOD2 meshes for CSM shadows (~5x fewer tris than LOD1, identical PCF silhouette).
            const UINT tier = shadowGroup ? 2u : (group % ecologyMeshTiers);
            for (UINT kind = 0; kind < plantKinds; ++kind) {
                const UINT cmd = group * plantKinds + kind;
                const auto range = ecologyRanges[tier * plantKinds + kind];
                const UINT distant = kind==unsigned(PlantKind::Pine) ? snapshot->distantPines : 0;
                const UINT count = snapshot->counts[kind]-distant;
                const bool tree = ecologyTree(PlantKind(kind));
                const bool grass = kind < 5 || (kind >= 15 && kind < 20) || kind == 22;
                const bool carpetKind = kind == unsigned(PlantKind::Carpet);
                const bool plumeKind = kind == unsigned(PlantKind::Silvergrass);
                UINT cap = 0;
                if (range.count>0 && (count || (tier==3 && distant))) {
                    if (shadowGroup) {
                        const UINT shadowIdx = group - 2 * ecologyMeshTiers;
                        if (shadowIdx < 2) {
                            if (!grass && kind >= 5)
                                cap = shadowIdx == 0 ? capFor(count, 1, 8, 128) : capFor(count, 1, 16, 64);
                        } else if (tree || kind == unsigned(PlantKind::Boulder)) {
                            cap = shadowIdx == 2 ? capFor(count, 1, 5, 256) : capFor(count, 1, 7, 128);
                        }
                    } else if (tier == 3) {
                        if (tree) cap = capFor(count, 2, 5, 256) + distant;
                    } else if (!ditherGroup) {
                        // Reserve room in the fixed GPU compaction buffer for GPU CS sub-clump amplification
                        // on Carpet (3x near / 2x mid) and Silvergrass plumes (4x near-mid / 2x far hillside).
                        if (tier == 0) {
                            const UINT amp = plumeKind ? 4u : carpetKind ? 3u : 1u;
                            cap = capFor(count * amp, 1, 5, 256 * amp);
                        } else if (tier == 1) {
                            const UINT amp = plumeKind ? 4u : carpetKind ? 2u : 1u;
                            cap = capFor(count * amp, 1, 4, 256 * amp);
                        } else {
                            const UINT amp = plumeKind ? 2u : 1u;
                            cap = capFor(count * amp, grass ? 1 : 1, plumeKind ? 3 : grass ? 5 : 3, 256 * amp);
                        }
                    } else {
                        if (tier == 0) {
                            const UINT amp = plumeKind ? 4u : carpetKind ? 3u : 1u;
                            cap = capFor(count * amp, 1, 8, 128 * amp);
                        } else if (tier == 1) {
                            const UINT amp = plumeKind ? 4u : carpetKind ? 2u : 1u;
                            cap = capFor(count * amp, 1, 6, 128 * amp);
                        } else {
                            const UINT amp = plumeKind ? 2u : 1u;
                            cap = capFor(count * amp, grass ? 1 : 1, plumeKind ? 5 : grass ? 8 : 3, 256 * amp);
                        }
                    }
                }
                payload.commands[cmd] = {visibleSlots, tier, {range.count, 0, range.first, 0, 0}};
                payload.capacities[cmd] = cap;
                visibleSlots += cap;
            }
        }
        const UINT64 visibleBytes = std::max<UINT64>(UINT64(visibleSlots) * ecologyVisibleStride, 65536);
        if (ecologyVisible && ecologyVisible->GetDesc().Width > visibleBytes * 2 &&
            ecologyVisible->GetDesc().Width > 16u * 1024u * 1024u) ecologyVisible.Reset();
        ecologyBuffer(ecologyVisible, visibleBytes, D3D12_HEAP_TYPE_DEFAULT,
                      D3D12_RESOURCE_STATE_COMMON, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
        writeEcologyUpload(ecologyTemplate, &payload, sizeof(payload));
        ecologyBuffer(ecologyArgs, sizeof(payload), D3D12_HEAP_TYPE_DEFAULT,
                      D3D12_RESOURCE_STATE_COMMON, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
        ecologyBuffer(ecologyPoseWork,ecologyPoseWorkBytes,D3D12_HEAP_TYPE_DEFAULT,
                      D3D12_RESOURCE_STATE_COMMON,D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
        ecologyUploadPending = true;
    }

#if VOXEL_PROFILING
    #include "renderer_perf.inl"
#endif
    bool submitCopyQueue(bool copyTerrain, bool drawPlants, bool copySkinned) {
        const bool copyEcoInput = drawPlants && ecologyUploadPending;
        if (!copyTerrain && !drawPlants && !copySkinned) return false;
        require(copyAllocator->Reset(), "Reset copy allocator");
        require(copyList->Reset(copyAllocator.Get(), nullptr), "Reset copy command list");
#if VOXEL_PROFILING
        if (copyTimestamps) copyList->EndQuery(copyTimestamps.Get(), D3D12_QUERY_TYPE_TIMESTAMP, 0);
#endif
        if (copyTerrain) {
            copyTerrainPages(terrainPages);
            copyTerrainPages(stagedTerrainPages);
            copyTerrainPages(modelPages);
            terrainCopiesPending = false;
        }
        if (copySkinned) {
            for (auto& speciesLods : skinnedLods) {
                for (auto& lod : speciesLods) {
                    if (!lod.dirty) continue;
                    copyList->CopyBufferRegion(lod.resource.Get(), 0, lod.staging.Get(), 0, lod.stagingBytes);
                    lod.dirty = false;
                }
            }
            skinnedCopiesPending = false;
        }
        if (copyEcoInput) {
            copyList->CopyBufferRegion(ecologyInput.Get(), 0, ecologyStaging.Get(), 0, UINT64(ecologyCount) * sizeof(EcologyGpuInstance));
            ecologyUploadPending = false;
        }
        if (drawPlants) {
            copyList->CopyBufferRegion(ecologyArgs.Get(),0,ecologyTemplate.Get(),0,ecologyArgsPayloadBytes);
        }
#if VOXEL_PROFILING
        if (copyTimestamps) {
            copyList->EndQuery(copyTimestamps.Get(), D3D12_QUERY_TYPE_TIMESTAMP, 1);
            copyList->ResolveQueryData(copyTimestamps.Get(), D3D12_QUERY_TYPE_TIMESTAMP, 0, 2, copyTimestampReadback.Get(), 0);
        }
#endif
        require(copyList->Close(), "Close copy command list");
        ID3D12CommandList* cmds[]{copyList.Get()};
#if VOXEL_PROFILING
        perfSubmit(perf::Copy,copyQueue.Get(),copyQueueTimingSupported ? copyTimestampFrequency : 0);
#endif
        copyQueue->ExecuteCommandLists(1, cmds);
        ++copyFenceValue;
#if VOXEL_PROFILING
        perfSignal(trace,perf::Copy,copyFenceValue);
#endif
        require(copyQueue->Signal(copyFence.Get(), copyFenceValue), "Signal copy queue fence");
        return true;
    }

    bool submitComputeQueue(bool drawPlants, bool waitForCopy, bool cachePoses) {
        if (!drawPlants) return false;
#if VOXEL_PROFILING
        if (waitForCopy) perfWait(perf::Compute,perf::Copy,copyFenceValue);
#endif
        if (waitForCopy) require(computeQueue->Wait(copyFence.Get(), copyFenceValue), "Compute queue wait on copy queue");
        require(computeAllocator->Reset(), "Reset compute allocator");
        require(computeList->Reset(computeAllocator.Get(), nullptr), "Reset compute command list");
#if VOXEL_PROFILING
        computeList->EndQuery(computeTimestamps.Get(), D3D12_QUERY_TYPE_TIMESTAMP, 0);
#endif
        computeList->SetComputeRootSignature(root.Get());
        computeList->SetComputeRootConstantBufferView(0, frameUpload->GetGPUVirtualAddress());
        computeList->SetComputeRootShaderResourceView(5, ecologyInput->GetGPUVirtualAddress());
        computeList->SetComputeRootUnorderedAccessView(7, ecologyArgs->GetGPUVirtualAddress());
        computeList->SetComputeRootUnorderedAccessView(8, ecologyVisible->GetGPUVirtualAddress());
        computeList->SetComputeRootUnorderedAccessView(17,ecologyPoseWork->GetGPUVirtualAddress());
        computeList->SetComputeRootShaderResourceView(9,ecologyPivots->GetGPUVirtualAddress());
        computeList->SetComputeRootShaderResourceView(16,grassFieldUpload.resource ?
            grassFieldUpload.resource->GetGPUVirtualAddress() : frameUpload->GetGPUVirtualAddress());
        if (cachePoses) {
            transition(*computeList.Get(),ecologyArgs.Get(),D3D12_RESOURCE_STATE_COMMON,D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
            transition(*computeList.Get(),ecologyPoseWork.Get(),D3D12_RESOURCE_STATE_COMMON,D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        }
        computeList->SetPipelineState(ecologyCull.Get());
#if VOXEL_PROFILING
        if (trace) {
            trace->cullThreads=UINT64((ecologyCount+127)/128)*128;
            if (trace->flags & 1) perfEvent(computeList.Get(),perf::PassCount);
        }
#endif
        computeList->Dispatch((ecologyCount + 127) / 128, 1, 1);
#if VOXEL_PROFILING
        if (trace && (trace->flags & 1)) computeList->EndEvent();
#endif
        if (cachePoses) {
            // Publish the job list and indirect count before filling the poses.
            // Direct consumes the resulting buffer after the Compute fence.
            D3D12_RESOURCE_BARRIER poseBarrier{};
            poseBarrier.Type=D3D12_RESOURCE_BARRIER_TYPE_UAV;
            poseBarrier.UAV.pResource=ecologyPoseWork.Get();
            computeList->ResourceBarrier(1,&poseBarrier);
            transition(*computeList.Get(),ecologyArgs.Get(),D3D12_RESOURCE_STATE_UNORDERED_ACCESS,D3D12_RESOURCE_STATE_INDIRECT_ARGUMENT);
            computeList->SetPipelineState(ecologyDeform.Get());
#if VOXEL_PROFILING
            constexpr char poseMarker[]="Ecology pose cache";
            if (trace && (trace->flags & 1)) computeList->BeginEvent(1,poseMarker,sizeof(poseMarker));
#endif
            computeList->ExecuteIndirect(ecologyDeformSignature.Get(),1,ecologyArgs.Get(),ecologyArgsBytes,nullptr,0);
#if VOXEL_PROFILING
            if (trace && (trace->flags & 1)) computeList->EndEvent();
#endif
            transition(*computeList.Get(),ecologyArgs.Get(),D3D12_RESOURCE_STATE_INDIRECT_ARGUMENT,D3D12_RESOURCE_STATE_COMMON);
            transition(*computeList.Get(),ecologyPoseWork.Get(),D3D12_RESOURCE_STATE_UNORDERED_ACCESS,D3D12_RESOURCE_STATE_COMMON);
        }
#if VOXEL_PROFILING
        computeList->EndQuery(computeTimestamps.Get(), D3D12_QUERY_TYPE_TIMESTAMP, 1);
        computeList->ResolveQueryData(computeTimestamps.Get(), D3D12_QUERY_TYPE_TIMESTAMP, 0, 2, computeTimestampReadback.Get(), 0);
#endif
        require(computeList->Close(), "Close compute command list");
        ID3D12CommandList* cmds[]{computeList.Get()};
#if VOXEL_PROFILING
        perfSubmit(perf::Compute,computeQueue.Get(),computeTimestampFrequency);
#endif
        computeQueue->ExecuteCommandLists(1, cmds);
        ++computeFenceValue;
#if VOXEL_PROFILING
        perfSignal(trace,perf::Compute,computeFenceValue);
#endif
        require(computeQueue->Signal(computeFence.Get(), computeFenceValue), "Signal compute queue fence");
        return true;
    }

    void prepareEcologyShadow(const Camera& camera, Vec sun, FrameConstants& frame) {
        if (!camera.settings.ecologyDistanceShadows || frame.shadow[0] < .5f || ecologyCasters.empty()) return;
        if (ecologyFieldDirty || length(camera.eye - ecologyField.origin) > 36 ||
            dot(sun, ecologyField.axes[2]) < .99999) {
            ecologyField = makeEcologyShadowField(ecologyCasters, camera.eye, sun);
            ecologyFieldDirty = false;
            if (!ecologyField.proxies.empty()) {
                writeEcologyUpload(ecologyFieldBuffers[0], ecologyField.proxies.data(),
                                  UINT64(ecologyField.proxies.size()) * sizeof(EcologyShadowProxy));
                writeEcologyUpload(ecologyFieldBuffers[1], ecologyField.bins.data(),
                                  UINT64(ecologyField.bins.size()) * sizeof(EcologyShadowBin));
                writeEcologyUpload(ecologyFieldBuffers[2], ecologyField.indices.data(),
                                  UINT64(ecologyField.indices.size()) * sizeof(std::uint32_t));
            }
        }
        if (ecologyField.proxies.empty()) return;
        frame.ecologyField[0] = float(ecologyShadowBinsPerAxis);
        frame.ecologyField[1] = float(ecologyShadowBinSize);
        frame.ecologyField[2] = ecologyShadowNear;
        frame.ecologyField[3] = ecologyShadowFar;
        for (unsigned row=0;row<3;++row) {
            for (int c=0;c<3;++c) frame.ecologyFieldRows[row][c] = float(ecologyField.axes[row][c]);
            frame.ecologyFieldRows[row][3] = float(dot(camera.eye - ecologyField.origin,ecologyField.axes[row]));
        }
    }

    void bindEcologyGeometry() {
        list->SetGraphicsRootShaderResourceView(5, ecologyInput->GetGPUVirtualAddress());
        list->SetGraphicsRootShaderResourceView(6, ecologyVisible->GetGPUVirtualAddress());
        list->SetGraphicsRootShaderResourceView(9, ecologyPivots->GetGPUVirtualAddress());
        list->SetGraphicsRootShaderResourceView(18,ecologyPoseWork->GetGPUVirtualAddress());
        list->IASetVertexBuffers(0, 1, &ecologyVertexView);
        list->IASetIndexBuffer(&ecologyIndexView);
    }

    void drawEcologyDepth() {
        bindEcologyGeometry();
        constexpr UINT bucketCommands=ecologyMeshTiers*plantKinds;
        list->SetPipelineState(ecologyDepthOpaque.Get());
        list->ExecuteIndirect(ecologySignature.Get(),bucketCommands,ecologyArgs.Get(),0,nullptr,0);
        list->SetPipelineState(ecologyDepthDither.Get());
        list->ExecuteIndirect(ecologySignature.Get(),bucketCommands,ecologyArgs.Get(),
                              UINT64(bucketCommands)*sizeof(EcologyDrawCommand),nullptr,0);
    }

    void drawEcology(bool shadowPass, bool countFragments=false, UINT shadowCascade=0, bool wireframe=false,
                     bool depthEqual=false) {
        bindEcologyGeometry();
        if (shadowPass) {
            const UINT baseGroup = 2 * ecologyMeshTiers + (shadowCascade == 0 ? 0u : 2u);
            const UINT64 opaqueOffset = UINT64(baseGroup * plantKinds) * sizeof(EcologyDrawCommand);
            const UINT64 ditherOffset = UINT64((baseGroup + 1) * plantKinds) * sizeof(EcologyDrawCommand);
            list->SetPipelineState(ecologyShadowOpaque.Get());
            list->ExecuteIndirect(ecologySignature.Get(), plantKinds, ecologyArgs.Get(), opaqueOffset, nullptr, 0);
            list->SetPipelineState(ecologyShadow.Get());
            list->ExecuteIndirect(ecologySignature.Get(), plantKinds, ecologyArgs.Get(), ditherOffset, nullptr, 0);
        } else {
            constexpr UINT bucketCommands = ecologyMeshTiers * plantKinds;
            constexpr UINT64 ditherOffset = UINT64(bucketCommands) * sizeof(EcologyDrawCommand);
#if VOXEL_PROFILING
            if (!countFragments) perfBoundary(perf::Opaque,true);
#endif
            list->SetPipelineState(countFragments ? ecologyOverdraw.Get() :
                                   wireframe ? ecologyWireframeOpaque.Get() :
                                   depthEqual ? ecologyEqualOpaque.Get() : ecologyDrawOpaque.Get());
            list->ExecuteIndirect(ecologySignature.Get(), bucketCommands, ecologyArgs.Get(), 0, nullptr, 0);
#if VOXEL_PROFILING
            if (!countFragments) {
                perfBoundary(perf::Opaque,false);
                perfBoundary(perf::Dither,true);
            }
#endif
            list->SetPipelineState(countFragments ? ecologyOverdraw.Get() :
                                   wireframe ? ecologyWireframe.Get() :
                                   depthEqual ? ecologyEqualDither.Get() : ecologyDraw.Get());
            list->ExecuteIndirect(ecologySignature.Get(), bucketCommands, ecologyArgs.Get(), ditherOffset, nullptr, 0);
#if VOXEL_PROFILING
            if (!countFragments) perfBoundary(perf::Dither,false);
#endif
        }
    }

    void checkDevice(const char* label) {
        const HRESULT status=device->GetDeviceRemovedReason();
        if (SUCCEEDED(status)) return;
        ComPtr<ID3D12DeviceRemovedExtendedData> dred;
        if (debugLayer && SUCCEEDED(device.As(&dred))) {
            std::ostringstream detail;
            detail<<label<<" (HRESULT 0x"<<std::hex<<unsigned(status)<<')';
            D3D12_DRED_PAGE_FAULT_OUTPUT fault{};
            if (SUCCEEDED(dred->GetPageFaultAllocationOutput(&fault)) && fault.PageFaultVA)
                detail<<" GPU page fault address 0x"<<fault.PageFaultVA;
            D3D12_DRED_AUTO_BREADCRUMBS_OUTPUT breadcrumbs{};
            if (SUCCEEDED(dred->GetAutoBreadcrumbsOutput(&breadcrumbs))) {
                for (const auto* node=breadcrumbs.pHeadAutoBreadcrumbNode; node; node=node->pNext) {
                    if (node->pLastBreadcrumbValue && *node->pLastBreadcrumbValue<node->BreadcrumbCount) {
                        detail<<" First incomplete command list at operation "
                              <<std::dec<<*node->pLastBreadcrumbValue<<" of "<<node->BreadcrumbCount;
                        break;
                    }
                }
            }
            throw std::runtime_error(detail.str());
        }
        require(status,label);
    }

    void waitFence(ID3D12Fence* targetFence, UINT64 value, const char* label) {
        if (!targetFence || targetFence->GetCompletedValue() >= value) return;
#if VOXEL_PROFILING
        if (trace) {
            trace->cpuFence=value;
            trace->cpuProducer=targetFence==fence.Get() ? perf::Direct : targetFence==computeFence.Get() ? perf::Compute : perf::Copy;
            trace->cpuWait.start=perf::now();
        }
#endif
        require(targetFence->SetEventOnCompletion(value, completed), label);
        if (WaitForSingleObject(completed, 15000) != WAIT_OBJECT_0) {
            checkDevice(label);
            throw std::runtime_error(std::string(label)+" timed out");
        }
        PERF_STAMP(cpuWait.end);
    }

    void wait() {
        const bool hadWork = submitted ||
            (computeFence && computeFence->GetCompletedValue() < computeFenceValue) ||
            (copyFence && copyFence->GetCompletedValue() < copyFenceValue);
        if (!hadWork) return;
        if (submitted) {
            ++lastFence;
#if VOXEL_PROFILING
            if (pendingFrame) perfSignal(pendingFrame->capture,perf::Direct,lastFence);
#endif
            require(queue->Signal(fence.Get(), lastFence), "Signal frame fence");
            waitFence(fence.Get(), lastFence, "Wait for frame fence");
            submitted = false;
        }
        // Guarantee Copy/Compute allocators and staging buffers are idle before reuse or release.
        waitFence(computeFence.Get(), computeFenceValue, "Wait for compute fence");
        waitFence(copyFence.Get(), copyFenceValue, "Wait for copy fence");
        checkDevice("Direct3D 12 device was removed");
        inFlightCaptureReads.clear();
        checkValidation();
    }

    void checkValidation() {
        if (infoQueue) {
            for (UINT64 i = 0; i < infoQueue->GetNumStoredMessagesAllowedByRetrievalFilter(); ++i) {
                SIZE_T length = 0; infoQueue->GetMessage(i, nullptr, &length);
                std::vector<std::uint8_t> storage(length);
                auto* message = reinterpret_cast<D3D12_MESSAGE*>(storage.data());
                if (SUCCEEDED(infoQueue->GetMessage(i, message, &length)) &&
                    message->Severity <= D3D12_MESSAGE_SEVERITY_ERROR)
                    throw std::runtime_error(std::string("D3D12 validation: ") + message->pDescription);
            }
        }
    }

    template<class VertexType>
    void upload(Upload& result, const std::vector<VertexType>& vertices) {
        const UINT64 size = UINT64(vertices.size()) * sizeof(GpuVertex);
        if (size > std::numeric_limits<UINT>::max()) throw std::runtime_error("Vertex buffer is too large");
        result.count = UINT(vertices.size());
        if (!size) return;
        if (result.capacity < size) {
            const auto properties = heap(D3D12_HEAP_TYPE_UPLOAD);
            const auto desc = buffer(std::max(size, result.capacity + result.capacity / 2));
            require(device->CreateCommittedResource(&properties, D3D12_HEAP_FLAG_NONE, &desc, D3D12_RESOURCE_STATE_GENERIC_READ,
                                                     nullptr, IID_PPV_ARGS(result.resource.ReleaseAndGetAddressOf())), "Allocate vertex buffer");
            result.capacity = desc.Width;
        }
        void* pointer = nullptr;
        const D3D12_RANGE noReads{0, 0};
        require(result.resource->Map(0, &noReads, &pointer), "Map vertex buffer");
        if constexpr (std::is_same_v<VertexType, GpuVertex> || std::is_same_v<VertexType, EcologyVertex>) {
            std::memcpy(pointer, vertices.data(), SIZE_T(size));
        } else {
            auto* packed = static_cast<GpuVertex*>(pointer);
            for (const auto& vertex : vertices) *packed++ = packVertex(vertex);
        }
        const D3D12_RANGE written{0, SIZE_T(size)};
        result.resource->Unmap(0, &written);
        result.view = {result.resource->GetGPUVirtualAddress(), UINT(size), UINT(sizeof(GpuVertex))};
    }

    template<class Id>
    void copyTerrainPages(std::map<Id, TerrainPage>& pages) {
        for (auto& item : pages) {
            auto& page = item.second;
            if (!page.dirty) continue;
            if (!page.vertices || page.vertices->GetDesc().Width < page.staging.view.SizeInBytes) {
                const auto properties = heap(D3D12_HEAP_TYPE_DEFAULT);
                const auto desc = buffer(page.staging.capacity);
                require(device->CreateCommittedResource(&properties, D3D12_HEAP_FLAG_NONE, &desc,
                    D3D12_RESOURCE_STATE_COMMON, nullptr,
                    IID_PPV_ARGS(page.vertices.ReleaseAndGetAddressOf())), "Allocate device terrain buffer");
            }
            const auto size = page.staging.view.SizeInBytes;
            copyList->CopyBufferRegion(page.vertices.Get(), 0, page.staging.resource.Get(), 0, size);
            page.view = {page.vertices->GetGPUVirtualAddress(), size, UINT(sizeof(GpuVertex))};
            page.dirty = false;
        }
    }

    Readback copyReadback(ID3D12Resource* source, UINT subresource, D3D12_RESOURCE_STATES state) {
        Readback result;
        UINT64 bytes = 0;
        const auto desc = source->GetDesc();
        device->GetCopyableFootprints(&desc, subresource, 1, 0, &result.footprint, nullptr, nullptr, &bytes);
        const auto properties = heap(D3D12_HEAP_TYPE_READBACK);
        const auto destination = buffer(bytes);
        require(device->CreateCommittedResource(&properties, D3D12_HEAP_FLAG_NONE, &destination,
            D3D12_RESOURCE_STATE_COPY_DEST, nullptr, IID_PPV_ARGS(&result.resource)), "Allocate pipeline readback");
        D3D12_TEXTURE_COPY_LOCATION from{}, to{};
        from.pResource = source; from.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX; from.SubresourceIndex = subresource;
        to.pResource = result.resource.Get(); to.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT; to.PlacedFootprint = result.footprint;
        transition(*list.Get(), source, state, D3D12_RESOURCE_STATE_COPY_SOURCE);
        list->CopyTextureRegion(&to, 0, 0, 0, &from, nullptr);
        transition(*list.Get(), source, D3D12_RESOURCE_STATE_COPY_SOURCE, state);
        return result;
    }

    std::optional<UINT> pickEcology(int x, int y) {
        if (!ecologyPickReady || x < 0 || y < 0 || UINT(x) >= width || UINT(y) >= height) return {};
        completeFrame();
        if (!ecologyPickReadback)
            ecologyBuffer(ecologyPickReadback, D3D12_TEXTURE_DATA_PITCH_ALIGNMENT,
                          D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST);
        require(allocator->Reset(), "Reset ecology pick allocator");
        require(list->Reset(allocator.Get(), nullptr), "Reset ecology pick command list");
        D3D12_TEXTURE_COPY_LOCATION from{}, to{};
        from.pResource = triangleIds.Get();
        from.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
        to.pResource = ecologyPickReadback.Get();
        to.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
        to.PlacedFootprint.Footprint = {DXGI_FORMAT_R32_UINT, 1, 1, 1, D3D12_TEXTURE_DATA_PITCH_ALIGNMENT};
        const UINT rx = std::min(renderWidth - 1, UINT((std::uint64_t(x) * renderWidth) / std::max<UINT>(1, width)));
        const UINT ry = std::min(renderHeight - 1, UINT((std::uint64_t(y) * renderHeight) / std::max<UINT>(1, height)));
        const D3D12_BOX pixel{rx, ry, 0, rx + 1, ry + 1, 1};
        transition(*list.Get(), triangleIds.Get(), D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_COPY_SOURCE);
        list->CopyTextureRegion(&to, 0, 0, 0, &from, &pixel);
        transition(*list.Get(), triangleIds.Get(), D3D12_RESOURCE_STATE_COPY_SOURCE, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
        require(list->Close(), "Close ecology pick command list");
        checkValidation();
        ID3D12CommandList* commands[]{list.Get()};
        queue->ExecuteCommandLists(1, commands);
        submitted = true;
        wait();
        const D3D12_RANGE read{0, sizeof(UINT)}, noWrites{0, 0};
        void* data{};
        require(ecologyPickReadback->Map(0, &read, &data), "Read ecology instance under cursor");
        const auto value = *static_cast<const UINT*>(data);
        ecologyPickReadback->Unmap(0, &noWrites);
        if ((value & ecologyPixelTag) == 0 || (value & ~ecologyPixelTag) >= ecologyCount) return {};
        return value & ~ecologyPixelTag;
    }

    template<class Operation> void readRows(const Readback& source, Operation operation) {
        void* mapped = nullptr;
        require(source.resource->Map(0, nullptr, &mapped), "Map pipeline readback");
        const auto* bytes = static_cast<const std::uint8_t*>(mapped) + source.footprint.Offset;
        for (UINT y = 0; y < source.footprint.Footprint.Height; ++y)
            operation(y, bytes + SIZE_T(y) * source.footprint.Footprint.RowPitch);
        const D3D12_RANGE noWrites{0,0};
        source.resource->Unmap(0, &noWrites);
    }

    float readSceneCenterDepth() {
        completeFrame();
        require(allocator->Reset(),"Reset depth readback allocator");
        require(list->Reset(allocator.Get(),nullptr),"Reset depth readback command list");
        const auto readback=copyReadback(depth.Get(),0,D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
        require(list->Close(),"Close depth readback command list");
        checkValidation();
        inFlightCaptureReads.push_back(readback.resource);
        ID3D12CommandList* commands[]{list.Get()};
        queue->ExecuteCommandLists(1,commands);
        submitted=true;
        wait();
        float depthAtCenter{};
        const auto& footprint=readback.footprint.Footprint;
        readRows(readback,[&](UINT row,const std::uint8_t* data) {
            if (row==footprint.Height/2) std::memcpy(&depthAtCenter,data+sizeof(float)*(footprint.Width/2),sizeof(float));
        });
        if (!std::isfinite(depthAtCenter) || depthAtCenter<0 || depthAtCenter>1)
            throw std::runtime_error("Invalid GPU depth at the capture center");
        return depthAtCenter;
    }

    void inspect(const Readback& color, const Readback& sceneDepth, const Readback& normals,
                 const std::array<Readback, 4>& maps, const Readback& clouds, const Readback& temporal,
                 const Readback& rawCloudMetadata, const Readback& resolvedCloudMetadata, const Readback& velocities,
                 bool historyUsed, const ShadowCascades& csm, const std::filesystem::path& capture) {
        lastDiagnostics = {}; lastDiagnostics.debugLayer = debugLayer;
        lastDiagnostics.temporalHistoryValid = historyUsed;
        lastDiagnostics.shadowResolution = maps.front().footprint.Footprint.Width;
        readRows(color, [&](UINT, const std::uint8_t* row) {
            const auto* values = reinterpret_cast<const std::uint16_t*>(row);
            for (UINT x = 0; x < color.footprint.Footprint.Width; ++x) for (int c = 0; c < 3; ++c) {
                const double value = halfValue(values[x * 4 + c]);
                if (!std::isfinite(value) || value < 0) ++lastDiagnostics.invalidValues;
                else lastDiagnostics.maxHdrComponent = std::max(lastDiagnostics.maxHdrComponent, value);
            }
        });
        readRows(sceneDepth, [&](UINT, const std::uint8_t* row) {
            const auto* values = reinterpret_cast<const float*>(row);
            for (UINT x = 0; x < sceneDepth.footprint.Footprint.Width; ++x) {
                if (!std::isfinite(values[x]) || values[x] < 0 || values[x] > 1) ++lastDiagnostics.invalidValues;
                if (values[x] > 0) ++lastDiagnostics.geometryPixels;
            }
        });
        readRows(normals, [&](UINT, const std::uint8_t* row) {
            const auto* values = reinterpret_cast<const std::uint16_t*>(row);
            for (UINT x = 0; x < normals.footprint.Footprint.Width * 4; ++x)
                if (!std::isfinite(halfValue(values[x]))) ++lastDiagnostics.invalidValues;
        });
        for (int cascade = 0; cascade < shadowCascadeCount; ++cascade) {
            readRows(maps[cascade], [&](UINT, const std::uint8_t* row) {
                const auto* values = reinterpret_cast<const float*>(row);
                for (UINT x = 0; x < maps[cascade].footprint.Footprint.Width; ++x) {
                    if (!std::isfinite(values[x]) || values[x] < 0 || values[x] > 1) ++lastDiagnostics.invalidValues;
                    if (values[x] < 1) ++lastDiagnostics.shadowPixels[cascade];
                }
            });
        }
        if (clouds.resource) {
            const auto w = clouds.footprint.Footprint.Width, h = clouds.footprint.Footprint.Height;
            std::vector<std::uint8_t> opacity(SIZE_T(w) * h * 4);
            readRows(clouds, [&](UINT y, const std::uint8_t* row) {
                const auto* values = reinterpret_cast<const std::uint16_t*>(row);
                for (UINT x = 0; x < w; ++x) {
                    for (int c = 0; c < 4; ++c) if (!std::isfinite(halfValue(values[x * 4 + c])))
                        ++lastDiagnostics.invalidValues;
                    const double t = halfValue(values[x * 4 + 3]);
                    if (t < 0 || t > 1) ++lastDiagnostics.invalidValues;
                    const double alpha = std::clamp(1 - t, 0.0, 1.0);
                    lastDiagnostics.cloudPixels += alpha > 0.02;
                    lastDiagnostics.maxCloudOpacity = std::max(lastDiagnostics.maxCloudOpacity, alpha);
                    const auto byte = std::uint8_t(std::lround(alpha * 255));
                    const auto i = (SIZE_T(y) * w + x) * 4;
                    opacity[i] = opacity[i + 1] = opacity[i + 2] = byte; opacity[i + 3] = 255;
                }
            });
            auto path = capture; path.replace_extension(".cloud-opacity.bmp");
            writeBitmap(path, opacity.data(), w * 4, w, h);
        }
        if (temporal.resource) readRows(temporal, [&](UINT, const std::uint8_t* row) {
            const auto* values = reinterpret_cast<const std::uint16_t*>(row);
            for (UINT x = 0; x < temporal.footprint.Footprint.Width; ++x) {
                for (int c = 0; c < 4; ++c) if (!std::isfinite(halfValue(values[x * 4 + c]))) ++lastDiagnostics.invalidValues;
                lastDiagnostics.taaHistoryPixels += halfValue(values[x * 4 + 3]) > 1;
            }
        });
        if (velocities.resource) readRows(velocities, [&](UINT y, const std::uint8_t* row) {
            const auto* values = reinterpret_cast<const float*>(row);
            const UINT vw = velocities.footprint.Footprint.Width, vh = velocities.footprint.Footprint.Height;
            for (UINT x = 0; x < vw; ++x) {
                for (int c = 0; c < 4; ++c) if (!std::isfinite(values[x * 4 + c])) ++lastDiagnostics.invalidValues;
                if (values[x * 4 + 3] < 253 || values[x * 4 + 2] <= 0) continue;
                const double dx = values[x * 4] * vw - (x + 0.5), dy = values[x * 4 + 1] * vh - (y + 0.5);
                const double motion = std::hypot(dx, dy);
                lastDiagnostics.maxObjectMotionPixels = std::max(lastDiagnostics.maxObjectMotionPixels, motion);
                lastDiagnostics.movingObjectPixels += motion > 2;
            }
        });
        if (rawCloudMetadata.resource) readRows(rawCloudMetadata, [&](UINT, const std::uint8_t* row) {
            const auto* values = reinterpret_cast<const float*>(row);
            for (UINT x = 0; x < rawCloudMetadata.footprint.Footprint.Width; ++x) {
                for (int c = 0; c < 4; ++c) if (!std::isfinite(values[x * 4 + c])) ++lastDiagnostics.invalidValues;
                lastDiagnostics.cloudTracedPixels += values[x * 4 + 2] > 0;
                lastDiagnostics.cloudSkippedPixels += values[x * 4 + 2] < 0;
                lastDiagnostics.cloudRaySteps += std::uint64_t(std::max(0.0f, values[x * 4 + 3]));
            }
        });
        if (resolvedCloudMetadata.resource) readRows(resolvedCloudMetadata, [&](UINT, const std::uint8_t* row) {
            const auto* values = reinterpret_cast<const float*>(row);
            for (UINT x = 0; x < resolvedCloudMetadata.footprint.Footprint.Width; ++x) {
                for (int c = 0; c < 4; ++c) if (!std::isfinite(values[x * 4 + c])) ++lastDiagnostics.invalidValues;
                lastDiagnostics.cloudFallbackPixels += values[x * 4 + 3] > 0;
                lastDiagnostics.cloudRaySteps += std::uint64_t(std::max(0.0f, values[x * 4 + 3]));
            }
        });
        if (capture.filename().wstring().find(L"taa-") == 0) {
            auto path = capture; path.replace_extension(".linear.bin");
            std::ofstream linear(path, std::ios::binary);
            const UINT minW = std::min(color.footprint.Footprint.Width, temporal.resource ? temporal.footprint.Footprint.Width : width);
            const UINT minH = std::min(color.footprint.Footprint.Height, temporal.resource ? temporal.footprint.Footprint.Height : height);
            const UINT w = std::min<UINT>(256, minW), h = std::min<UINT>(256, minH);
            const UINT header[]{w, h};
            linear.write(reinterpret_cast<const char*>(header), sizeof(header));
            for (const auto* source : {&color, temporal.resource ? &temporal : &color}) {
                const UINT sx = (source->footprint.Footprint.Width - w) / 2;
                const UINT sy = (source->footprint.Footprint.Height - h) / 2;
                readRows(*source, [&](UINT row, const std::uint8_t* data) {
                    if (row >= sy && row < sy + h) linear.write(reinterpret_cast<const char*>(data + sx * 8), w * 8);
                });
            }
        }
        auto path = capture; path.replace_extension(".pipeline.txt");
        std::ofstream report(path);
        const auto memory = ownerMemoryInfo();
        report << "gbuffer_geometry_pixels=" << lastDiagnostics.geometryPixels
               << "\nrender_width=" << renderWidth << "\nrender_height=" << renderHeight
               << "\ndisplay_width=" << width << "\ndisplay_height=" << height
#if VOXEL_PROFILING
               << "\ngpu_frame_ms=" << lastMaterialTiming.totalMs
               << "\ngpu_upload_ms=" << lastMaterialTiming.uploadMs
               << "\ngpu_csm_ms=" << lastMaterialTiming.shadowMs
               << "\ngpu_geometry_ms=" << lastMaterialTiming.geometryMs
               << "\ngpu_terrain_ms=" << lastMaterialTiming.terrainMs
               << "\ngpu_ecology_ms=" << lastMaterialTiming.ecologyMs
               << "\ngpu_atlas_ms=" << lastMaterialTiming.atlasMs
               << "\ngpu_material_ms=" << lastMaterialTiming.materialMs
               << "\ngpu_clouds_ms=" << lastMaterialTiming.cloudsMs
               << "\ngpu_deferred_ms=" << lastMaterialTiming.deferredMs
               << "\ngpu_post_ms=" << lastMaterialTiming.postMs
               << "\ngpu_direct_queue_ms=" << lastMaterialTiming.directQueueMs
               << "\ngpu_compute_queue_ms=" << lastMaterialTiming.computeQueueMs
               << "\ngpu_copy_queue_ms=" << lastMaterialTiming.copyQueueMs
               << "\ngpu_lighting_ms=" << lastMaterialTiming.lightingMs
               << "\nvsync_enabled=" << lastMaterialTiming.vsyncEnabled
               << "\ntearing_enabled=" << lastMaterialTiming.tearingEnabled
#endif
               << "\ngpu_memory_available=" << memory.available
               << "\ngpu_memory_usage_bytes=" << memory.usage
               << "\ngpu_memory_budget_bytes=" << memory.budget
               << "\ngpu_memory_shared=" << memory.shared
               << "\nhdr_max_component=" << lastDiagnostics.maxHdrComponent
               << "\ninvalid_gpu_values=" << lastDiagnostics.invalidValues
               << "\nshadow_resolution=" << lastDiagnostics.shadowResolution
               << "\nd3d12_debug_layer=" << debugLayer
               << "\ncloud_pixels=" << lastDiagnostics.cloudPixels
               << "\ncloud_max_opacity=" << lastDiagnostics.maxCloudOpacity
               << "\ntaa_history_valid=" << historyUsed << "\ntaa_history_pixels=" << lastDiagnostics.taaHistoryPixels
               << "\ncloud_traced_pixels=" << lastDiagnostics.cloudTracedPixels
               << "\ncloud_skipped_pixels=" << lastDiagnostics.cloudSkippedPixels
               << "\ncloud_fallback_pixels=" << lastDiagnostics.cloudFallbackPixels
               << "\ncloud_primary_steps=" << lastDiagnostics.cloudRaySteps
               << "\nmoving_object_pixels=" << lastDiagnostics.movingObjectPixels
               << "\nmax_object_motion_pixels=" << lastDiagnostics.maxObjectMotionPixels << '\n';
        for (int i = 0; i < shadowCascadeCount; ++i) {
            report << "cascade_" << i << "_depth_pixels=" << lastDiagnostics.shadowPixels[i]
                   << "\ncascade_" << i << "_far_m=" << csm.cascades[i].farDistance
                   << "\ncascade_" << i << "_texel_m=" << csm.cascades[i].texelSize << '\n';
        }
        if (lastDiagnostics.invalidValues) throw std::runtime_error("Pipeline validation found invalid GPU values");
    }

#if VOXEL_PROFILING
    void enableCloudGpuTiming() {
        D3D12_QUERY_HEAP_DESC queries{};
        queries.Type = D3D12_QUERY_HEAP_TYPE_TIMESTAMP; queries.Count = 4;
        require(device->CreateQueryHeap(&queries, IID_PPV_ARGS(&cloudTimestamps)), "Create cloud timestamp queries");
        const auto properties = heap(D3D12_HEAP_TYPE_READBACK);
        const auto desc = buffer(queries.Count * sizeof(UINT64));
        require(device->CreateCommittedResource(&properties, D3D12_HEAP_FLAG_NONE, &desc,
            D3D12_RESOURCE_STATE_COPY_DEST, nullptr, IID_PPV_ARGS(&cloudTimestampReadback)), "Create cloud timestamp readback");
        require(queue->GetTimestampFrequency(&timestampFrequency), "Get direct-queue timestamp frequency");
    }
#endif

    struct PendingFrame {
#if VOXEL_PROFILING
        perf::Frame* capture;
        double presentMs;
        bool copiedTerrain, copiedSkinned, vsyncEnabled, tearingEnabled, atlasEnabled, cloudTiming, cloudAccumulation;
        bool copyQueueUsed, computeQueueUsed;
        unsigned stormCacheUpdates;
#else
        bool copiedTerrain, copiedSkinned;
#endif
    };

    void completeFrame() {
        if (!pendingFrame) return;
#if VOXEL_PROFILING
        const auto waitStart = Clock::now();
#endif
        wait();
        const PendingFrame frame = *pendingFrame;
        pendingFrame.reset();
#if VOXEL_PROFILING
        lastMaterialTiming.presentMs = frame.presentMs;
        lastMaterialTiming.fenceWaitMs = milliseconds(waitStart);
        lastMaterialTiming.vsyncEnabled=frame.vsyncEnabled;
        lastMaterialTiming.tearingEnabled=frame.tearingEnabled;
#endif
        if (frame.copiedTerrain) {
            // The fence has completed every copy. Keep the draw buffer, release
            // the upload heap instead of retaining a second copy of all terrain.
            const auto releaseUploads = [](auto& pages) {
                for (auto& [key, page] : pages) {
                    page.staging.resource.Reset();
                    page.staging.capacity = 0;
                }
            };
            releaseUploads(terrainPages);
            releaseUploads(stagedTerrainPages);
            releaseUploads(modelPages);
        }
        if (frame.copiedSkinned) {
            for (auto& speciesLods : skinnedLods) {
                for (auto& lod : speciesLods) {
                    if (lod.dirty) continue;
                    lod.staging.Reset();
                    lod.stagingBytes = 0;
                }
            }
        }
#if VOXEL_PROFILING
        lastCloudTiming = {};
        if (frame.atlasEnabled) {
            void* data=nullptr;const D3D12_RANGE read{0,256},noWrites{0,0};
            require(atlasReadback->Map(0,&read,&data),"Read atlas statistics");const auto* words=static_cast<const UINT*>(data);
            lastMaterialTiming.charts=words[1];float scale;std::memcpy(&scale,words+5,sizeof(scale));
            lastMaterialTiming.atlasScale=scale;lastMaterialTiming.graphErrors=words[2];lastMaterialTiming.packFailures=words[3];
            lastMaterialTiming.packingFeatures=words[9];atlasReadback->Unmap(0,&noWrites);
        }else{lastMaterialTiming.charts=lastMaterialTiming.graphErrors=lastMaterialTiming.packFailures=lastMaterialTiming.packingFeatures=0;lastMaterialTiming.atlasScale=1;}
        lastMaterialTiming.atlasBytes=atlasCapacity+UINT64(atlasResolution)*atlasResolution*20;
        lastMaterialTiming.materialBytes=terrainMaterialBytes+surfaceEditCapacity;
        {
            void* data=nullptr;const D3D12_RANGE read{0,maxTimingQueries*sizeof(UINT64)},noWrites{0,0};
            require(materialTimestampReadback->Map(0,&read,&data),"Read material timestamps");
            const auto* ticks=static_cast<const UINT64*>(data);const double ms=1000.0/double(timestampFrequency);
            if (frame.capture) readPerf(*frame.capture,ticks);
            lastMaterialTiming.geometryMs=(ticks[1]-ticks[0])*ms;lastMaterialTiming.atlasMs=(ticks[2]-ticks[1])*ms;
            lastMaterialTiming.materialMs=(ticks[3]-ticks[2])*ms;lastMaterialTiming.lightingMs=(ticks[4]-ticks[3])*ms;
            lastMaterialTiming.frameMs=(ticks[5]-ticks[0])*ms;
            lastMaterialTiming.directQueueMs=(ticks[7]-ticks[6])*ms;
            lastMaterialTiming.computeQueueMs=0;
            lastMaterialTiming.copyQueueMs=0;
            lastMaterialTiming.copyQueueTimingSupported=copyQueueTimingSupported;
            if (frame.computeQueueUsed && computeTimestampFrequency>0) {
                void* cData=nullptr;const D3D12_RANGE cRead{0,2*sizeof(UINT64)};
                require(computeTimestampReadback->Map(0,&cRead,&cData),"Read compute timestamps");
                const auto* cTicks=static_cast<const UINT64*>(cData);
                if (frame.capture) frame.capture->queue[perf::Compute].ticks={cTicks[0],cTicks[1]};
                if (cTicks[1]>=cTicks[0]) lastMaterialTiming.computeQueueMs=(cTicks[1]-cTicks[0])*(1000.0/double(computeTimestampFrequency));
                computeTimestampReadback->Unmap(0,&noWrites);
            }
            if (frame.copyQueueUsed && copyTimestamps && copyTimestampFrequency>0) {
                void* kData=nullptr;const D3D12_RANGE kRead{0,2*sizeof(UINT64)};
                require(copyTimestampReadback->Map(0,&kRead,&kData),"Read copy timestamps");
                const auto* kTicks=static_cast<const UINT64*>(kData);
                if (frame.capture) frame.capture->queue[perf::Copy].ticks={kTicks[0],kTicks[1]};
                if (kTicks[1]>=kTicks[0]) lastMaterialTiming.copyQueueMs=(kTicks[1]-kTicks[0])*(1000.0/double(copyTimestampFrequency));
                copyTimestampReadback->Unmap(0,&noWrites);
            }
            lastMaterialTiming.uploadMs=(ticks[8]-ticks[6])*ms+lastMaterialTiming.copyQueueMs+lastMaterialTiming.computeQueueMs;
            lastMaterialTiming.totalMs=lastMaterialTiming.directQueueMs+lastMaterialTiming.copyQueueMs+lastMaterialTiming.computeQueueMs;
            lastMaterialTiming.shadowMs=(ticks[0]-ticks[8])*ms;
            lastMaterialTiming.terrainMs=(ticks[9]-ticks[0])*ms;
            lastMaterialTiming.ecologyMs=(ticks[1]-ticks[9])*ms;
            lastMaterialTiming.cloudsMs=(ticks[10]-ticks[3])*ms;
            lastMaterialTiming.deferredMs=(ticks[4]-ticks[10])*ms;
            lastMaterialTiming.postMs=(ticks[7]-ticks[4])*ms;
            materialTimestampReadback->Unmap(0,&noWrites);
        }
        if (frame.cloudTiming) {
            const D3D12_RANGE read{0, 4 * sizeof(UINT64)}, noWrites{0, 0};
            void* timestampData{};
            require(cloudTimestampReadback->Map(0, &read, &timestampData), "Read cloud GPU timestamps");
            const auto* ticks = static_cast<const UINT64*>(timestampData);
            const double toMilliseconds = 1000.0 / double(timestampFrequency);
            lastCloudTiming.integrationMs = double(ticks[1] - ticks[0]) * toMilliseconds;
            if (frame.cloudAccumulation) lastCloudTiming.reconstructionMs = double(ticks[2] - ticks[1]) * toMilliseconds;
            lastCloudTiming.stormCacheUpdates=frame.stormCacheUpdates;
            if (frame.stormCacheUpdates) lastCloudTiming.stormCacheMs=double(ticks[3]-ticks[0])*toMilliseconds;
            cloudTimestampReadback->Unmap(0, &noWrites);
        }
#endif
    }

    void draw(const Camera& camera, const std::vector<Vertex>& vertices, const std::filesystem::path& capture, bool inspectPipeline) {
        // One submitted frame may overlap the next CPU simulation. Finish it
        // before reusing the allocator, upload buffers, descriptors or queries.
#if VOXEL_PROFILING
        const auto completeStart = Clock::now();
#endif
        completeFrame();
#if VOXEL_PROFILING
        const double completeMs = milliseconds(completeStart);
        const auto afterCompleteStart = Clock::now();
#endif
        PERF_STAMP(cpu[perf::Record].start);
        const double fadeProgress=retiringTerrain.empty()?1:milliseconds(terrainFadeStart)/terrainTransitionMs;
        if (fadeProgress>=1) retiringTerrain.clear();
        const unsigned weight=retiringTerrain.empty()?0:unsigned(std::clamp(fadeProgress*65535,1.0,65534.0));
        RECT rect{}; GetClientRect(window, &rect);
        if (!captureResolution && (rect.right <= 0 || rect.bottom <= 0)) return;
        const auto size=captureResolution.value_or(std::array<UINT,2>{UINT(rect.right),UINT(rect.bottom)});
        const auto& settings = camera.settings;
        const bool windowResized = width != size[0] || height != size[1];
        if (windowResized) {
            for (auto& resource : back) resource.Reset();
            width=size[0]; height=size[1];
            require(swap->ResizeBuffers(buffers, width, height, pixelFormat, swapFlags), "Resize swap chain");
        }
        const auto desiredRender = desiredRenderSize(settings);
        if (windowResized || renderWidth != desiredRender[0] || renderHeight != desiredRender[1]) {
            renderWidth = desiredRender[0]; renderHeight = desiredRender[1];
            createTargets();
        }
        if (infoQueue) infoQueue->ClearStoredMessages();
        const bool countFragments=settings.renderDebug==RenderDebug::Overdraw;
        if (countFragments && !fragmentCounts) {
            D3D12_CLEAR_VALUE clear{};
            clear.Format=overdrawFormat;
            texture(fragmentCounts,renderWidth,renderHeight,1,overdrawFormat,D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET,clear);
            device->CreateRenderTargetView(fragmentCounts.Get(),nullptr,target(overdrawRtv));
            textureView(fragmentCounts.Get(),overdrawFormat,overdrawSrv);
        }
        const CloudWeatherKey weatherKey{camera.terrain,camera.cloudWeatherSeed};
        if (settings.cloudsEnabled && settings.cloudSeaStrength>0) updateCloudWeather(weatherKey);
        const auto air = atmosphereDimensions(settings);
        setShadowResolution(settings.shadowResolution);
        const Vec planetEye = camera.eye - camera.planetCenter;
        if (previousCamera) {
            const auto& previous = *previousCamera;
            if (!sameHistorySettings(settings, previous.settings) || camera.terrain != previous.terrain ||
                camera.terrainSeed != previous.terrainSeed || camera.lodTint != previous.lodTint || camera.wireframe != previous.wireframe ||
                camera.timeSeconds < previous.timeSeconds || camera.timeSeconds - previous.timeSeconds > 0.25 ||
                std::abs(camera.farPlane - previous.farPlane) > previous.farPlane * 0.01 ||
                temporalCameraCut(planetEye, previous.eye - previous.planetCenter, camera.forward, previous.forward,
                                  camera.up, previous.up, settings)) resetHistory();
        }
        const bool validHistory = settings.taaEnabled && historyValid && previousCamera.has_value();
        const bool cloudAccumulation = settings.taaEnabled && settings.cloudsEnabled && settings.cloudTemporalEnabled;
        const UINT historyWrite = temporalFrame & 1u, historyRead = 1 - historyWrite;
        historyViews(historyRead, historyWrite, settings.taaEnabled, cloudAccumulation);
#if VOXEL_PROFILING
        const auto uploadObjStart = Clock::now();
#endif
        PERF_STAMP(cpu[perf::Upload].start);
        uploadPreviousObjects(vertices, camera);
        upload(objects, vertices);
        flushSkinnedInstances();
#if VOXEL_PROFILING
        PERF_STAMP(cpu[perf::Upload].end);
        const double uploadObjMs = milliseconds(uploadObjStart);
#endif
        prepareSurfaceEdits(camera);
        FrameConstants frame{};
        frame.debugLighting[0]=float(settings.renderDebug);
        frame.debugLighting[1]=settings.skyLightEnabled?float(camera.skyLightWeight):0.0f;
        if (weatherInstalled==weatherKey)
            frame.cloudWeather[0]=float(settings.cloudSeaStrength*cloudWeatherVisibility());
        if (camera.selectedEcologyIndex && *camera.selectedEcologyIndex < ecologyCount)
            frame.ecologySelection[0] = ecologyPixelTag | *camera.selectedEcologyIndex;
        if (camera.ecologyPreviewLod && *camera.ecologyPreviewLod < ecologyTiers)
            frame.ecologySelection[1]=1+*camera.ecologyPreviewLod;
        frame.ecologySelection[2]=settings.ecologyDeformationCache;
        const bool drawPlants = camera.terrain == TerrainPreset::Ecology && ecologyCount != 0;
        if (camera.terrain == TerrainPreset::Ecology) {
            frame.ecology[0] = ecologyTime();
            frame.ecology[1] = ecologyFadeSeconds;
            frame.ecology[2] = float(ecologyCount);
            frame.ecology[3] = float(plantKinds);
            frame.wind[0] = camera.foliageTime.value_or(frame.ecology[0]);
            frame.wind[1] = validHistory ? lastEcologyTime : frame.wind[0];
            frame.wind[2] = settings.ecologyWind ? 1.0f : 0.0f;
            constexpr double tau = 6.283185307179586;
            // Match the world-space frequency vectors in ecology_meadow.hlsli.
            frame.meadowPhase[0] = float(std::remainder(dot(planetEye, {.1482,.0437,.1064}), tau));
            frame.meadowPhase[1] = float(std::remainder(dot(planetEye, {-.04002,.0552,.0138}), tau));
            const Vec community=meadowCommunityCoordinates(planetEye);
            for (int i=0;i<3;++i) {
                frame.meadowCommunityCell[i]=std::int32_t(std::floor(community[i]));
                frame.meadowCommunityOrigin[i]=float(community[i]-frame.meadowCommunityCell[i]);
            }
            frame.meadowSeed=camera.meadowSeed;
            frame.wind[3] = settings.ecologyContactShadows ? 1.0f : 0.0f;
            if (camera.alpineRegion) {
                const auto& region=*camera.alpineRegion;
                const Vec localEye=planetEye-region.up*planetRadius;
                const Vec axes[]{region.across/region.span,region.along/region.span,region.up};
                for (int row=0;row<3;++row) {
                    for (int col=0;col<3;++col) frame.alpineRows[row][col]=float(axes[row][col]);
                    frame.alpineRows[row][3]=float(dot(localEye,axes[row]));
                }
                const double range=length(unit(planetEye)-region.up)*planetRadius;
                frame.alpineFog[3]=float(std::clamp((region.span*73000-range)/(13500*region.span),0.0,1.0));
                frame.alpineFog[0]=settings.ecologyValleyFog ? frame.alpineFog[3] : 0.0f;
                frame.alpineFog[1]=float(region.phase);
                frame.alpineFog[2]=float(camera.timeSeconds);
                frame.alpineProfile[0]=float(region.span*region.span);
                frame.alpineProfile[1]=float(region.floor);
                frame.alpineProfile[2]=float(region.bend);
            }
        }
        const Vec sun = unit(camera.sunDirection);
        const auto ex = splitDouble(camera.eye.x), ey = splitDouble(camera.eye.y), ez = splitDouble(camera.eye.z);
        const auto px = splitDouble(planetEye.x), py = splitDouble(planetEye.y), pz = splitDouble(planetEye.z);
        const float xScale = float(Camera::projectionScale * double(height) / width), yScale = float(Camera::projectionScale);
        auto jitter = temporalJitter(temporalFrame, settings);
        if (settings.renderDebug!=RenderDebug::Off && settings.renderDebug!=RenderDebug::CloudSteps) jitter={};
        const std::array<float, 2> jitterNdc{float(2 * jitter[0] / renderWidth), float(-2 * jitter[1] / renderHeight)};
        const float constants[] = {
            ex.hi,ey.hi,ez.hi,0,ex.lo,ey.lo,ez.lo,0,
            float(camera.right.x),float(camera.right.y),float(camera.right.z),settings.atmosphereEnabled ? 1.0f : 0.0f,
            float(camera.up.x),float(camera.up.y),float(camera.up.z),0,
            float(camera.forward.x),float(camera.forward.y),float(camera.forward.z),0,
            xScale,yScale,float(camera.nearPlane),float(camera.farPlane),
            float(sun.x),float(sun.y),float(sun.z),camera.lodTint ? 1.0f : 0.0f,
            px.hi,py.hi,pz.hi,0,px.lo,py.lo,pz.lo,0,
            float(planetRadius),float(planetRadius + air.thickness),
            float(air.rayleighScale),float(air.mieScale)
        };
        std::copy(std::begin(constants), std::end(constants), frame.camera);
        auto csm = buildShadowCascades(planetEye, camera.right, camera.up, camera.forward,
            camera.nearPlane, camera.farPlane, double(width) / height, sun, settings);
        const bool shadowEnabled = settings.shadowsEnabled && csm.enabled;
        const bool forceAllCascades = !capture.empty() || inspectPipeline || !shadowEnabled ||
            weight != 0 || terrainCopiesPending;
        if (forceAllCascades && !shadowEnabled) {
            for (auto& entry : shadowCache) entry.valid = false;
        }
        std::array<bool, shadowCascadeCount> renderCascade{true, true, true, true};
#if VOXEL_PROFILING
        const perf::Word forceReasons=
            (!capture.empty() || inspectPipeline ? perf::Word(perf::CsmInspection) : 0) |
            (weight ? perf::Word(perf::CsmTerrainBlend) : 0) |
            (terrainCopiesPending ? perf::Word(perf::CsmTerrainUpload) : 0);
#endif
        for (int i = 0; i < shadowCascadeCount; ++i) {
#if VOXEL_PROFILING
            if (trace) {
                trace->csm.cascades[i].reasons=!shadowEnabled ? perf::Word(perf::CsmDisabled) :
                    i<2 ? perf::Word(perf::CsmNear) :
                    forceReasons | (!shadowCache[i].valid ? perf::Word(perf::CsmCold) : 0);
            }
#endif
            if (!forceAllCascades && i >= 2 && shadowCache[i].valid) {
                const auto& cached = shadowCache[i];
                const double moved = length(planetEye - cached.planetEye);
                const double forwardDot = dot(camera.forward, cached.forward);
                const double sunDot = dot(sun, cached.sun);
                const bool withinBounds = sunDot >= 0.999999 &&
                    moved < 0.08 * cached.cascade.farDistance && forwardDot > 0.96;
                const bool nearlyStatic = withinBounds &&
                    moved < 0.02 * cached.cascade.farDistance && forwardDot > 0.995;
                const bool staggeredSkip = withinBounds && ((temporalFrame & 1u) != unsigned(i & 1));
#if VOXEL_PROFILING
                if (trace) {
                    auto& reasons=trace->csm.cascades[i].reasons;
                    if (withinBounds)
                        reasons=nearlyStatic ? perf::CsmStaticReuse : staggeredSkip ? perf::CsmStaggeredReuse : perf::CsmScheduled;
                    else {
                        if (sunDot<0.999999) reasons|=perf::CsmSunMove;
                        if (moved>=0.08*cached.cascade.farDistance) reasons|=perf::CsmCameraMove;
                        if (forwardDot<=0.96) reasons|=perf::CsmCameraTurn;
                    }
                }
#endif
                if (nearlyStatic || staggeredSkip) {
                    renderCascade[i] = false;
                    csm.cascades[i] = cached.cascade;
                    const Vec delta = planetEye - cached.planetEye;
                    for (int row = 0; row < 3; ++row) {
                        const auto& r = cached.cascade.rows[row];
                        csm.cascades[i].rows[row][3] = r[3] + r[0] * delta.x + r[1] * delta.y + r[2] * delta.z;
                    }
                }
            }
            for (int row = 0; row < 3; ++row) for (int c = 0; c < 4; ++c)
                frame.shadowRows[i][row][c] = float(csm.cascades[i].rows[row][c]);
            frame.splits[i] = float(csm.cascades[i].farDistance);
            frame.texels[i] = float(csm.cascades[i].texelSize);
            frame.biases[i] = float(csm.cascades[i].depthBias);
            if (shadowEnabled && renderCascade[i]) {
                shadowCache[i] = {csm.cascades[i], planetEye, camera.forward, sun, true};
            }
        }
        frame.shadow[0] = shadowEnabled ? 1.0f : 0.0f;
        frame.shadow[1] = 1.0f / shadowResolution;
        frame.shadow[2] = float(settings.shadowNormalBias);
        if (drawPlants) prepareEcologyShadow(camera, sun, frame);
        frame.render[0] = float(renderWidth); frame.render[1] = float(renderHeight);
        frame.render[2] = float(std::exp2(settings.exposureEV));
        frame.render[3] = float(settings.toneMapping);
        const double renderScale = double(renderWidth) / std::max<UINT>(1, width);
        const double autoMipBias = (settings.taaEnabled && settings.tsrEnabled && renderScale < 0.999)
            ? std::log2(renderScale) * settings.tsrMipBias : 0.0;
        frame.tsrDisplay[0] = float(width);
        frame.tsrDisplay[1] = float(height);
        frame.tsrDisplay[2] = (settings.taaEnabled && settings.tsrEnabled) ? 1.0f : 0.0f;
        frame.tsrDisplay[3] = float(settings.tsrHistorySharpness);
        frame.tsrParams[0] = float(settings.tsrAntiFlicker);
        frame.tsrParams[1] = float(settings.tsrFoliageStability);
        frame.tsrParams[2] = float(settings.tsrRcasStrength);
        frame.tsrParams[3] = float(renderScale);
        uploadGrassInteractors(camera, frame);
        const bool drawSnow=!camera.lodTint && prepareSnowField(camera);
        if (snowPowderPipeline && !camera.lodTint && !camera.wireframe && settings.renderDebug==RenderDebug::Off)
            uploadSnowPowder(camera);
        else snowPowderMesh.count=0;
        snowFrameVertices=0;
        frame.scattering[0] = float(settings.rayleighStrength);
        frame.scattering[1] = float(settings.mieStrength);
        frame.scattering[2] = float(settings.mieAnisotropy);
        frame.terrain[0] = float(camera.terrain);
        frame.terrain[1] = float(camera.terrainSeed);
        frame.terrain[2] = float(elevationRange(camera.terrain).lower);
        frame.terrain[3] = float(length(planetEye)-planetRadius);
        frame.materialMode[0]=float(settings.terrainMaterial);frame.materialMode[1]=float(settings.materialAtlas);
        frame.materialMode[2]=float(settings.materialVariance);frame.materialMode[3]=float(settings.materialShadingRate);
        frame.materialDetail[0]=float(settings.materialPeriodM);frame.materialDetail[1]=float(settings.materialNormalStrength);
        frame.materialDetail[2]=float(settings.materialContrast);frame.materialDetail[3]=float(settings.materialLodBias + autoMipBias);
        frame.materialAtlas[0]=frame.materialAtlas[1]=float(settings.materialAtlasResolution);
        frame.surfaceMode[0]=settings.surfaceEnabled?(settings.surfaceLayers?1.0f:0.0f):-1.0f;frame.surfaceMode[1]=settings.surfaceHeightBlend?1.0f:0.0f;
        frame.surfaceMode[2]=float(settings.surfaceDetiling);frame.surfaceMode[3]=float(settings.surfaceLayerLimit);
        frame.surfaceParams[0]=float(settings.surfaceHeightWidth);frame.surfaceParams[1]=float(settings.surfaceMacroStrength);
        frame.surfaceParams[2]=float(settings.surfaceMacroScale);frame.surfaceParams[3]=settings.surfaceDistanceLod?1.0f:0.0f;
        frame.surfaceLod[0]=float(settings.surfaceLodStart);frame.surfaceLod[1]=float(settings.surfaceLodEnd);
        frame.surfaceLod[2]=settings.surfaceMacro?1.0f:0.0f;frame.surfaceLod[3]=float(surfaceEdits.size());
        const auto coordinates=surfaceCoordinates(planetEye,settings.materialPeriodM,settings.surfaceMacroScale);
        std::memcpy(frame.tilePhase,coordinates.tilePhase,sizeof(frame.tilePhase));
        std::memcpy(frame.tileCell,coordinates.tileCell,sizeof(frame.tileCell));
        std::memcpy(frame.macroPhase,coordinates.macroPhase,sizeof(frame.macroPhase));
        std::memcpy(frame.macroCell,coordinates.macroCell,sizeof(frame.macroCell));
        std::memcpy(frame.materialOrigin,coordinates.detailOrigin,sizeof(frame.materialOrigin));
        std::memcpy(frame.detailCell,coordinates.detailCell,sizeof(frame.detailCell));
        frame.cloudLayer[0] = float(planetRadius + 1000 * settings.cloudBaseKm);
        frame.cloudLayer[1] = float(planetRadius + 1000 * (settings.cloudBaseKm + settings.cloudThicknessKm));
        frame.cloudLayer[2] = float(settings.cloudCoverage);
        frame.cloudLayer[3] = float(settings.cloudDensity * 0.00035);
        frame.cloudShape[0] = float(settings.cloudWeatherKm * 1000);
        frame.cloudShape[1] = float(settings.cloudFormationKm * 1000);
        frame.cloudShape[2] = float(settings.cloudDetailStrength);
        frame.cloudShape[3] = float(settings.cloudSelfShadowStrength);
        frame.cloudRender[0] = settings.cloudsEnabled ? 1.0f : 0.0f;
        frame.cloudRender[1] = float(settings.cloudSteps);
        frame.cloudRender[2] = float((renderWidth + 1) / 2); frame.cloudRender[3] = float((renderHeight + 1) / 2);
        unsigned stormCacheDirty=0;
        unsigned stormCacheUpdates=0;
        if (settings.cloudsEnabled && settings.cloudStormStrength>0 && settings.cloudDensity>0 &&
            settings.cloudCoverage>0 && length(planetEye)<planetRadius+185000) {
            if (!stormSeed || *stormSeed!=camera.terrainSeed) {
                stormSites=makeCloudStormSites(camera.terrainSeed);
                stormSeed=camera.terrainSeed;
                stormCacheKeys={};
            }
            constexpr Vec windAxis{0,.6,.8};
            const double angle=std::remainder(camera.timeSeconds*settings.cloudWindSpeed/planetRadius,6.283185307179586);
            const double sine=std::sin(angle), cosine=std::cos(angle);
            const auto rotate=[&](Vec direction,double sign) {
                return direction*cosine+cross(windAxis,direction)*(sine*sign)+windAxis*(dot(windAxis,direction)*(1-cosine));
            };
            const Vec query=rotate(unit(planetEye),-1);
            std::array<std::pair<double,std::size_t>,stormLightSlots> closest;
            closest.fill({.5*171000.0*171000.0/(planetRadius*planetRadius),0});
            std::size_t selected=0;
            for (std::size_t i=0;i<stormSites.size();++i) {
                if (!settings.tallCloudsEnabled && stormSites[i].form==CloudStormForm::DeepConvection) continue;
                const double gap=1-dot(query,stormSites[i].up);
                if (gap>=closest.back().first) continue;
                if (stormSites[i].companion && gap>=.5*92000.0*92000.0/(planetRadius*planetRadius)) continue;
                closest.back()={gap,i};
                std::sort(closest.begin(),closest.end());
                selected=std::min(selected+1,closest.size());
            }
            for (std::size_t i=0;i<selected;++i) {
                const auto& site=stormSites[closest[i].second];
                const Vec up=rotate(site.up,1);
                const double cloudBase=settings.cloudBaseKm*1000;
                const Vec base=up*(planetRadius+cloudBase+390)-planetEye;
                const double cloudRise=site.height();
                const double travel=length(base+up*(cloudRise*.5));
                const double fade=site.companion?std::clamp((92000-travel)/37000,0.0,1.0):
                                                 std::clamp((171000-travel)/45000,0.0,1.0);
                const float strength=float(fade*fade*(3-2*fade)*site.strength*settings.cloudStormStrength*
                                           std::min(1.0,2.7*settings.cloudCoverage));
                if (strength<.001f) continue;
                for (int axis=0;axis<3;++axis) {
                    frame.stormCenter[i][axis]=float(base[axis]);
                    frame.stormAxis[i][axis]=float(up[axis]);
                }
                frame.stormCenter[i][3]=float(site.radius);
                frame.stormAxis[i][3]=float(cloudRise);
                frame.stormState[i][0]=strength;
                frame.stormState[i][1]=float(site.phase);
                frame.stormState[i][2]=float(unsigned(site.form));
                if (settings.cloudSelfShadowStrength>0 && dot(up,sun)>-.09) {
                    constexpr Vec wind{.62,.31,.72};
                    const Vec east=unit(wind-up*dot(up,wind)+cross(up,{0,0,.08}));
                    const Vec localSun{dot(sun,east),dot(sun,cross(up,east)),dot(sun,up)};
                    auto& cache=stormCacheKeys[i];
                    if (cache.site!=closest[i].second || dot(cache.sun,localSun)<.99994) {
                        stormCacheDirty|=1u<<i;
                        ++stormCacheUpdates;
                        cache={closest[i].second,localSun};
                    }
                }
            }
        }
        const Camera& previous = previousCamera ? *previousCamera : camera;
        const auto inverseWind = [&](double seconds, float* rotation) {
            const double angle = std::remainder(-seconds * settings.cloudWindSpeed / planetRadius, 6.283185307179586);
            const double sineHalfAngle = std::sin(angle * 0.5);
            rotation[0] = float(std::sin(angle));
            rotation[1] = float(2 * sineHalfAngle * sineHalfAngle);
        };
        inverseWind(camera.timeSeconds, frame.cloudWind);
        inverseWind(camera.timeSeconds - previous.timeSeconds, frame.windDelta);
        const Vec eyeDelta = planetEye - (previous.eye - previous.planetCenter);
        for (int i = 0; i < 3; ++i) {
            frame.previousRight[i] = float(previous.right[i]); frame.previousUp[i] = float(previous.up[i]);
            frame.previousForward[i] = float(previous.forward[i]);
            const auto delta = splitDouble(eyeDelta[i]); frame.eyeDeltaHi[i] = delta.hi; frame.eyeDeltaLo[i] = delta.lo;
        }
        frame.previousRight[3] = previousCamera ? previousProjection[0] : xScale;
        frame.previousUp[3] = previousCamera ? previousProjection[1] : yScale;
        frame.previousForward[3] = float(previous.nearPlane);
        frame.jitter[0] = jitterNdc[0]; frame.jitter[1] = jitterNdc[1];
        frame.jitter[2] = previousJitter[0]; frame.jitter[3] = previousJitter[1];
        frame.taa[0] = settings.taaEnabled ? 1.0f : 0.0f; frame.taa[1] = validHistory ? 1.0f : 0.0f;
        frame.taa[2] = float(settings.taaHistoryWeight); frame.taa[3] = float(settings.taaVarianceGamma);
        frame.taaFilter[0] = float(settings.taaMotionResponse); frame.taaFilter[1] = float(settings.taaDepthThreshold);
        frame.taaFilter[2] = float(settings.taaSharpen); frame.taaFilter[3] = float(temporalFrame % 1024);
        frame.cloudTemporal[0] = cloudAccumulation ? 1.0f : 0.0f;
        frame.cloudTemporal[1] = validHistory && cloudAccumulation ? 1.0f : 0.0f;
        frame.cloudTemporal[2] = float(settings.cloudHistoryWeight); frame.cloudTemporal[3] = float(settings.cloudSampling);
        frame.cloudTemporalFilter[0] = float(settings.cloudDepthThreshold);
        frame.cloudTemporalFilter[1] = cloudAccumulation ? float(settings.cloudRayJitter) : 0.0f;
        frame.cloudTemporalFilter[2] = settings.cloudShortRaySampling ? 1.0f : 0.0f;
        void* mapped = nullptr; const D3D12_RANGE noReads{0,0};
        require(frameUpload->Map(0, &noReads, &mapped), "Map frame constants");
        std::memcpy(mapped, &frame, sizeof(frame));
        frameUpload->Unmap(0, nullptr);
        const bool copiedTerrain = terrainCopiesPending;
        const bool copiedSkinned = skinnedCopiesPending;
#if VOXEL_PROFILING
        if (trace) {
            preparePerf();
            trace->width=renderWidth;
            trace->height=renderHeight;
            trace->csmResolution=frame.shadow[0]>0 ? shadowResolution : 0;
            trace->candidates=drawPlants ? ecologyCount : 0;
        }
#endif
        const bool copyQueueUsed = submitCopyQueue(copiedTerrain, drawPlants, copiedSkinned);
        const bool computeQueueUsed=submitComputeQueue(drawPlants,copyQueueUsed,frame.ecologySelection[2]!=0);
        require(allocator->Reset(), "Reset command allocator");
        require(list->Reset(allocator.Get(), nullptr), "Reset command list");
        // Queries 6/7 bracket the full Direct queue frame; 8 separates setup from CSM.
        // Keep queries 0..5 unchanged for existing material benchmark comparisons.
#if VOXEL_PROFILING
        list->EndQuery(materialTimestamps.Get(),D3D12_QUERY_TYPE_TIMESTAMP,6);
        perfBoundary(perf::Setup,true);
#endif
        list->SetGraphicsRootSignature(root.Get());
        ID3D12DescriptorHeap* heaps[]{srv.Get()}; list->SetDescriptorHeaps(1, heaps);
        list->SetGraphicsRootConstantBufferView(0, frameUpload->GetGPUVirtualAddress());
        for (unsigned i=0;i<3;++i) list->SetGraphicsRootShaderResourceView(10+i,
            frame.ecologyField[0] > 0 ? ecologyFieldBuffers[i]->GetGPUVirtualAddress() : frameUpload->GetGPUVirtualAddress());
        list->SetGraphicsRootShaderResourceView(13,
            skinnedBoneUpload.resource ? skinnedBoneUpload.resource->GetGPUVirtualAddress() : frameUpload->GetGPUVirtualAddress());
        list->SetGraphicsRootShaderResourceView(14,
            skinnedInstanceUpload.resource ? skinnedInstanceUpload.resource->GetGPUVirtualAddress() : frameUpload->GetGPUVirtualAddress());
        list->SetGraphicsRootShaderResourceView(15,
            grassInteractorUpload.resource ? grassInteractorUpload.resource->GetGPUVirtualAddress() : frameUpload->GetGPUVirtualAddress());
        list->SetGraphicsRootShaderResourceView(16,
            grassFieldUpload.resource ? grassFieldUpload.resource->GetGPUVirtualAddress() : frameUpload->GetGPUVirtualAddress());
        list->SetGraphicsRoot32BitConstant(1, 0, 0);
        list->SetGraphicsRoot32BitConstant(1, 0, 1);
        list->SetGraphicsRoot32BitConstant(1, 0, 4);
        list->SetGraphicsRootDescriptorTable(2, srv->GetGPUDescriptorHandleForHeapStart());
        list->IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        std::vector<const TerrainPage*> visible;
        std::array<std::vector<const TerrainPage*>, shadowCascadeCount> casters;
        const auto useSnowMesh=[&](const TerrainPage& page) {
            return drawSnow && page.snowDraw && page.snowMeshRevision==snowFieldGeneration;
        };
        std::vector<TerrainPage*> snowPages;
#if VOXEL_PROFILING
        std::vector<std::pair<const TerrainPage*,unsigned>> shadowPageStats;
#endif
        const auto collectPage = [&](TerrainPage& page) {
            const RelativeBounds box(page.bounds, camera.eye);
            if (box.visible(camera, xScale, yScale)) visible.push_back(&page);
#if VOXEL_PROFILING
            unsigned cascadeMask=0;
#endif
            if (frame.shadow[0]>0) for (int i=0;i<shadowCascadeCount;++i) if (renderCascade[i]) {
#if VOXEL_PROFILING
                if (trace) ++trace->csm.cascades[i].testedPages;
#endif
                if (!box.visible(csm.cascades[i])) continue;
                casters[i].push_back(&page);
#if VOXEL_PROFILING
                if (trace) cascadeMask|=1u<<i;
#endif
            }
            if (drawSnow && !page.snowSource.empty() && selectSnowPage(page)) snowPages.push_back(&page);
#if VOXEL_PROFILING
            if (cascadeMask) shadowPageStats.emplace_back(&page,cascadeMask);
#endif
        };
        for (auto& [key,page] : terrainPages) collectPage(page);
        for (auto& [key,page] : modelPages) collectPage(page);
        for (auto& page : retiringTerrain) collectPage(page);
        prepareSnowPages(snowPages);
#if VOXEL_PROFILING
        for (const auto& [page,mask]:shadowPageStats) perfShadowPage(*page,mask,useSnowMesh(*page));
#endif
        const auto drawBatch=[&](const D3D12_VERTEX_BUFFER_VIEW& view,UINT count,UINT& primitiveBase) {
            if (!count) return;
            const UINT primitiveData[]{primitiveBase,count/3};
            list->SetGraphicsRoot32BitConstants(1,2,primitiveData,2);primitiveBase+=count/3;
            list->IASetVertexBuffers(0,1,&view);
            list->DrawInstanced(count,1,0,0);
        };
        const auto drawRigid=[&](UINT primitiveBase) {
            list->SetGraphicsRoot32BitConstant(1,1,1);
            drawBatch(objects.view,objects.count,primitiveBase);
        };
        const auto drawTerrainGeometry=[&](const std::vector<const TerrainPage*>& pages) {
            UINT primitiveBase=0;
            list->SetGraphicsRoot32BitConstant(1, 0, 1);
            drawBatch(terrain.view,terrain.count,primitiveBase);
            for (const auto* page : pages) {
                const unsigned blend=page->fadeGeneration==terrainFadeGeneration ? weight|(page->outgoing?0x80000000u:0u) : 0;
                if (weight) list->SetGraphicsRoot32BitConstant(1,blend,4);
                if (useSnowMesh(*page)) drawBatch(page->snowMesh.view,page->snowMesh.count,primitiveBase);
                else drawBatch(page->view,page->staging.count,primitiveBase);
            }
            list->SetGraphicsRoot32BitConstant(1,0,4);
            return primitiveBase;
        };
        const auto geometry=[&](const std::vector<const TerrainPage*>& pages) {
            drawRigid(drawTerrainGeometry(pages));
        };
        // Four conventional-depth CSM layers; scene depth remains reverse Z.
#if VOXEL_PROFILING
        perfBoundary(perf::Setup,false);
        list->EndQuery(materialTimestamps.Get(),D3D12_QUERY_TYPE_TIMESTAMP,8);
        perfBoundary(perf::Shadows,true);
#endif
        if (frame.shadow[0] > 0 || inspectPipeline) {
#if VOXEL_PROFILING
            if (trace) perfDetailStamp(trace->csm.toDepth.start);
#endif
            transition(*list.Get(), shadows.Get(), D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_DEPTH_WRITE);
#if VOXEL_PROFILING
            if (trace) perfDetailStamp(trace->csm.toDepth.end);
#endif
            const D3D12_VIEWPORT shadowViewport{0,0,float(shadowResolution),float(shadowResolution),0,1};
            const D3D12_RECT shadowScissor{0,0,LONG(shadowResolution),LONG(shadowResolution)};
            list->RSSetViewports(1, &shadowViewport); list->RSSetScissorRects(1, &shadowScissor);
            for (UINT i = 0; i < shadowCascadeCount; ++i) {
                if (!renderCascade[i] && frame.shadow[0] > 0) continue;
                const auto dsvHandle = depthTarget(i + 1);
                list->OMSetRenderTargets(0, nullptr, FALSE, &dsvHandle);
#if VOXEL_PROFILING
                auto* csmDetail=trace ? &trace->csm.cascades[i] : nullptr;
                if (csmDetail) perfDetailStamp(csmDetail->clear.start);
#endif
                list->ClearDepthStencilView(dsvHandle, D3D12_CLEAR_FLAG_DEPTH, 1, 0, 0, nullptr);
#if VOXEL_PROFILING
                if (csmDetail) perfDetailStamp(csmDetail->clear.end);
                perfBoundary(perf::Cascade0+i,true);
#endif
                list->SetGraphicsRoot32BitConstant(1, i, 0);
                if (frame.shadow[0] > 0) {
                    list->SetPipelineState(weight?shadowTransitionPipeline.Get():shadowPipeline.Get());
#if VOXEL_PROFILING
                    if (csmDetail) {
                        csmDetail->unknownTerrain+=terrain.count/3;
                        perfDetailStamp(csmDetail->terrain.start);
                    }
#endif
                    const UINT primitiveBase=drawTerrainGeometry(casters[i]);
#if VOXEL_PROFILING
                    if (csmDetail) perfDetailStamp(csmDetail->terrain.end);
#endif
                    if (i<2 || !capture.empty() || inspectPipeline) {
#if VOXEL_PROFILING
                        if (csmDetail && objects.count) perfDetailStamp(csmDetail->rigid.start);
#endif
                        drawRigid(primitiveBase);
#if VOXEL_PROFILING
                        if (csmDetail && objects.count) perfDetailStamp(csmDetail->rigid.end);
#endif
                    }
                    if (i<3) {
#if VOXEL_PROFILING
                        if (csmDetail && !skinnedDrawLods.empty()) perfDetailStamp(csmDetail->skinned.start);
#endif
                        drawSkinned(true,false);
#if VOXEL_PROFILING
                        if (csmDetail && !skinnedDrawLods.empty()) perfDetailStamp(csmDetail->skinned.end);
#endif
                    }
#if VOXEL_PROFILING
                    if (drawPlants && i<2) perfBoundary(perf::PlantShadow0+i,true);
#endif
                    if (drawPlants && i < 2) drawEcology(true, false, i);
#if VOXEL_PROFILING
                    if (drawPlants && i<2) perfBoundary(perf::PlantShadow0+i,false);
#endif
                }
#if VOXEL_PROFILING
                perfBoundary(perf::Cascade0+i,false);
#endif
            }
#if VOXEL_PROFILING
            if (trace) perfDetailStamp(trace->csm.toShader.start);
#endif
            transition(*list.Get(), shadows.Get(), D3D12_RESOURCE_STATE_DEPTH_WRITE, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
#if VOXEL_PROFILING
            if (trace) perfDetailStamp(trace->csm.toShader.end);
#endif
        }
        const D3D12_VIEWPORT viewport{0,0,float(renderWidth),float(renderHeight),0,1};
        const D3D12_RECT scissor{0,0,LONG(renderWidth),LONG(renderHeight)};
        const D3D12_VIEWPORT displayViewport{0,0,float(width),float(height),0,1};
        const D3D12_RECT displayScissor{0,0,LONG(width),LONG(height)};
        list->RSSetViewports(1, &viewport); list->RSSetScissorRects(1, &scissor);
#if VOXEL_PROFILING
        perfBoundary(perf::Shadows,false);
        list->EndQuery(materialTimestamps.Get(),D3D12_QUERY_TYPE_TIMESTAMP,0);
        perfBoundary(perf::Ground,true);
#endif
        // Geometry/material pass.
        transition(*list.Get(), albedo.Get(), D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_RENDER_TARGET);
        transition(*list.Get(), normal.Get(), D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_RENDER_TARGET);
        transition(*list.Get(), motion.Get(), D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_RENDER_TARGET);
        transition(*list.Get(), depth.Get(), D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_DEPTH_WRITE);
        transition(*list.Get(),triangleIds.Get(),D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE,D3D12_RESOURCE_STATE_RENDER_TARGET);
        const D3D12_CPU_DESCRIPTOR_HANDLE targets[]{target(buffers), target(buffers + 1), target(buffers + 5),target(buffers+16)};
        const auto sceneDsv = depthTarget(0); const float zero[4]{};
        list->ClearRenderTargetView(targets[0], zero, 0, nullptr);
        list->ClearRenderTargetView(targets[1], zero, 0, nullptr);
        list->ClearRenderTargetView(targets[2], zero, 0, nullptr);
        list->ClearRenderTargetView(targets[3], zero, 0, nullptr);
        list->ClearDepthStencilView(sceneDsv, D3D12_CLEAR_FLAG_DEPTH, 0, 0, 0, nullptr);
        if (camera.wireframe) {
            list->OMSetRenderTargets(0, nullptr, FALSE, &sceneDsv);
            list->SetPipelineState(weight?depthTransitionPipeline.Get():depthPipeline.Get()); geometry(visible);
        }
        list->OMSetRenderTargets(4, targets, FALSE, &sceneDsv);
        list->SetPipelineState(camera.wireframe ? wireframePipeline.Get() :
                              weight?surfaceTransitionPipeline.Get():surfacePipeline.Get()); geometry(visible);
        drawSkinned(false, camera.wireframe);
#if VOXEL_PROFILING
        perfBoundary(perf::Ground,false);
        list->EndQuery(materialTimestamps.Get(),D3D12_QUERY_TYPE_TIMESTAMP,9);
        perfBoundary(perf::Plants,true);
#endif
        if (drawPlants) {
            const bool prepass=settings.ecologyDepthPrepass && !camera.wireframe;
            if (prepass) {
                list->OMSetRenderTargets(0,nullptr,FALSE,&sceneDsv);
                drawEcologyDepth();
                list->OMSetRenderTargets(4,targets,FALSE,&sceneDsv);
            }
            drawEcology(false,false,0,camera.wireframe,prepass);
        }
        transition(*list.Get(), albedo.Get(), D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
        transition(*list.Get(), normal.Get(), D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
        transition(*list.Get(), motion.Get(), D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
        transition(*list.Get(), depth.Get(), D3D12_RESOURCE_STATE_DEPTH_WRITE, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
        transition(*list.Get(),triangleIds.Get(),D3D12_RESOURCE_STATE_RENDER_TARGET,D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
        if (countFragments) {
            const auto countTarget=target(overdrawRtv);
            transition(*list.Get(),fragmentCounts.Get(),D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE,D3D12_RESOURCE_STATE_RENDER_TARGET);
            list->ClearRenderTargetView(countTarget,zero,0,nullptr);
            list->OMSetRenderTargets(1,&countTarget,FALSE,nullptr);
            list->SetPipelineState(surfaceOverdraw.Get());
            geometry(visible);
            if (drawPlants) drawEcology(false,true);
            transition(*list.Get(),fragmentCounts.Get(),D3D12_RESOURCE_STATE_RENDER_TARGET,D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
        }
#if VOXEL_PROFILING
        perfBoundary(perf::Plants,false);
        list->EndQuery(materialTimestamps.Get(),D3D12_QUERY_TYPE_TIMESTAMP,1);
        perfBoundary(perf::Atlas,true);
#endif
        std::vector<AtlasBatch> atlasBatches;
        if(settings.materialAtlas!=MaterialAtlas::Off) {
            UINT base=0;
            const auto append=[&](D3D12_VERTEX_BUFFER_VIEW view,UINT count,ID3D12Resource* resource,bool deviceBuffer) {
                if(!count)return;view.SizeInBytes=count*sizeof(GpuVertex);
                atlasBatches.push_back({view,base,resource,deviceBuffer});base+=count/3;
            };
            append(terrain.view,terrain.count,terrain.resource.Get(),false);
            for(const auto* page:visible) {
                if (useSnowMesh(*page)) append(page->snowMesh.view,page->snowMesh.count,page->snowMesh.resource.Get(),false);
                else append(page->view,page->staging.count,page->vertices.Get(),true);
            }
            append(objects.view,objects.count,objects.resource.Get(),false);
            prepareMaterialAtlas(atlasBatches,settings);
        }
#if VOXEL_PROFILING
        perfBoundary(perf::Atlas,false);
        list->EndQuery(materialTimestamps.Get(),D3D12_QUERY_TYPE_TIMESTAMP,2);
        perfBoundary(perf::Shade,true);
#endif
        if(settings.materialAtlas!=MaterialAtlas::Off)shadeMaterialAtlas(atlasBatches);
        list->RSSetViewports(1,&viewport);list->RSSetScissorRects(1,&scissor);
        transition(*list.Get(),materialColor.Get(),D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE,D3D12_RESOURCE_STATE_RENDER_TARGET);
        transition(*list.Get(),materialNormal.Get(),D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE,D3D12_RESOURCE_STATE_RENDER_TARGET);
        const D3D12_CPU_DESCRIPTOR_HANDLE materialTargets[]{target(buffers+14),target(buffers+15)};
        list->OMSetRenderTargets(2,materialTargets,FALSE,nullptr);
        list->SetPipelineState(settings.materialAtlas==MaterialAtlas::Off?materialPipeline.Get():atlasResolvePipeline.Get());list->DrawInstanced(3,1,0,0);
        transition(*list.Get(),materialColor.Get(),D3D12_RESOURCE_STATE_RENDER_TARGET,D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
        transition(*list.Get(),materialNormal.Get(),D3D12_RESOURCE_STATE_RENDER_TARGET,D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
#if VOXEL_PROFILING
        perfBoundary(perf::Shade,false);
        list->EndQuery(materialTimestamps.Get(),D3D12_QUERY_TYPE_TIMESTAMP,3);
        perfBoundary(perf::Clouds,true);
#endif
        if (settings.cloudsEnabled) {
#if VOXEL_PROFILING
            if (cloudTimestamps) list->EndQuery(cloudTimestamps.Get(), D3D12_QUERY_TYPE_TIMESTAMP, 0);
#endif
            if (stormCacheDirty) updateStormOpticalCache(stormCacheDirty);
#if VOXEL_PROFILING
            if (cloudTimestamps) list->EndQuery(cloudTimestamps.Get(),D3D12_QUERY_TYPE_TIMESTAMP,3);
#endif
            transition(*list.Get(), cloudLight.Get(), D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_RENDER_TARGET);
            transition(*list.Get(), cloudDepth.Get(), D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_RENDER_TARGET);
            const D3D12_VIEWPORT cloudViewport{0, 0, frame.cloudRender[2], frame.cloudRender[3], 0, 1};
            const D3D12_RECT cloudScissor{0, 0, LONG(frame.cloudRender[2]), LONG(frame.cloudRender[3])};
            list->RSSetViewports(1, &cloudViewport); list->RSSetScissorRects(1, &cloudScissor);
            const D3D12_CPU_DESCRIPTOR_HANDLE cloudTargets[]{target(buffers + 3), target(buffers + 4)};
            list->OMSetRenderTargets(2, cloudTargets, FALSE, nullptr);
            list->SetPipelineState(cloudPipeline.Get()); list->DrawInstanced(3, 1, 0, 0);
            transition(*list.Get(), cloudLight.Get(), D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
            transition(*list.Get(), cloudDepth.Get(), D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
#if VOXEL_PROFILING
            if (cloudTimestamps) list->EndQuery(cloudTimestamps.Get(), D3D12_QUERY_TYPE_TIMESTAMP, 1);
#endif
            if (cloudAccumulation) {
                transition(*list.Get(), cloudColor[historyWrite].Get(), D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_RENDER_TARGET);
                transition(*list.Get(), cloudMetadata[historyWrite].Get(), D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_RENDER_TARGET);
                const D3D12_CPU_DESCRIPTOR_HANDLE resolved[]{target(buffers + 10 + 2 * historyWrite), target(buffers + 11 + 2 * historyWrite)};
                list->OMSetRenderTargets(2, resolved, FALSE, nullptr);
                list->SetPipelineState(cloudResolvePipeline.Get()); list->DrawInstanced(3, 1, 0, 0);
                transition(*list.Get(), cloudColor[historyWrite].Get(), D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
                transition(*list.Get(), cloudMetadata[historyWrite].Get(), D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
            }
#if VOXEL_PROFILING
            if (cloudTimestamps) {
                list->EndQuery(cloudTimestamps.Get(), D3D12_QUERY_TYPE_TIMESTAMP, 2);
                list->ResolveQueryData(cloudTimestamps.Get(), D3D12_QUERY_TYPE_TIMESTAMP, 0, 4, cloudTimestampReadback.Get(), 0);
            }
#endif
            list->RSSetViewports(1, &viewport); list->RSSetScissorRects(1, &scissor);
        }
#if VOXEL_PROFILING
        perfBoundary(perf::Clouds,false);
        list->EndQuery(materialTimestamps.Get(),D3D12_QUERY_TYPE_TIMESTAMP,10);
        perfBoundary(perf::Deferred,true);
#endif
        // Linear HDR lighting, sky and aerial perspective share one HDR target.
        transition(*list.Get(), hdr.Get(), D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_RENDER_TARGET);
        const auto hdrTarget = target(buffers + 2);
        list->OMSetRenderTargets(1, &hdrTarget, FALSE, nullptr);
        list->SetPipelineState(lightingPipeline.Get()); list->DrawInstanced(3, 1, 0, 0);
#if VOXEL_PROFILING
        perfBoundary(perf::Deferred,false);
        list->EndQuery(materialTimestamps.Get(),D3D12_QUERY_TYPE_TIMESTAMP,4);
        perfBoundary(perf::Post,true);
#endif
        if (snowPowderMesh.count) {
            list->SetPipelineState(snowPowderPipeline.Get());
            list->IASetVertexBuffers(0,1,&snowPowderMesh.view);
            list->DrawInstanced(snowPowderMesh.count,1,0,0);
        }
        if (clipmapLines.count) {
            list->SetGraphicsRoot32BitConstant(1, 0, 1);
            list->SetPipelineState(linePipeline.Get());
            list->IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_LINELIST);
            list->IASetVertexBuffers(0, 1, &clipmapLines.view);
            list->DrawInstanced(clipmapLines.count, 1, 0, 0);
            list->IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        }
        transition(*list.Get(), hdr.Get(), D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
        list->RSSetViewports(1, &displayViewport); list->RSSetScissorRects(1, &displayScissor);
        if (settings.taaEnabled) {
            transition(*list.Get(), taaColor[historyWrite].Get(), D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_RENDER_TARGET);
            transition(*list.Get(), taaDepth[historyWrite].Get(), D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_RENDER_TARGET);
            const D3D12_CPU_DESCRIPTOR_HANDLE resolved[]{target(buffers + 6 + 2 * historyWrite), target(buffers + 7 + 2 * historyWrite)};
            list->OMSetRenderTargets(2, resolved, FALSE, nullptr);
            list->SetPipelineState(temporalPipeline.Get()); list->DrawInstanced(3, 1, 0, 0);
            transition(*list.Get(), taaColor[historyWrite].Get(), D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
            transition(*list.Get(), taaDepth[historyWrite].Get(), D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
        }
        const UINT index = swap->GetCurrentBackBufferIndex(); const auto backTarget = target(index);
        transition(*list.Get(), back[index].Get(), D3D12_RESOURCE_STATE_PRESENT, D3D12_RESOURCE_STATE_RENDER_TARGET);
        list->OMSetRenderTargets(1, &backTarget, FALSE, nullptr);
        list->SetPipelineState(settings.renderDebug==RenderDebug::Off?tonePipeline.Get():renderDebugPipeline.Get());
        list->DrawInstanced(3, 1, 0, 0);
#if VOXEL_PROFILING
        perfBoundary(perf::Post,false);
        list->EndQuery(materialTimestamps.Get(),D3D12_QUERY_TYPE_TIMESTAMP,7);
#endif
        Readback screenshot, hdrRead, depthRead, normalRead, cloudRead, temporalRead, rawCloudMetadataRead, resolvedCloudMetadataRead, motionRead;
        std::array<Readback, 4> shadowRead;
        ComPtr<ID3D12Resource> ecologyReadback;
        if (!capture.empty()) screenshot = copyReadback(back[index].Get(), 0, D3D12_RESOURCE_STATE_RENDER_TARGET);
        if (!capture.empty() && drawPlants) {
            constexpr auto bytes=ecologyArgsReadBytes;
            ecologyBuffer(ecologyReadback, bytes, D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST);
            transition(*list.Get(), ecologyArgs.Get(), D3D12_RESOURCE_STATE_INDIRECT_ARGUMENT, D3D12_RESOURCE_STATE_COPY_SOURCE);
            list->CopyBufferRegion(ecologyReadback.Get(), 0, ecologyArgs.Get(), 0, bytes);
            transition(*list.Get(), ecologyArgs.Get(), D3D12_RESOURCE_STATE_COPY_SOURCE, D3D12_RESOURCE_STATE_INDIRECT_ARGUMENT);
        }
        if (inspectPipeline) {
            hdrRead = copyReadback(hdr.Get(), 0, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
            depthRead = copyReadback(depth.Get(), 0, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
            normalRead = copyReadback(normal.Get(), 0, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
            motionRead = copyReadback(motion.Get(), 0, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
            if (settings.taaEnabled) temporalRead = copyReadback(taaColor[historyWrite].Get(), 0, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
            if (settings.cloudsEnabled) {
                cloudRead = copyReadback(cloudAccumulation ? cloudColor[historyWrite].Get() : cloudLight.Get(), 0, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
                rawCloudMetadataRead = copyReadback(cloudDepth.Get(), 0, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
                if (cloudAccumulation) resolvedCloudMetadataRead = copyReadback(cloudMetadata[historyWrite].Get(), 0, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
            }
            for (UINT i = 0; i < shadowCascadeCount; ++i)
                shadowRead[i] = copyReadback(shadows.Get(), i, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
        }
        // Keep a renderer-owned reference if Present or the fence wait fails
        // and unwinds the capture before the direct queue finishes its copies.
        for (const auto* read : {&screenshot,&hdrRead,&depthRead,&normalRead,&cloudRead,&temporalRead,
                                 &rawCloudMetadataRead,&resolvedCloudMetadataRead,&motionRead})
            if (read->resource) inFlightCaptureReads.push_back(read->resource);
        for (const auto& read:shadowRead) if (read.resource) inFlightCaptureReads.push_back(read.resource);
        if (ecologyReadback) inFlightCaptureReads.push_back(ecologyReadback);
#if VOXEL_PROFILING
        list->EndQuery(materialTimestamps.Get(),D3D12_QUERY_TYPE_TIMESTAMP,5);
        list->ResolveQueryData(materialTimestamps.Get(),D3D12_QUERY_TYPE_TIMESTAMP,0,gpuTimingQueryCount+(trace ? detailUsed : 0),materialTimestampReadback.Get(),0);
        if (trace) resolvePerf();
#endif
        transition(*list.Get(), back[index].Get(), D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_PRESENT);
        const auto closeResult=list->Close();checkValidation();
        require(closeResult, "Close draw command list");
#if VOXEL_PROFILING
        if (computeQueueUsed) perfWait(perf::Direct,perf::Compute,computeFenceValue);
        else if (copyQueueUsed) perfWait(perf::Direct,perf::Copy,copyFenceValue);
#endif
        if (computeQueueUsed) require(queue->Wait(computeFence.Get(), computeFenceValue), "Direct queue wait on compute queue");
        else if (copyQueueUsed) require(queue->Wait(copyFence.Get(), copyFenceValue), "Direct queue wait on copy queue");
#if VOXEL_PROFILING
        perfSubmit(perf::Direct,queue.Get(),timestampFrequency);
#endif
        ID3D12CommandList* commands[]{list.Get()}; queue->ExecuteCommandLists(1, commands); submitted = true;
#if VOXEL_PROFILING
        PERF_STAMP(cpu[perf::Record].end);
        const double recordTotalMs = milliseconds(afterCompleteStart);
#endif
        const UINT presentFlags=!settings.vsyncEnabled && swapFlags?DXGI_PRESENT_ALLOW_TEARING:0;
#if VOXEL_PROFILING
        const auto presentStart = Clock::now();
#endif
        PERF_STAMP(cpu[perf::Present].start);
        const HRESULT presented = swap->Present(settings.vsyncEnabled ? 1 : 0, presentFlags);
#if VOXEL_PROFILING
        PERF_STAMP(cpu[perf::Present].end);
        const double presentMs = milliseconds(presentStart);
        lastCpuTiming = RendererCpuTiming{
            completeMs,
            uploadObjMs,
            std::max(0.0, recordTotalMs - uploadObjMs),
            presentMs,
            visible.size()
        };
        pendingFrame = PendingFrame{trace, presentMs, copiedTerrain, copiedSkinned, settings.vsyncEnabled, presentFlags != 0,
                                    settings.materialAtlas != MaterialAtlas::Off,
                                    cloudTimestamps && settings.cloudsEnabled, cloudAccumulation,
                                    copyQueueUsed, computeQueueUsed, stormCacheUpdates};
#else
        pendingFrame=PendingFrame{copiedTerrain,copiedSkinned};
#endif
        if (FAILED(presented)) {
            checkDevice("Present frame");
            require(presented, "Present frame");
        }
        ecologyPickReady = drawPlants;
        if (!pipelineFrames || !capture.empty() || inspectPipeline) completeFrame();
        previousCamera = camera; previousJitter = jitterNdc; previousProjection = {xScale, yScale};
        lastEcologyTime = frame.wind[0];
        historyValid = settings.taaEnabled; ++temporalFrame;
        if (screenshot.resource) {
            void* bytes = nullptr; require(screenshot.resource->Map(0, nullptr, &bytes), "Read screenshot");
            const auto* pixels=static_cast<const std::uint8_t*>(bytes)+screenshot.footprint.Offset;
            const auto pitch=screenshot.footprint.Footprint.RowPitch;
            if (capture.extension()==L".png") writePng(capture,pixels,pitch,width,height);
            else writeBitmap(capture,pixels,pitch,width,height);
            const D3D12_RANGE noWrites{0,0}; screenshot.resource->Unmap(0, &noWrites);
        }
        if (ecologyReadback) {
            const D3D12_RANGE range{0,ecologyArgsReadBytes}, noWrites{0,0};
            void* data = nullptr;
            require(ecologyReadback->Map(0, &range, &data), "Read ecology draw counts");
            const auto* draws = static_cast<const EcologyDrawCommand*>(data);
            ecologyReadStats = {ecologyCount};
            const auto* cacheCounters=reinterpret_cast<const UINT*>(static_cast<const std::byte*>(data)+ecologyArgsBytes);
            ecologyReadStats.poseJobs=cacheCounters[0];
            ecologyReadStats.poseBytes=cacheCounters[3];
            ecologyReadStats.distanceCasters = frame.ecologyField[0] > 0 ? ecologyField.proxies.size() : 0;
            for (unsigned i = 0; i < plantKinds; ++i) {
                ecologyReadStats.nearInstances += draws[i].draw.InstanceCount +
                    draws[ecologyMeshTiers * plantKinds + i].draw.InstanceCount;
                ecologyReadStats.middleInstances += draws[plantKinds + i].draw.InstanceCount +
                    draws[(ecologyMeshTiers + 1) * plantKinds + i].draw.InstanceCount;
                ecologyReadStats.farInstances += draws[2 * plantKinds + i].draw.InstanceCount +
                    draws[(ecologyMeshTiers + 2) * plantKinds + i].draw.InstanceCount +
                    draws[3 * plantKinds + i].draw.InstanceCount +
                    draws[(ecologyMeshTiers + 3) * plantKinds + i].draw.InstanceCount;
                ecologyReadStats.shadowInstances += draws[2 * ecologyMeshTiers * plantKinds + i].draw.InstanceCount +
                    draws[(2 * ecologyMeshTiers + 1) * plantKinds + i].draw.InstanceCount +
                    draws[(2 * ecologyMeshTiers + 2) * plantKinds + i].draw.InstanceCount +
                    draws[(2 * ecologyMeshTiers + 3) * plantKinds + i].draw.InstanceCount;
            }
            ecologyReadback->Unmap(0, &noWrites);
        } else if (!capture.empty()) ecologyReadStats = {};
        if (inspectPipeline) inspect(hdrRead, depthRead, normalRead, shadowRead, cloudRead, temporalRead,
                                     rawCloudMetadataRead, resolvedCloudMetadataRead, motionRead, validHistory, csm, capture);
    }

    GpuMemoryInfo ownerMemoryInfo() const {
        GpuMemoryInfo result;
#if VOXEL_PROFILING
        if (!memoryAdapter) return result;
        DXGI_QUERY_VIDEO_MEMORY_INFO info{};
        if (SUCCEEDED(memoryAdapter->QueryVideoMemoryInfo(0,DXGI_MEMORY_SEGMENT_GROUP_LOCAL,&info)) && info.Budget)
            result={info.CurrentUsage,info.Budget,true,false};
        else if (SUCCEEDED(memoryAdapter->QueryVideoMemoryInfo(0,DXGI_MEMORY_SEGMENT_GROUP_NON_LOCAL,&info)) && info.Budget)
            result={info.CurrentUsage,info.Budget,true,true};
#endif
        return result;
    }

    HWND window;
    bool warp{}, submitted{}, debugLayer{}, pipelineFrames{};
    std::optional<PendingFrame> pendingFrame;
    UINT swapFlags{};
#if VOXEL_PROFILING
    ComPtr<IDXGIAdapter3> memoryAdapter;
#endif
    RenderDiagnostics lastDiagnostics;
#if VOXEL_PROFILING
    CloudGpuTiming lastCloudTiming;
    MaterialGpuTiming lastMaterialTiming;
    ComPtr<ID3D12Resource> materialTimestampReadback,atlasReadback;
    ComPtr<ID3D12QueryHeap> materialTimestamps;
#endif
    ComPtr<ID3D12Resource> materialColor,materialNormal;
    std::array<ComPtr<ID3D12Resource>,4> terrainMaterials;
    ComPtr<ID3D12Resource> surfaceGaussian,surfaceInverse,surfaceEditBuffer;
    UINT64 surfaceEditCapacity{};
    std::vector<SurfaceMaterialEdit> surfaceEdits;
    ComPtr<ID3D12PipelineState> materialPipeline;
    std::array<ComPtr<ID3D12PipelineState>,std::size_t(AtlasKernel::Count)> atlasCompute;
    ComPtr<ID3D12PipelineState> atlasBakePipeline,atlasResolvePipeline;
    AtlasLayout currentAtlasLayout;
    UINT64 terrainMaterialBytes{};
    UINT64 atlasCapacity{};UINT atlasResolution{};
    D3D12_RESOURCE_STATES atlasScratchState{D3D12_RESOURCE_STATE_UNORDERED_ACCESS};
    ComPtr<ID3D12Resource> atlasScratch,atlasConstants,atlasColor,atlasNormal,atlasDepth,triangleIds;
#if VOXEL_PROFILING
    UINT64 timestampFrequency{};
    ComPtr<ID3D12QueryHeap> cloudTimestamps;
    ComPtr<ID3D12Resource> cloudTimestampReadback;
#endif
    UINT width{}, height{}, renderWidth{}, renderHeight{}, rtvSize{}, dsvSize{}, srvSize{}, shadowResolution{};
    std::optional<std::array<UINT,2>> captureResolution;
    UINT64 lastFence{};
    HANDLE completed{};
    ComPtr<ID3D12Device> device;
    ComPtr<ID3D12CommandQueue> queue, computeQueue, copyQueue;
    ComPtr<ID3D12CommandAllocator> computeAllocator, copyAllocator;
    ComPtr<ID3D12GraphicsCommandList> computeList, copyList;
    ComPtr<ID3D12Fence> computeFence, copyFence;
    UINT64 computeFenceValue{}, copyFenceValue{};
#if VOXEL_PROFILING
    ComPtr<ID3D12QueryHeap> computeTimestamps, copyTimestamps;
    ComPtr<ID3D12Resource> computeTimestampReadback, copyTimestampReadback;
    UINT64 computeTimestampFrequency{}, copyTimestampFrequency{};
    bool copyQueueTimingSupported{};
#endif
    ComPtr<IDXGISwapChain3> swap;
    ComPtr<ID3D12DescriptorHeap> rtv, dsv, srv;
    ComPtr<ID3D12InfoQueue> infoQueue;
    std::array<ComPtr<ID3D12Resource>, buffers> back;
    ComPtr<ID3D12Resource> depth, albedo, normal, hdr, shadows, frameUpload, cloudLight, cloudDepth, cloudNoise;
    ComPtr<ID3D12Resource> fragmentCounts;
    ComPtr<ID3D12Resource> weatherTexture;
    std::optional<CloudWeatherKey> weatherInstalled;
    CloudWeatherKey weatherBuilding;
    std::future<CloudWeatherMap> weatherJob;
    CloudWeatherInfo weatherInfo;
    Clock::time_point weatherPublished{};
    std::optional<std::uint32_t> stormSeed;
    std::vector<CloudStormSite> stormSites;
    struct StormCacheKey { std::size_t site{std::numeric_limits<std::size_t>::max()}; Vec sun; };
    std::array<StormCacheKey,stormLightSlots> stormCacheKeys{};
    ComPtr<ID3D12Resource> stormOptical;
    ComPtr<ID3D12PipelineState> stormOpticalPipeline;
    ComPtr<ID3D12RootSignature> root;
    ComPtr<ID3D12PipelineState> ecologyCull, ecologyDraw, ecologyDrawOpaque, ecologyWireframe, ecologyWireframeOpaque, ecologyShadow, ecologyShadowOpaque;
    ComPtr<ID3D12PipelineState> ecologyDepthOpaque,ecologyDepthDither,ecologyEqualOpaque,ecologyEqualDither;
    ComPtr<ID3D12PipelineState> ecologyDeform;
    ComPtr<ID3D12PipelineState> renderDebugPipeline, surfaceOverdraw, ecologyOverdraw;
    ComPtr<ID3D12CommandSignature> ecologySignature;
    ComPtr<ID3D12CommandSignature> ecologyDeformSignature;
    ComPtr<ID3D12Resource> ecologyInput, ecologyStaging, ecologyVisible, ecologyArgs, ecologyTemplate;
    ComPtr<ID3D12Resource> ecologyPoseWork;
    std::array<EcologyPoseRange,ecologyMeshTiers*plantKinds> ecologyPoseRanges{};
    ComPtr<ID3D12Resource> ecologyPickReadback;
    bool ecologyPickReady{};
    ComPtr<ID3D12Resource> ecologyAlbedo, ecologyPbr, ecologyPivots;
    std::array<ComPtr<ID3D12Resource>,3> ecologyFieldBuffers;
    std::vector<EcologyGpuInstance> ecologyCasters;
    EcologyShadowField ecologyField;
    bool ecologyFieldDirty{true};
    D3D12_GRAPHICS_PIPELINE_STATE_DESC atlasGeometryDescription{}, atlasScreenDescription{};
    D3D12_GRAPHICS_PIPELINE_STATE_DESC ecologyDrawDescription{}, ecologyShadowDescription{}, ecologyOverdrawDescription{};
    std::array<EcologyMeshRange, ecologyMeshTiers * plantKinds> ecologyRanges{};
    struct CachedShadowCascade {
        ShadowCascade cascade{};
        Vec planetEye{}, forward{}, sun{};
        bool valid{};
    };
    std::array<CachedShadowCascade, shadowCascadeCount> shadowCache{};
    ComPtr<ID3D12Resource> ecologyGeometry,ecologyIndices;
    D3D12_VERTEX_BUFFER_VIEW ecologyVertexView{};
    D3D12_INDEX_BUFFER_VIEW ecologyIndexView{};
    UINT ecologyCount{};
    bool ecologyUploadPending{};
    EcologyDrawStats ecologyReadStats{};
    float lastEcologyTime{};
    void uploadSkinnedMeshes(const std::array<std::vector<GpuSkinnedVertex>, 3>& lodMeshes, std::uint32_t species) {
        if (species >= maxSkinnedSpecies) return;
        completeFrame();
        wait();
        skinnedDrawLods.clear();
        pendingSkinnedInstances.clear();
        pendingSkinnedBones.clear();
        skinnedInstancesDirty = false;
        for (std::size_t lod = 0; lod < 3; ++lod) {
            auto& dst = skinnedLods[species][lod];
            dst = {};
            const auto& verts = lodMeshes[lod];
            if (verts.empty()) continue;
            const UINT64 bytes = UINT64(verts.size() * sizeof(GpuSkinnedVertex));
            const auto defHeap = heap(D3D12_HEAP_TYPE_DEFAULT);
            const auto upHeap = heap(D3D12_HEAP_TYPE_UPLOAD);
            const auto desc = buffer(bytes);
            // Create in COMMON so CopyQueue copies without DirectQueue stalls and decays back to COMMON.
            require(device->CreateCommittedResource(&defHeap, D3D12_HEAP_FLAG_NONE, &desc,
                D3D12_RESOURCE_STATE_COMMON, nullptr, IID_PPV_ARGS(&dst.resource)), "Create VRAM skinned LOD buffer");
            require(device->CreateCommittedResource(&upHeap, D3D12_HEAP_FLAG_NONE, &desc,
                D3D12_RESOURCE_STATE_GENERIC_READ, nullptr, IID_PPV_ARGS(&dst.staging)), "Create skinned LOD staging");
            void* ptr = nullptr; const D3D12_RANGE noRead{0, 0};
            require(dst.staging->Map(0, &noRead, &ptr), "Map skinned LOD staging");
            std::memcpy(ptr, verts.data(), std::size_t(bytes));
            const D3D12_RANGE written{0, SIZE_T(bytes)};
            dst.staging->Unmap(0, &written);
            dst.view = {dst.resource->GetGPUVirtualAddress(), UINT(bytes), sizeof(GpuSkinnedVertex)};
            dst.count = UINT(verts.size());
            dst.stagingBytes = bytes;
            dst.dirty = true;
            skinnedCopiesPending = true;
        }
    }

    void stageSkinnedInstances(const std::vector<GpuSkinnedInstance>& instances, const std::vector<GpuSkinMatrix>& bones) {
        pendingSkinnedInstances = instances;
        pendingSkinnedBones = bones;
        skinnedInstancesDirty = true;
    }

    void flushSkinnedInstances() {
        if (!skinnedInstancesDirty) return;
        skinnedInstancesDirty = false;
        skinnedDrawLods.clear();
        if (pendingSkinnedInstances.empty() || pendingSkinnedBones.empty()) return;
        auto uploadRaw = [&](Upload& target, const void* data, UINT64 bytes, const char* label) {
            if (target.capacity < bytes) {
                const auto up = heap(D3D12_HEAP_TYPE_UPLOAD);
                const UINT64 allocBytes = std::max<UINT64>({bytes, target.capacity * 2, 65536});
                const auto desc = buffer(allocBytes);
                require(device->CreateCommittedResource(&up, D3D12_HEAP_FLAG_NONE, &desc,
                    D3D12_RESOURCE_STATE_GENERIC_READ, nullptr, IID_PPV_ARGS(target.resource.ReleaseAndGetAddressOf())), label);
                target.capacity = allocBytes;
            }
            void* ptr = nullptr; const D3D12_RANGE noRead{0, 0};
            require(target.resource->Map(0, &noRead, &ptr), label);
            std::memcpy(ptr, data, std::size_t(bytes));
            const D3D12_RANGE written{0, SIZE_T(bytes)};
            target.resource->Unmap(0, &written);
        };
        uploadRaw(skinnedBoneUpload, pendingSkinnedBones.data(),
                  UINT64(pendingSkinnedBones.size() * sizeof(GpuSkinMatrix)), "Upload skinned bone palette");
        uploadRaw(skinnedInstanceUpload, pendingSkinnedInstances.data(),
                  UINT64(pendingSkinnedInstances.size() * sizeof(GpuSkinnedInstance)), "Upload skinned instances");
        skinnedDrawLods.reserve(pendingSkinnedInstances.size());
        for (const auto& inst : pendingSkinnedInstances) {
            skinnedDrawLods.push_back({std::min<UINT>(inst.species, UINT(maxSkinnedSpecies - 1)), std::min<UINT>(inst.lod, 2u)});
        }
    }

    void drawSkinned(bool shadowPass, bool wireframe) {
        if (skinnedDrawLods.empty() || !skinnedBoneUpload.resource || !skinnedInstanceUpload.resource) return;
        list->SetPipelineState(shadowPass ? skinnedShadowPipeline.Get()
            : (wireframe ? skinnedWireframePipeline.Get() : skinnedPipeline.Get()));
        list->SetGraphicsRoot32BitConstant(1, 0, 1);
        UINT boundSpecies = UINT_MAX, boundLod = UINT_MAX;
        for (UINT idx = 0; idx < UINT(skinnedDrawLods.size()); ++idx) {
            const auto [sp, lod] = skinnedDrawLods[idx];
            const auto& lodBuf = skinnedLods[sp][lod];
            if (!lodBuf.count) continue;
            if (sp != boundSpecies || lod != boundLod) {
                list->IASetVertexBuffers(0, 1, &lodBuf.view);
                boundSpecies = sp;
                boundLod = lod;
            }
            list->SetGraphicsRoot32BitConstant(1, idx, 2); // primitiveBase = instance index for t45
            list->DrawInstanced(lodBuf.count, 1, 0, 0);
        }
    }

#include "renderer_snow.inl"
    void uploadGrassInteractors(const Camera& camera, FrameConstants& frame) {
        const auto& settings = camera.settings;
        const bool enabled = settings.grassInteractionEnabled && settings.grassInteractionRadiusM > 0.1 &&
                             settings.grassInteractionStrength > 0.001 && !pendingGrassInteractors.empty();
        if (!enabled) {
            frame.grassInteract[0] = 0.0f;
            frame.grassInteract[1] = float(std::max(0.0, settings.grassInteractionRadiusM));
            frame.grassInteract[2] = float(std::max(0.0, settings.grassInteractionStrength));
            frame.grassInteract[3] = 0.0f;
            frame.grassField[0] = 0.0f;
            return;
        }
        const double maxRange = settings.grassInteractionRadiusM + 6.0;
        const double maxRange2 = maxRange * maxRange;
        std::vector<std::pair<double, std::size_t>> candidates;
        candidates.reserve(pendingGrassInteractors.size());
        for (std::size_t i = 0; i < pendingGrassInteractors.size(); ++i) {
            const auto& item = pendingGrassInteractors[i];
            if (item.radius <= 1e-4 || item.strength <= 1e-4) continue;
            const Vec rel = item.position - camera.eye;
            const double d2 = dot(rel, rel);
            if (d2 <= maxRange2) candidates.emplace_back(d2, i);
        }
        std::sort(candidates.begin(), candidates.end(),
                  [](const auto& a, const auto& b) { return a.first < b.first; });
        const std::size_t count = std::min(candidates.size(), maxGrassInteractors);
        frame.grassInteract[0] = count > 0 ? 1.0f : 0.0f;
        frame.grassInteract[1] = float(settings.grassInteractionRadiusM);
        frame.grassInteract[2] = float(settings.grassInteractionStrength);
        frame.grassInteract[3] = float(count);
        frame.grassField[0] = 0.0f;
        if (count == 0) return;

        std::array<GpuGrassInteractor, maxGrassInteractors> packed{};
        for (std::size_t k = 0; k < count; ++k) {
            const auto& src = pendingGrassInteractors[candidates[k].second];
            const Vec relCur = src.position - camera.eye;
            const Vec relPrev = src.prevPosition - camera.eye;
            auto& dst = packed[k];
            dst.posRadius[0] = float(relCur.x);
            dst.posRadius[1] = float(relCur.y);
            dst.posRadius[2] = float(relCur.z);
            dst.posRadius[3] = float(src.radius);
            dst.prevPosStrength[0] = float(relPrev.x);
            dst.prevPosStrength[1] = float(relPrev.y);
            dst.prevPosStrength[2] = float(relPrev.z);
            dst.prevPosStrength[3] = float(src.strength);
            dst.velPad[0] = float(src.velocity.x);
            dst.velPad[1] = float(src.velocity.y);
            dst.velPad[2] = float(src.velocity.z);
            dst.velPad[3] = 0.0f;
        }
        const UINT64 bytes = UINT64(count * sizeof(GpuGrassInteractor));
        if (!grassInteractorUpload.resource || bytes > grassInteractorUpload.capacity) {
            const UINT64 cap = std::max<UINT64>(UINT64(maxGrassInteractors * sizeof(GpuGrassInteractor)), bytes);
            const auto properties = heap(D3D12_HEAP_TYPE_UPLOAD);
            const auto desc = buffer(cap);
            grassInteractorUpload.resource.Reset();
            require(device->CreateCommittedResource(&properties, D3D12_HEAP_FLAG_NONE, &desc,
                    D3D12_RESOURCE_STATE_GENERIC_READ, nullptr, IID_PPV_ARGS(&grassInteractorUpload.resource)),
                    "Allocate grass interactor upload");
            grassInteractorUpload.capacity = cap;
        }
        void* mapped = nullptr;
        const D3D12_RANGE noReads{0, 0};
        require(grassInteractorUpload.resource->Map(0, &noReads, &mapped), "Map grass interactor upload");
        std::memcpy(mapped, packed.data(), SIZE_T(bytes));
        const D3D12_RANGE written{0, SIZE_T(bytes)};
        grassInteractorUpload.resource->Unmap(0, &written);

        // Aggregate the small actor set into a camera-centered tangent vector field.
        // Grass VS then bilinearly samples current/previous push instead of looping
        // over every interactor for every blade vertex. Vertical attenuation is omitted:
        // grass roots and actor centers are within the same ground-scale band, while
        // the horizontal radius and velocity response remain identical.
        const Vec radial = unit(camera.eye - camera.planetCenter);
        Vec fieldRight = camera.right - radial * dot(camera.right, radial);
        if (length(fieldRight) < 1e-6) {
            const Vec fallbackAxis = std::abs(radial.z) < 0.9 ? Vec{0, 0, 1} : Vec{0, 1, 0};
            fieldRight = unit(cross(fallbackAxis, radial));
        } else {
            fieldRight = unit(fieldRight);
        }
        const Vec fieldForward = cross(radial, fieldRight);
        const double fieldExtent = settings.grassInteractionRadiusM + 10.0;
        const double fieldCellSize = 2.0 * fieldExtent / grassFieldCells;
        grassFieldPixels.assign(grassFieldCells * grassFieldCells * 4, 0.0f);
        std::array<UINT,grassFieldTiles> grassTiles{};
        double minX=fieldExtent,minY=fieldExtent,maxX=-fieldExtent,maxY=-fieldExtent;
        const auto tileAt=[&](double coordinate) {
            return std::clamp(int(std::floor((coordinate+fieldExtent)*(grassFieldTiles/(2*fieldExtent)))),
                              0,int(grassFieldTiles)-1);
        };
        const auto splatGrassField = [&](const Vec& position, const Vec& velocity, float radius,
                                         float strength, bool previous) {
            const double ax = dot(position, fieldRight);
            const double ay = dot(position, fieldForward);
            const double reach=radius+fieldCellSize+.001;
            minX=std::min(minX,ax-reach);
            minY=std::min(minY,ay-reach);
            maxX=std::max(maxX,ax+reach);
            maxY=std::max(maxY,ay+reach);
            const UINT columns=(~0u<<tileAt(ax-reach)) & (~0u>>(31-tileAt(ax+reach)));
            for (int row=tileAt(ay-reach);row<=tileAt(ay+reach);++row) grassTiles[row]|=columns;
            const double vx = dot(velocity, fieldRight);
            const double vy = dot(velocity, fieldForward);
            const int ix0 = std::clamp(static_cast<int>(std::floor((ax - radius + fieldExtent) / fieldCellSize - 0.5)),
                                      0, int(grassFieldCells) - 1);
            const int ix1 = std::clamp(static_cast<int>(std::ceil((ax + radius + fieldExtent) / fieldCellSize - 0.5)),
                                      0, int(grassFieldCells) - 1);
            const int iy0 = std::clamp(static_cast<int>(std::floor((ay - radius + fieldExtent) / fieldCellSize - 0.5)),
                                      0, int(grassFieldCells) - 1);
            const int iy1 = std::clamp(static_cast<int>(std::ceil((ay + radius + fieldExtent) / fieldCellSize - 0.5)),
                                      0, int(grassFieldCells) - 1);
            const UINT component = previous ? 2u : 0u;
            for (int iy = iy0; iy <= iy1; ++iy) {
                const double ny = -fieldExtent + (iy + 0.5) * fieldCellSize;
                for (int ix = ix0; ix <= ix1; ++ix) {
                    const double nx = -fieldExtent + (ix + 0.5) * fieldCellSize;
                    const double dx = nx - ax, dy = ny - ay;
                    const double d2 = dx * dx + dy * dy;
                    if (d2 >= double(radius) * radius) continue;
                    const double d = std::sqrt(d2);
                    const double t = 1.0 - d / radius;
                    const double influence = t * t * (2.0 - t) * strength;
                    double dirX, dirY;
                    if (d > 0.03) {
                        dirX = dx / d;
                        dirY = dy / d;
                    } else {
                        // Matches the stable local diagonal fallback in the original VS.
                        dirX = 0.731;
                        dirY = 0.682;
                    }
                    const double pushX = (dirX * 1.35 + vx * 0.09) * influence;
                    const double pushY = (dirY * 1.35 + vy * 0.09) * influence;
                    float* cell = grassFieldPixels.data() +
                                  ((UINT(iy) * grassFieldCells + UINT(ix)) * 4 + component);
                    cell[0] += float(pushX);
                    cell[1] += float(pushY);
                }
            }
        };
        for (std::size_t k = 0; k < count; ++k) {
            const auto& cur = packed[k];
            const Vec velocity{cur.velPad[0], cur.velPad[1], cur.velPad[2]};
            const float radius = cur.posRadius[3];
            const float strength = cur.prevPosStrength[3];
            splatGrassField(Vec{cur.posRadius[0], cur.posRadius[1], cur.posRadius[2]},
                            velocity, radius, strength, false);
            splatGrassField(Vec{cur.prevPosStrength[0], cur.prevPosStrength[1], cur.prevPosStrength[2]},
                            velocity, radius, strength, true);
        }
        const UINT64 fieldBytes = UINT64(grassFieldPixels.size() * sizeof(float));
        const UINT64 bytesWithTiles=fieldBytes+sizeof(grassTiles);
        if (!grassFieldUpload.resource || bytesWithTiles > grassFieldUpload.capacity) {
            const auto properties = heap(D3D12_HEAP_TYPE_UPLOAD);
            const auto desc = buffer(bytesWithTiles);
            grassFieldUpload.resource.Reset();
            require(device->CreateCommittedResource(&properties, D3D12_HEAP_FLAG_NONE, &desc,
                    D3D12_RESOURCE_STATE_GENERIC_READ, nullptr, IID_PPV_ARGS(&grassFieldUpload.resource)),
                    "Allocate grass interaction field upload");
            grassFieldUpload.capacity = bytesWithTiles;
        }
        void* fieldMapped = nullptr;
        require(grassFieldUpload.resource->Map(0, &noReads, &fieldMapped), "Map grass interaction field");
        std::memcpy(fieldMapped, grassFieldPixels.data(), SIZE_T(fieldBytes));
        std::memcpy(static_cast<std::byte*>(fieldMapped)+fieldBytes,grassTiles.data(),sizeof(grassTiles));
        const D3D12_RANGE fieldWritten{0,SIZE_T(bytesWithTiles)};
        grassFieldUpload.resource->Unmap(0, &fieldWritten);
        frame.grassField[0] = 1.0f;
        frame.grassField[1] = float(fieldExtent);
        frame.grassField[2] = float(fieldCellSize);
        frame.grassField[3] = float(grassFieldCells);
        frame.grassFieldBounds[0]=float(minX);
        frame.grassFieldBounds[1]=float(minY);
        frame.grassFieldBounds[2]=float(maxX);
        frame.grassFieldBounds[3]=float(maxY);
    }

    ComPtr<ID3D12PipelineState> lightingPipeline, tonePipeline, surfacePipeline, depthPipeline, shadowPipeline, wireframePipeline, linePipeline, cloudPipeline;
    SnowField snowField;
    Upload snowPowderMesh;
    ComPtr<ID3D12PipelineState> snowPowderPipeline;
    std::uint64_t snowFieldGeneration{};
    std::size_t snowFrameVertices{};
    std::vector<ComPtr<ID3D12Resource>> inFlightCaptureReads;
    ComPtr<ID3D12PipelineState> skinnedPipeline, skinnedWireframePipeline, skinnedShadowPipeline;
    struct SkinnedLodBuffer {
        ComPtr<ID3D12Resource> resource;
        ComPtr<ID3D12Resource> staging;
        D3D12_VERTEX_BUFFER_VIEW view{};
        UINT count{};
        UINT64 stagingBytes{};
        bool dirty{};
    };
    static constexpr std::size_t maxSkinnedSpecies = 4;
    std::array<std::array<SkinnedLodBuffer, 3>, maxSkinnedSpecies> skinnedLods{};
    bool skinnedCopiesPending{};
    Upload skinnedBoneUpload, skinnedInstanceUpload, grassInteractorUpload, grassFieldUpload;
    std::vector<float> grassFieldPixels;
    std::vector<GrassInteractor> pendingGrassInteractors;
    std::vector<GpuSkinnedInstance> pendingSkinnedInstances;
    std::vector<GpuSkinMatrix> pendingSkinnedBones;
    bool skinnedInstancesDirty{};
    std::vector<std::pair<UINT, UINT>> skinnedDrawLods;
    ComPtr<ID3D12PipelineState> surfaceTransitionPipeline,depthTransitionPipeline,shadowTransitionPipeline;
    ComPtr<ID3D12CommandAllocator> allocator;
    ComPtr<ID3D12GraphicsCommandList> list;
    ComPtr<ID3D12Fence> fence;
    Upload terrain, objects, clipmapLines;
    std::map<Key, TerrainPage> terrainPages;
    std::map<std::uint64_t, TerrainPage> modelPages;
    std::map<Key, TerrainPage> stagedTerrainPages;
    std::vector<TerrainPage> retiringTerrain;
    Clock::time_point terrainFadeStart{};
    unsigned terrainFadeGeneration{};
    bool terrainCopiesPending{};
    bool pagedTerrain{true};
    ComPtr<ID3D12Resource> motion;
    std::array<ComPtr<ID3D12Resource>, 2> taaColor, taaDepth, cloudColor, cloudMetadata;
    ComPtr<ID3D12PipelineState> cloudResolvePipeline, temporalPipeline;
    bool historyValid{};
    unsigned temporalFrame{};
    std::optional<Camera> previousCamera;
    std::array<float, 2> previousJitter{}, previousProjection{};
    Upload previousObjectUpload;
    std::unordered_map<std::uint64_t, std::pair<std::size_t, std::size_t>> prevMotionRanges, nextMotionRanges;
    std::vector<Vec> prevMotionPositions, nextMotionPositions;
    std::vector<std::array<float, 4>> scratchMotionOut;
#if VOXEL_PROFILING
    RendererCpuTiming lastCpuTiming{};
#endif
};

Dx12Renderer::Dx12Renderer(HWND target, bool forceWarp, bool debug, Mode mode)
    : impl_(std::make_unique<Impl>(target, forceWarp, debug, mode)) {}
Dx12Renderer::~Dx12Renderer() = default;
void Dx12Renderer::setEcology(const EcologySnapshot* ecology) { impl_->uploadEcology(ecology); }
void Dx12Renderer::setSkinnedMeshes(const std::array<std::vector<GpuSkinnedVertex>, 3>& lodMeshes, std::uint32_t species) {
    impl_->uploadSkinnedMeshes(lodMeshes, species);
}
void Dx12Renderer::setSkinnedInstances(const std::vector<GpuSkinnedInstance>& instances,
                                       const std::vector<GpuSkinMatrix>& bones) {
    impl_->stageSkinnedInstances(instances, bones);
}
void Dx12Renderer::setGrassInteractors(const std::vector<GrassInteractor>& interactors) {
    impl_->pendingGrassInteractors = interactors;
}
void Dx12Renderer::setCaptureResolution(unsigned width,unsigned height) {
    if (!width || !height || width>8192 || height>8192) throw std::invalid_argument("Invalid capture resolution");
    impl_->captureResolution=std::array<UINT,2>{width,height};
}
std::optional<std::uint32_t> Dx12Renderer::pickEcology(int x, int y) { return impl_->pickEcology(x, y); }
EcologyDrawStats Dx12Renderer::ecologyDrawStats() const { return impl_->ecologyReadStats; }
void Dx12Renderer::setTerrain(const std::vector<Vertex>& terrain) {
    clearTerrain();
    impl_->pagedTerrain = false;
    impl_->upload(impl_->terrain, terrain);
}
bool Dx12Renderer::usingTerrainPages() const { return impl_->pagedTerrain; }
void Dx12Renderer::clearTerrain() {
    impl_->completeFrame();
    impl_->resetHistory();
    impl_->terrainPages.clear();
    impl_->stagedTerrainPages.clear();
    impl_->retiringTerrain.clear();
    impl_->modelPages.clear();
    impl_->terrainCopiesPending = false;
    impl_->pagedTerrain = true;
    impl_->terrain = {};
}
void Dx12Renderer::stageTerrainPage(Key page, Box bounds, const std::vector<GpuVertex>& vertices, bool snow) {
    impl_->completeFrame();
    impl_->pagedTerrain = true;
    auto& entry = impl_->stagedTerrainPages[page];
    impl_->upload(entry.staging, vertices);
    if (snow) {
        entry.snowSource=vertices;
        entry.snowDivisions=unsigned(std::clamp(std::lround(16*gridSpacing(page.densityShift)),2l,16l));
        entry.snowSelectionRevision=0;
        entry.snowMeshRevision=0;
    }
    entry.bounds = bounds;
    entry.dirty = !vertices.empty();
    impl_->terrainCopiesPending |= entry.dirty;
}
bool Dx12Renderer::terrainUploadsReady() const {
    return !impl_->terrainCopiesPending && !(impl_->pendingFrame && impl_->pendingFrame->copiedTerrain);
}
void Dx12Renderer::setResidentTerrainPage(Key page, Box bounds, const std::vector<GpuVertex>& vertices, bool snow) {
    impl_->completeFrame();
    impl_->terrainPages.erase(page);
    if (vertices.empty()) return;
    auto& entry = impl_->terrainPages[page];
    impl_->upload(entry.staging, vertices);
    if (snow) {
        entry.snowSource=vertices;
        entry.snowDivisions=unsigned(std::clamp(std::lround(16*gridSpacing(page.densityShift)),2l,16l));
    }
    entry.bounds = bounds;
    entry.dirty = true;
    impl_->terrainCopiesPending = true;
}
void Dx12Renderer::setResidentModel(std::uint64_t instance, Box bounds, const std::vector<GpuVertex>& vertices) {
    impl_->completeFrame();
    if (vertices.empty()) {
        impl_->modelPages.erase(instance);
        return;
    }
    auto& entry = impl_->modelPages[instance];
#if VOXEL_PROFILING
    entry.profileModel=true;
#endif
    impl_->upload(entry.staging, vertices);
    entry.bounds = bounds;
    entry.dirty = true;
    impl_->terrainCopiesPending = true;
}
bool Dx12Renderer::terrainTransitionActive() const {
    return !impl_->retiringTerrain.empty() && milliseconds(impl_->terrainFadeStart)<terrainTransitionMs;
}
std::size_t Dx12Renderer::terrainTransitionPages() const {
    return terrainTransitionActive()?impl_->retiringTerrain.size():0;
}
void Dx12Renderer::publishTerrainPages(const std::vector<Key>& removals,bool smooth) {
    auto& staged = impl_->stagedTerrainPages;
    if (staged.empty() && removals.empty()) return;
    impl_->completeFrame();
    auto& live=impl_->terrainPages;
    auto& outgoing=impl_->retiringTerrain;
    outgoing.clear();
    constexpr UINT64 overlapBudget=160u*1024u*1024u;
    UINT64 bytes=0;
    const auto size=[&](Key key) -> UINT64 {
        const auto entry=live.find(key);
        return entry!=live.end() ? UINT64(entry->second.staging.count)*sizeof(GpuVertex):0;
    };
    if (smooth && !staged.empty()) {
        for (const auto& [key,page] : staged) bytes+=size(key);
        for (const auto key : removals) bytes+=size(key);
    }
    const bool blend=bytes>0 && bytes<=overlapBudget;
    const unsigned generation=++impl_->terrainFadeGeneration;
    if (blend) outgoing.reserve(staged.size()+removals.size());
    const auto retire=[&](Key key) {
        auto previous=live.extract(key);
        if (blend && previous && previous.mapped().vertices) {
            auto& page=previous.mapped();
            page.fadeGeneration=generation;
            page.outgoing=true;
            outgoing.push_back(std::move(page));
        }
    };
    for (const auto key : removals) retire(key);
    while (!staged.empty()) {
        auto page = staged.extract(staged.begin());
        retire(page.key());
        page.mapped().fadeGeneration=blend?generation:0;
        if (page.mapped().staging.count) live.insert(std::move(page));
    }
    impl_->terrainFadeStart=Clock::now();
}
void Dx12Renderer::setClipmapLines(const std::vector<Vertex>& lines) {
    impl_->completeFrame();
    impl_->upload(impl_->clipmapLines, lines);
}
void Dx12Renderer::setShadowResolution(int resolution) { impl_->setShadowResolution(resolution); }
void Dx12Renderer::resetTemporalHistory() { impl_->resetHistory(); }
#if VOXEL_PROFILING
void Dx12Renderer::describePerfDevice(perf::Header& h) const {
    DXGI_ADAPTER_DESC1 desc{};
    if (impl_->memoryAdapter && SUCCEEDED(impl_->memoryAdapter->GetDesc1(&desc))) {
        WideCharToMultiByte(CP_UTF8,0,desc.Description,-1,h.adapter,sizeof(h.adapter),nullptr,nullptr);
        h.dedicatedBytes=desc.DedicatedVideoMemory;
        h.vendor=desc.VendorId;
        h.device=desc.DeviceId;
    }
}
void Dx12Renderer::setPerfFrame(perf::Frame* frame) { impl_->trace=frame; }
void Dx12Renderer::setTerrainPerfLods(Key page,const TerrainLodHistogram& triangles,bool staged) {
    auto& pages=staged ? impl_->stagedTerrainPages : impl_->terrainPages;
    const auto found=pages.find(page);
    if (found!=pages.end()) found->second.lodTriangles=triangles;
}
void Dx12Renderer::drainPerfFrame() { impl_->completeFrame(); }
#endif
void Dx12Renderer::enableCloudGpuTiming() {
#if VOXEL_PROFILING
    impl_->completeFrame();
    impl_->enableCloudGpuTiming();
#endif
}
void Dx12Renderer::setMaterialEdits(const std::vector<SurfaceMaterialEdit>& edits) {
    for(const auto& edit:edits)if(!std::isfinite(edit.center.x) || !std::isfinite(edit.center.y) || !std::isfinite(edit.center.z) ||
        !std::isfinite(edit.radius) || edit.radius<=0 || edit.layer>=surfaceLayerCount || !std::isfinite(edit.strength) || edit.strength<0 || edit.strength>1)
        throw std::invalid_argument("Invalid volumetric material paint");
    impl_->surfaceEdits=edits;impl_->resetHistory();
}
void Dx12Renderer::setFramePipelining(bool enabled) {
    if (!enabled) impl_->completeFrame();
    impl_->pipelineFrames = enabled;
}
void Dx12Renderer::draw(const Camera& camera, const std::vector<Vertex>& objects, const std::filesystem::path& capture, bool inspectPipeline) {
    impl_->draw(camera, objects, capture, inspectPipeline);
}
RenderDiagnostics Dx12Renderer::diagnostics() const { return impl_->lastDiagnostics; }
float Dx12Renderer::readSceneCenterDepth() { return impl_->readSceneCenterDepth(); }
std::size_t Dx12Renderer::snowDrawVertices() const { return impl_->snowFrameVertices; }
std::size_t Dx12Renderer::snowPowderQuads() const { return impl_->snowPowderMesh.count/6; }
#if VOXEL_PROFILING
CloudGpuTiming Dx12Renderer::cloudGpuTiming() const { return impl_->lastCloudTiming; }
#else
CloudGpuTiming Dx12Renderer::cloudGpuTiming() const { return {}; }
#endif
void Dx12Renderer::prepareCloudWeather(TerrainPreset terrain,std::uint64_t seed) {
    impl_->prepareCloudWeather({terrain,seed});
}
std::optional<CloudWeatherInfo> Dx12Renderer::cloudWeatherInfo(TerrainPreset terrain,std::uint64_t seed) const {
    if (impl_->weatherInstalled!=CloudWeatherKey{terrain,seed}) return {};
    auto info=impl_->weatherInfo;
    info.visibility=impl_->cloudWeatherVisibility();
    return info;
}
#if VOXEL_PROFILING
MaterialGpuTiming Dx12Renderer::materialGpuTiming() const { return impl_->lastMaterialTiming; }
#else
MaterialGpuTiming Dx12Renderer::materialGpuTiming() const { return {}; }
#endif
#if VOXEL_PROFILING
RendererCpuTiming Dx12Renderer::cpuTiming() const { return impl_->lastCpuTiming; }
#else
RendererCpuTiming Dx12Renderer::cpuTiming() const { return {}; }
#endif
GpuMemoryInfo Dx12Renderer::gpuMemoryInfo() const {
    return impl_->ownerMemoryInfo();
}
bool Dx12Renderer::isWarp() const { return impl_->warp; }

}  // namespace voxel
