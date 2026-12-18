#include "precompiled_shaders.hpp"
#include "shaders.hpp"

#include <d3dcompiler.h>
#include <wrl/client.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

using Microsoft::WRL::ComPtr;

constexpr UINT kCompileFlags =
    D3DCOMPILE_ENABLE_STRICTNESS | D3DCOMPILE_IEEE_STRICTNESS | D3DCOMPILE_OPTIMIZATION_LEVEL3;

struct ShaderSpec {
    const char* entry;
    const char* profile;
};

// Ordered heaviest-first so parallel compilation avoids a long single-shader tail.
constexpr std::array<ShaderSpec, 53> kProductionShaders{{
    {"cloudResolvePS", "ps_5_0"},
    {"cloudPS", "ps_5_0"},
    {"atlasResolvePS", "ps_5_0"},
    {"materialPS", "ps_5_0"},
    {"atlasMaterialPS", "ps_5_0"},
    {"atlasTabiPackCS", "cs_5_0"},
    {"atlasProxyFinishCS", "cs_5_0"},
    {"deferredPS", "ps_5_0"},
    {"modelStudioPS", "ps_5_0"},
    {"atlasEdgesCS", "cs_5_0"},
    {"atlasProxyShapeCS", "cs_5_0"},
    {"atlasFastPackCS", "cs_5_0"},
    {"atlasGapsCS", "cs_5_0"},
    {"stormOpticalCS", "cs_5_0"},
    {"ecologyVS", "vs_5_0"},
    {"temporalPS", "ps_5_0"},
    {"atlasBucketOffsetsCS", "cs_5_0"},
    {"ecologyCullCS", "cs_5_0"},
    {"ecologyDeformCS", "cs_5_0"},
    {"atlasConnectCS", "cs_5_0"},
    {"atlasOrderCS", "cs_5_0"},
    {"shadowVS", "vs_5_0"},
    {"skinnedShadowVS", "vs_5_0"},
    {"atlasSurfaceVS", "vs_5_0"},
    {"surfaceVS", "vs_5_0"},
    {"skinnedSurfaceVS", "vs_5_0"},
    {"renderDebugPS", "ps_5_0"},
    {"snowPowderVS", "vs_5_0"},
    {"snowPowderPS", "ps_5_0"},
    {"ecologyShadowVS", "vs_5_0"},
    {"surfaceTransitionPS", "ps_5_0"},
    {"atlasChooseCS", "cs_5_0"},
    {"skyVS", "vs_5_0"},
    {"surfacePS", "ps_5_0"},
    {"ecologyOverdrawPS", "ps_5_0"},
    {"atlasGridPackCS", "cs_5_0"},
    {"atlasClearCS", "cs_5_0"},
    {"linePS", "ps_5_0"},
    {"ecologyPS", "ps_5_0"},
    {"ecologyOpaquePS", "ps_5_0"},
    {"ecologyDepthPS", "ps_5_0"},
    {"ecologyDepthEqualPS", "ps_5_0"},
    {"atlasCompressCS", "cs_5_0"},
    {"atlasCuckooCS", "cs_5_0"},
    {"surfaceOverdrawPS", "ps_5_0"},
    {"atlasProxyClearCS", "cs_5_0"},
    {"toneMapPS", "ps_5_0"},
    {"atlasVisibilityCS", "cs_5_0"},
    {"ecologyShadowPS", "ps_5_0"},
    {"atlasChartsCS", "cs_5_0"},
    {"atlasSlotClearCS", "cs_5_0"},
    {"atlasBoundsCS", "cs_5_0"},
    {"terrainDepthPS", "ps_5_0"},
}};

std::string hex64(std::uint64_t value) {
    std::ostringstream out;
    out << std::hex << std::setfill('0') << std::setw(16) << value;
    return out.str();
}

bool readFileBytes(const std::filesystem::path& path, std::vector<std::uint8_t>& out) {
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in) return false;
    const auto size = in.tellg();
    if (size <= 0) return false;
    out.resize(static_cast<std::size_t>(size));
    in.seekg(0);
    return static_cast<bool>(in.read(reinterpret_cast<char*>(out.data()), size));
}

void writeFileBytesAtomic(const std::filesystem::path& path, const void* data, std::size_t size) {
    const auto temp = path.string() + ".tmp";
    {
        std::ofstream out(temp, std::ios::binary | std::ios::trunc);
        if (!out) return;
        out.write(static_cast<const char*>(data), static_cast<std::streamsize>(size));
        if (!out) return;
    }
    std::error_code ec;
    std::filesystem::rename(temp, path, ec);
    if (ec) {
        std::filesystem::remove(path, ec);
        std::filesystem::rename(temp, path, ec);
    }
}

}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc < 3) {
            std::cerr << "Usage: voxel_compile_shaders <output.cpp> <cache_dir>\n";
            return 2;
        }
        const std::filesystem::path outputPath = argv[1];
        const std::filesystem::path cacheDir = argv[2];
        std::filesystem::create_directories(outputPath.parent_path());
        std::filesystem::create_directories(cacheDir);

        const std::string_view source(voxel::shaderSource, sizeof(voxel::shaderSource) - 1);
        const std::uint64_t sourceHash = voxel::hashShaderSource(source, kCompileFlags);
        const std::string hashTag = hex64(sourceHash);

        const auto start = std::chrono::steady_clock::now();
        std::vector<std::vector<std::uint8_t>> blobs(kProductionShaders.size());
        std::atomic<std::size_t> nextIndex{0};
        std::atomic<std::size_t> cacheHits{0};
        std::atomic<bool> failed{false};
        std::mutex errorMutex;
        std::string firstError;

        const unsigned hw = std::thread::hardware_concurrency();
        const unsigned workers = std::max(1u, std::min<unsigned>(hw ? hw : 4u, static_cast<unsigned>(kProductionShaders.size())));

        std::vector<std::thread> threads;
        threads.reserve(workers);
        for (unsigned t = 0; t < workers; ++t) {
            threads.emplace_back([&] {
                for (;;) {
                    if (failed.load(std::memory_order_relaxed)) break;
                    const std::size_t i = nextIndex.fetch_add(1, std::memory_order_relaxed);
                    if (i >= kProductionShaders.size()) break;
                    const auto& spec = kProductionShaders[i];
                    const std::filesystem::path cached =
                        cacheDir / (std::string(spec.entry) + "_" + spec.profile + "_" + hashTag + ".cso");
                    if (readFileBytes(cached, blobs[i])) {
                        cacheHits.fetch_add(1, std::memory_order_relaxed);
                        continue;
                    }
                    ComPtr<ID3DBlob> code, message;
                    const HRESULT hr = D3DCompile(source.data(), source.size(), "VoxelWorld", nullptr, nullptr,
                                                  spec.entry, spec.profile, kCompileFlags, 0,
                                                  code.GetAddressOf(), message.GetAddressOf());
                    if (FAILED(hr) || !code) {
                        std::lock_guard<std::mutex> lock(errorMutex);
                        if (firstError.empty()) {
                            std::ostringstream err;
                            err << "Failed to compile " << spec.entry << " (" << spec.profile << ") HRESULT=0x"
                                << std::hex << static_cast<std::uint32_t>(hr);
                            if (message) {
                                err << ":\n" << std::string_view(static_cast<const char*>(message->GetBufferPointer()),
                                                                 message->GetBufferSize());
                            }
                            firstError = err.str();
                        }
                        failed.store(true, std::memory_order_relaxed);
                        break;
                    }
                    const auto* bytes = static_cast<const std::uint8_t*>(code->GetBufferPointer());
                    blobs[i].assign(bytes, bytes + code->GetBufferSize());
                    writeFileBytesAtomic(cached, blobs[i].data(), blobs[i].size());
                }
            });
        }
        for (auto& thread : threads) thread.join();
        if (failed.load()) {
            std::cerr << firstError << '\n';
            return 1;
        }

        // Pack all 8-byte-aligned blobs into a single uint64_t array for fast C++ compilation.
        std::vector<std::uint64_t> words;
        struct EntryRecord {
            const char* entry;
            const char* profile;
            std::size_t wordOffset;
            std::size_t byteSize;
        };
        std::vector<EntryRecord> records;
        records.reserve(kProductionShaders.size());
        std::size_t totalBytes = 0;
        for (std::size_t i = 0; i < kProductionShaders.size(); ++i) {
            const auto& blob = blobs[i];
            const std::size_t wordOffset = words.size();
            const std::size_t wordCount = (blob.size() + 7) / 8;
            words.resize(wordOffset + wordCount, 0);
            if (!blob.empty()) std::memcpy(words.data() + wordOffset, blob.data(), blob.size());
            records.push_back({kProductionShaders[i].entry, kProductionShaders[i].profile, wordOffset, blob.size()});
            totalBytes += blob.size();
        }

        std::string tempPath = outputPath.string() + ".tmp";
        {
            std::ofstream out(tempPath, std::ios::binary | std::ios::trunc);
            out.exceptions(std::ios::badbit | std::ios::failbit);
            out << "// Generated by voxel_compile_shaders. Do not edit.\n"
                << "#include \"precompiled_shaders.hpp\"\n"
                << "#include <cstddef>\n"
                << "#include <cstdint>\n"
                << "#include <string_view>\n\n"
                << "namespace voxel {\nnamespace {\n\n"
                << "constexpr std::uint64_t kShaderPackHash = 0x" << hashTag << "ull;\n\n"
                << "struct ShaderRecord {\n"
                << "    const char* entry;\n"
                << "    const char* profile;\n"
                << "    std::size_t wordOffset;\n"
                << "    std::size_t byteSize;\n"
                << "};\n\n"
                << "constexpr ShaderRecord kShaderRecords[] = {\n";
            for (const auto& rec : records) {
                out << "    {\"" << rec.entry << "\", \"" << rec.profile << "\", "
                    << rec.wordOffset << "u, " << rec.byteSize << "u},\n";
            }
            out << "};\n\n"
                << "const std::uint64_t kShaderData[" << words.size() << "] = {\n";
            char lineBuf[256];
            for (std::size_t i = 0; i < words.size(); i += 8) {
                const std::size_t end = std::min(i + 8, words.size());
                int pos = std::snprintf(lineBuf, sizeof(lineBuf), "    ");
                for (std::size_t j = i; j < end; ++j) {
                    pos += std::snprintf(lineBuf + pos, sizeof(lineBuf) - static_cast<std::size_t>(pos),
                                         "0x%016llxull,", static_cast<unsigned long long>(words[j]));
                }
                lineBuf[pos++] = '\n';
                out.write(lineBuf, pos);
            }
            out << "};\n\n"
                << "}  // namespace\n\n"
                << "PrecompiledShader findPrecompiledShader(std::string_view entry, std::string_view profile, std::uint64_t expectedHash) {\n"
                << "    if (expectedHash != kShaderPackHash) return {};\n"
                << "    for (const auto& record : kShaderRecords) {\n"
                << "        if (entry == record.entry && profile == record.profile) {\n"
                << "            return {static_cast<const void*>(kShaderData + record.wordOffset), record.byteSize};\n"
                << "        }\n"
                << "    }\n"
                << "    return {};\n"
                << "}\n\n"
                << "}  // namespace voxel\n";
        }
        std::error_code ec;
        std::filesystem::rename(tempPath, outputPath, ec);
        if (ec) {
            std::filesystem::remove(outputPath, ec);
            std::filesystem::rename(tempPath, outputPath);
        }
        const double elapsedSec = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        std::cout << "Precompiled " << kProductionShaders.size() << " shaders (" << cacheHits.load()
                  << " cached, " << (kProductionShaders.size() - cacheHits.load()) << " compiled, "
                  << std::fixed << std::setprecision(1) << (totalBytes / 1024.0) << " KiB DXBC) in "
                  << std::setprecision(2) << elapsedSec << " s\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "voxel_compile_shaders error: " << e.what() << '\n';
        return 1;
    }
}
