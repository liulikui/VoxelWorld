#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

namespace voxel {

struct PrecompiledShader {
    const void* data{};
    std::size_t size{};
};

inline std::uint64_t hashShaderSource(std::string_view source, std::uint32_t compileFlags) {
    std::uint64_t hash = 14695981039346656037ull;
    for (const unsigned char byte : source) {
        hash ^= byte;
        hash *= 1099511628211ull;
    }
    for (unsigned shift = 0; shift < 32; shift += 8) {
        hash ^= (compileFlags >> shift) & 0xffu;
        hash *= 1099511628211ull;
    }
    return hash;
}

// Looks up an offline-compiled DXBC blob embedded at build time.
// Returns {nullptr, 0} if the embedded pack does not match expectedHash or
// does not contain the requested (entry, profile) pair.
PrecompiledShader findPrecompiledShader(std::string_view entry, std::string_view profile, std::uint64_t expectedHash);

}  // namespace voxel
