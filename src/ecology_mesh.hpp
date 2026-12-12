#pragma once

#include "ecology.hpp"
#include "render_coordinates.hpp"

namespace voxel {

struct EcologyMeshRange { std::uint32_t first{}, count{}; };
struct EcologyMeshes {
    std::vector<GpuVertex> vertices;
    std::array<EcologyMeshRange, 2 * plantKinds> ranges;
};
EcologyMeshes makeEcologyMeshes();

} // namespace voxel
