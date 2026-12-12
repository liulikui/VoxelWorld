#pragma once

#include "ecology.hpp"

namespace voxel {

constexpr int ecologyShadowBinsPerAxis = 128;
constexpr double ecologyShadowBinSize = 18;
constexpr float ecologyShadowNear = 105;
constexpr float ecologyShadowFar = 1060;

struct EcologyShadowProxy {
    float projected[3], radius;
    float transition, from, to, opacity;
};
struct EcologyShadowBin { std::uint32_t offset{}, count{}; };

struct EcologyShadowField {
    Vec origin;
    std::array<Vec,3> axes;
    std::vector<EcologyShadowProxy> proxies;
    std::vector<EcologyShadowBin> bins;
    std::vector<std::uint32_t> indices;
};

bool ecologyDistanceCaster(const EcologyGpuInstance& instance);
EcologyShadowField makeEcologyShadowField(const std::vector<EcologyGpuInstance>& instances, Vec origin, Vec sun);

} // namespace voxel
