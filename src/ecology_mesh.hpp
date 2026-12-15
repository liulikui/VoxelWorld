#pragma once

#include "ecology.hpp"
#include "voxel_models.hpp"

namespace voxel {

enum class EcologySurface : std::uint32_t {
    Flat, Bark, BirchBark, Rock, Count
};

struct EcologyVertex {
    float position[3], normal[3];
    float uv[2];
    std::uint32_t color, surfaceAndPivot;
};
static_assert(sizeof(EcologyVertex) == 40);

struct EcologyPivot {
    float center[3], response;
    std::uint32_t parent;
    float phase, flutter;
    std::uint32_t level{};
};
static_assert(sizeof(EcologyPivot) == 32);

struct EcologyMeshRange { std::uint32_t first{}, count{}; };
struct EcologyMeshes {
    std::vector<EcologyVertex> vertices;
    std::vector<EcologyPivot> pivots;
    std::array<EcologyMeshRange, ecologyTiers * plantKinds> ranges;
};
EcologyMeshes makeEcologyMeshes();
EcologyMeshes makeEcologyMesh(PlantKind kind, unsigned tier);
EcologyMeshes makeEcologyImpostorMesh(PlantKind kind);
std::shared_ptr<const ModelAsset> makeEcologyCollisionAsset(PlantKind kind, double finest = 0, double coarsest = 0);
ModelTransform ecologyModelTransform(const EcologyGpuInstance& instance);

struct EcologyTextureLevel { unsigned edge; std::vector<std::uint8_t> pixels; };
// 5 seamless PBR slices: 0=Bark, 1=BirchBark, 2=Rock, 3=Foliage (leaves), 4=Grass (blades).
constexpr unsigned ecologyPbrSlices = 5;
using EcologyTextures = std::array<std::vector<EcologyTextureLevel>, ecologyPbrSlices>;
struct EcologyPbrSet {
    EcologyTextures albedo; // RGB = seamless albedo, A = 255
    EcologyTextures pbr;    // RG = tangent normal XY, B = roughness, A = AO
};
EcologyTextures makeEcologyTextures();
EcologyPbrSet makeEcologyPbrSet();

} // namespace voxel
