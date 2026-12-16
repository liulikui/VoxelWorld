#pragma once

#include "voxel_animation.hpp"

#include <string>
#include <vector>

namespace voxel {

struct GlbSkinnedAsset {
    Skeleton skeleton;
    SkinnedMesh mesh;
    std::vector<AnimationClip> clips;
    std::string sourcePath;
};

// Loads a binary glTF 2.0 (.glb) file containing a skinned mesh, skeleton (with inverseBindMatrices),
// embedded PNG/JPEG base-color textures (baked smoothly onto vertices), and all skeletal animation clips.
// Converts glTF +Y-up/-Z-forward into VoxelWorld character-local +X-right/+Y-forward/+Z-up by default.
// Set rotateYaw180=true for glTF assets whose forward direction is +Z (e.g. wolf_mann.glb).
bool loadGlbSkinnedAsset(const std::string& path, GlbSkinnedAsset& outAsset,
                         bool convertYUpToZUp = true, std::string* outError = nullptr,
                         bool rotateYaw180 = false);

}  // namespace voxel
