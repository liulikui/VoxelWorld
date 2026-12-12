#pragma once

#include "dag_symmetry.hpp"

namespace voxel::dag {

// Coordinate transforms from a referenced cube to the stored cube. IDs 0..7
// are the original axis flips. Composition applies the right operand first.
struct CubeTransforms {
    std::array<std::array<std::uint8_t, 8>, 48> octant{};
    std::array<std::array<std::uint8_t, 48>, 48> compose{};
    std::array<std::uint8_t, 48> inverse{};

    CubeTransforms() {
        constexpr unsigned axes[6][3]{{0,1,2},{0,2,1},{1,0,2},{1,2,0},{2,0,1},{2,1,0}};
        for (unsigned a = 0; a < 48; ++a) for (unsigned i = 0; i < 8; ++i) {
            unsigned result = 0;
            for (unsigned j = 0; j < 3; ++j) result |= ((i >> axes[a / 8][j]) & 1u) << j;
            octant[a][i] = std::uint8_t(result ^ (a & 7));
        }
        for (unsigned a = 0; a < 48; ++a) for (unsigned b = 0; b < 48; ++b) {
            unsigned perm = 0;
            for (; perm < 6; ++perm) {
                unsigned j = 0;
                for (; j < 3; ++j) if (axes[perm][j] != axes[b / 8][axes[a / 8][j]]) break;
                if (j == 3) break;
            }
            compose[a][b] = std::uint8_t(perm * 8 + octant[a][b & 7]);
            if (compose[a][b] == 0) inverse[a] = std::uint8_t(b);
        }
    }
};

inline const CubeTransforms cube;
using CubeSymmetries = std::uint64_t;
constexpr CubeSymmetries allCubeSymmetries = (CubeSymmetries(1) << 48) - 1;

inline Ref reoriented(Ref ref, unsigned fromNewToOld, CubeSymmetries symmetries) {
    const Ref identity = ref & ~transformBits;
    if (symmetries == allCubeSymmetries) return identity;
    const auto group = cube.compose[transform(ref)][fromNewToOld];
    unsigned least = group;
    if (symmetries != 1) for (unsigned i = 1; i < 48 && least; ++i)
        if ((symmetries & (CubeSymmetries(1) << i)) && cube.compose[i][group] < least)
            least = cube.compose[i][group];
    return withTransform(identity, least);
}

struct CanonicalCube {
    Children children;
    unsigned orientation;
    CubeSymmetries symmetries;
};

template<class TransformChild>
CanonicalCube canonicalCube(const Children& children, TransformChild transformChild) {
    CanonicalCube best{children, 0, 1};
    CubeSymmetries equivalent = 1;
    for (unsigned orientation = 1; orientation < 48; ++orientation) {
        const auto inverse = cube.inverse[orientation];
        const auto& indices = cube.octant[inverse];
        const Ref first = transformChild(children[indices[0]], inverse);
        if (first > best.children[0]) continue;
        Children candidate;
        candidate[0] = first;
        for (unsigned i = 1; i < 8; ++i) candidate[i] = transformChild(children[indices[i]], inverse);
        if (candidate < best.children) {
            best.children = candidate;
            best.orientation = orientation;
            equivalent = CubeSymmetries(1) << orientation;
        } else if (candidate == best.children) equivalent |= CubeSymmetries(1) << orientation;
    }
    if (equivalent == allCubeSymmetries) best.symmetries = equivalent;
    else if (equivalent != (CubeSymmetries(1) << best.orientation)) {
        const auto inverseBest = cube.inverse[best.orientation];
        for (unsigned i = 0; i < 48; ++i)
            if (equivalent & (CubeSymmetries(1) << i))
                best.symmetries |= CubeSymmetries(1) << cube.compose[i][inverseBest];
    }
    return best;
}

} // namespace voxel::dag
