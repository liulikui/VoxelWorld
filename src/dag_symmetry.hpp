#pragma once

#include <array>
#include <cstdint>

namespace voxel::dag {

using Ref = std::uint32_t;
using Children = std::array<Ref, 8>;
constexpr unsigned transformShift = 24;
constexpr Ref transformBits = Ref(63) << transformShift;
constexpr Ref cubeIndexBits = (Ref(1) << transformShift) - 1;
constexpr unsigned mirrorShift = 27;
constexpr Ref mirrorBits = Ref(7) << mirrorShift;
constexpr Ref indexBits = (Ref(1) << mirrorShift) - 1;

inline unsigned transform(Ref ref) { return (ref & transformBits) >> transformShift; }
inline unsigned mirror(Ref ref) { return (ref & mirrorBits) >> mirrorShift; }
inline Ref withTransform(Ref ref, unsigned orientation) { return ref | (Ref(orientation) << transformShift); }
inline Ref withMirror(Ref ref, unsigned flip) { return ref | (Ref(flip) << mirrorShift); }

// Reduce equivalent edge orientations of a symmetric child to their least mask.
constexpr auto orientations = [] {
    std::array<std::array<std::uint8_t, 8>, 256> table{};
    for (unsigned symmetry = 0; symmetry < table.size(); ++symmetry) {
        for (unsigned flip = 0; flip < 8; ++flip) {
            unsigned best = flip;
            for (unsigned axis = 1; axis < 8; ++axis)
                if ((symmetry & (1u << axis)) && (flip ^ axis) < best) best = flip ^ axis;
            table[symmetry][flip] = std::uint8_t(best);
        }
    }
    return table;
}();

inline Ref reflected(Ref ref, unsigned flip, std::uint8_t symmetries) {
    return withMirror(ref & ~mirrorBits, orientations[symmetries][mirror(ref) ^ flip]);
}

struct Canonical {
    Children children;
    unsigned flip;
    std::uint8_t symmetries;
};

template<class ReflectChild>
Canonical canonicalize(const Children& children, ReflectChild reflectChild) {
    Canonical best{children, 0, 1};
    unsigned equivalents = 1;
    for (unsigned flip = 1; flip < 8; ++flip) {
        const Ref first = reflectChild(children[flip], flip);
        if (first > best.children[0]) continue;
        Children candidate;
        candidate[0] = first;
        for (unsigned i = 1; i < 8; ++i) candidate[i] = reflectChild(children[i ^ flip], flip);
        if (candidate < best.children) {
            best.children = candidate;
            best.flip = flip;
            equivalents = 1u << flip;
        } else if (candidate == best.children) {
            equivalents |= 1u << flip;
        }
    }
    for (unsigned flip = 0; flip < 8; ++flip)
        if (equivalents & (1u << flip)) best.symmetries |= std::uint8_t(1u << (best.flip ^ flip));
    return best;
}

} // namespace voxel::dag
