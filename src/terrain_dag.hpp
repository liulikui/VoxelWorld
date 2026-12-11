#pragma once

#include "collision.hpp"
#include "dag_symmetry.hpp"

namespace voxel {

// Spatial nodes address immutable sample DAGs. Coordinates and LOD come
// from the traversal path, so identical subtrees can share an ID.
class TerrainDag {
public:
    TerrainDag(const AdaptiveLayout& layout, const Chunks& live, Chunks& staged,
               std::size_t& stagedFieldBytes, DagEncoding encoding = DagEncoding::Svdag);
    std::size_t fieldBytes() const { return fieldBytes_; }
    std::size_t indexBytes() const;
    std::size_t branchCount() const { return branches_.size(); }

    template<class Visit>
    void trace(Vec from, Vec to, Vec pad, Visit visit, const double* cutoff = nullptr) const {
        const Vec delta = to - from;
        const int nearOctant = cutoff ? int(delta.x < 0) + 2 * int(delta.y < 0) + 4 * int(delta.z < 0) : 0;
        const auto descend = [&](const auto& self, Key key, NodeId node, unsigned flip) -> void {
            double first = 0, last = cutoff ? *cutoff : 1;
            if (!clip(bounds(key).expanded(pad), from, delta, first, last)) return;
            if (node & leafTag) {
                visit(key, *fields_[node & dag::indexBits]);
                return;
            }
            flip ^= dag::mirror(node);
            for (int order = 0; order < 8; ++order) {
                const int i = order ^ nearOctant;
                self(self, childKey(key, i), branches_[node & dag::indexBits][i ^ flip], flip);
            }
        };
        for (int order = 0; order < 8; ++order) {
            const int i = order ^ nearOctant;
            descend(descend, rootKey(i), roots_[i], 0);
        }
    }

private:
    using NodeId = std::uint32_t;
    using Children = std::array<NodeId, 8>;
    static constexpr NodeId leafTag = NodeId(1) << 31;
    Key rootKey(int octant) const;
    static Key childKey(Key parent, int octant);

    int densityShift_;
    Children roots_{};
    std::vector<Children> branches_;
    std::vector<std::shared_ptr<const Storage>> fields_;
    std::size_t fieldBytes_{};
};

} // namespace voxel
