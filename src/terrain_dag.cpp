#include "terrain_dag.hpp"

#include <unordered_map>

namespace voxel {

Key TerrainDag::rootKey(int octant) const {
    const int level = gridRootLevel(densityShift_), step = 1 << level;
    return {(octant & 1) ? 0 : -step, (octant & 2) ? 0 : -step,
            (octant & 4) ? 0 : -step, level, densityShift_};
}

Key TerrainDag::childKey(Key parent, int octant) {
    const int level = parent.level - 1, step = 1 << level;
    return {parent.x + (octant & 1) * step, parent.y + ((octant >> 1) & 1) * step,
            parent.z + (octant >> 2) * step, level, parent.densityShift};
}

TerrainDag::TerrainDag(const Layout& layout, const Chunks& live, Chunks& staged,
                       std::size_t& stagedFieldBytes)
    : densityShift_(layoutDensityShift(layout)) {
    struct FieldHash {
        std::size_t operator()(const Storage* field) const { return dagFieldHash(*field); }
    };
    struct FieldEqual {
        bool operator()(const Storage* a, const Storage* b) const { return sameDagField(*a, *b); }
    };
    struct BranchHash {
        std::size_t operator()(const Children& children) const {
            std::size_t hash = 0xcbf29ce484222325ULL;
            for (auto child : children) hash = (hash ^ child) * std::size_t(0x100000001b3ULL);
            return hash;
        }
    };
    std::unordered_map<const Storage*, NodeId, FieldHash, FieldEqual> fieldIds;
    std::unordered_map<Children, NodeId, BranchHash> branchIds;
    const auto internField = [&](const std::shared_ptr<const Storage>& field) {
        const auto [it, inserted] = fieldIds.try_emplace(field.get(), NodeId(fields_.size()));
        if (inserted) {
            fields_.push_back(field);
            fieldBytes_ += field->bytes();
        }
        return it->second;
    };

    // Prefer fields reachable from the live snapshot so unchanged chunk
    // aliases always refer to the same canonical field as the new root.
    for (const auto& [key, chunk] : live) {
        if (layout.find(key) != layout.end() && staged.find(key) == staged.end()) internField(chunk->field);
    }
    const auto liveFieldBytes = fieldBytes_;
    const auto build = [&](const auto& self, Key key) -> NodeId {
        if (const auto it = staged.find(key); it != staged.end()) {
            auto& field = it->second->field;
            const NodeId id = internField(field);
            field = fields_[id];
            return leafTag | id;
        }
        if (layout.find(key) != layout.end()) return leafTag | internField(live.at(key)->field);
        if (!key.level) throw std::logic_error("Incomplete adaptive terrain layout");
        Children children{};
        for (int i = 0; i < 8; ++i) children[i] = self(self, childKey(key, i));
        const auto [it, inserted] = branchIds.try_emplace(children, NodeId(branches_.size()));
        if (inserted) branches_.push_back(children);
        return it->second;
    };
    for (int i = 0; i < 8; ++i) roots_[i] = build(build, rootKey(i));
    stagedFieldBytes = fieldBytes_ - liveFieldBytes;
}

std::size_t TerrainDag::indexBytes() const {
    return sizeof(*this) + branches_.capacity() * sizeof(Children)
        + fields_.capacity() * sizeof(decltype(fields_)::value_type);
}

} // namespace voxel
