#include "terrain.hpp"

#include <openvdb/openvdb.h>

#include <cstring>
#include <stdexcept>
#include <unordered_map>

namespace voxel {

std::array<float, 8> Storage::corners(Key index) const {
    std::array<float, 8> result{};
    for (int i = 0; i < 8; ++i) {
        result[i] = get(index.x + (i & 1), index.y + ((i >> 1) & 1), index.z + (i >> 2));
    }
    return result;
}

namespace {

class Constant final : public Storage {
public:
    explicit Constant(float value) : value_(value) {}
    float get(int, int, int) const override { return value_; }
    std::array<float, 8> corners(Key) const override { std::array<float, 8> r; r.fill(value_); return r; }
    std::size_t bytes() const override { return sizeof(*this); }
    float value() const { return value_; }
private:
    float value_;
};

std::size_t linear(int n, int x, int y, int z) {
    return (std::size_t(z) * n + y) * n + x;
}

class Dense final : public Storage {
public:
    Dense(int count, const std::vector<float>& values, bool morton)
        : count_(count), tiles_((count + 3) / 4), morton_(morton) {
        if (!morton_) {
            values_ = values;
            return;
        }
        values_.resize(std::size_t(tiles_) * tiles_ * tiles_ * 64);
        for (int z = 0; z < count_; ++z) for (int y = 0; y < count_; ++y) {
            for (int x = 0; x < count_; ++x) values_[index(x, y, z)] = values[linear(count_, x, y, z)];
        }
    }
    float get(int x, int y, int z) const override { return values_[index(x, y, z)]; }
    std::array<float, 8> corners(Key p) const override {
        if (!morton_) {
            const auto first = linear(count_, p.x, p.y, p.z);
            const auto nextZ = first + std::size_t(count_) * count_;
            return {values_[first], values_[first + 1], values_[first + count_], values_[first + count_ + 1],
                    values_[nextZ], values_[nextZ + 1], values_[nextZ + count_], values_[nextZ + count_ + 1]};
        }
        if (((p.x | p.y | p.z) & 1) == 0) {
            const auto start = index(p.x, p.y, p.z);
            std::array<float, 8> result;
            std::copy_n(values_.data() + start, 8, result.data());
            return result;
        }
        return Storage::corners(p);
    }
    std::size_t bytes() const override { return sizeof(*this) + values_.capacity() * sizeof(float); }
private:
    std::size_t index(int x, int y, int z) const {
        if (!morton_) return linear(count_, x, y, z);
        const int offset = (x & 1) | ((y & 1) << 1) | ((z & 1) << 2)
                         | ((x & 2) << 2) | ((y & 2) << 3) | ((z & 2) << 4);
        return linear(tiles_, x >> 2, y >> 2, z >> 2) * 64 + offset;
    }
    int count_, tiles_;
    bool morton_;
    std::vector<float> values_;
};

using NodeId = std::uint32_t;
using Children = std::array<NodeId, 8>;

std::uint32_t floatBits(float value) {
    if (value == 0) value = 0;
    std::uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    return bits;
}

std::size_t appendHash(std::size_t hash, std::uint32_t word) {
    return (hash ^ word) * std::size_t(0x100000001b3ULL);
}

struct ChildrenHash {
    std::size_t operator()(const Children& children) const {
        std::size_t h = 0xcbf29ce484222325ULL;
        for (NodeId child : children) h = appendHash(h, child);
        return h;
    }
};

class HashDag final : public Storage {
public:
    HashDag(int count, const std::vector<float>& values) {
        while (size_ < count) size_ *= 2;
        std::unordered_map<std::uint32_t, NodeId> uniformIds;
        std::unordered_map<Children, NodeId, ChildrenHash> branches, tiles;
        const auto uniform = [&](std::uint32_t bits) {
            const auto [it, inserted] = uniformIds.try_emplace(bits, uniformTag | NodeId(uniform_.size()));
            if (inserted) {
                uniform_.push_back(bits);
                hash_ = appendHash(hash_, bits);
            }
            return it->second;
        };
        const auto intern = [&](auto& ids, auto& nodes, const Children& words, NodeId tag) {
            const auto [it, inserted] = ids.try_emplace(words, tag | NodeId(nodes.size()));
            if (inserted) {
                nodes.push_back(words);
                for (const auto word : words) hash_ = appendHash(hash_, word);
            }
            return it->second;
        };
        const auto backgroundBits = floatBits(background);
        const NodeId outside = uniform(backgroundBits);
        const auto build = [&](const auto& self, int x, int y, int z, int size) -> NodeId {
            if (x >= count || y >= count || z >= count) return outside;
            if (size == 1) return uniform(floatBits(values[linear(count, x, y, z)]));
            Children words{};
            const int half = size / 2;
            if (size == 2) {
                // Retain exact bits in an aligned 2^3 sample tile. Common tiles
                // share an ID without interning each individual float.
                for (int i = 0; i < 8; ++i) {
                    const int sx = x + (i & 1), sy = y + ((i >> 1) & 1), sz = z + (i >> 2);
                    words[i] = sx < count && sy < count && sz < count
                        ? floatBits(values[linear(count, sx, sy, sz)]) : backgroundBits;
                }
                if (identical(words)) return uniform(words[0]);
                return intern(tiles, tiles_, words, tileTag);
            }
            for (int i = 0; i < 8; ++i) {
                words[i] = self(self, x + (i & 1) * half, y + ((i >> 1) & 1) * half,
                                z + (i >> 2) * half, half);
            }
            if ((words[0] & uniformTag) && identical(words)) return words[0];
            return intern(branches, branches_, words, 0);
        };
        root_ = build(build, 0, 0, 0, size_);
        hash_ = appendHash(appendHash(hash_, root_), size_);
        branches_.shrink_to_fit();
        tiles_.shrink_to_fit();
        uniform_.shrink_to_fit();
    }

    float get(int x, int y, int z) const override { return sample(root_, size_ / 2, {x, y, z}); }

    std::array<float, 8> corners(Key p) const override {
        const int differing = (p.x ^ (p.x + 1)) | (p.y ^ (p.y + 1)) | (p.z ^ (p.z + 1));
        NodeId node = root_;
        int bit = size_ / 2;
        for (; bit > differing && !(node & tags); bit /= 2) node = branches_[node][octant(bit, p)];
        std::array<float, 8> result;
        if (node & uniformTag) {
            result.fill(fromBits(uniform_[node & ~tags]));
        } else if (node & tileTag) {
            const auto& tile = tiles_[node & ~tags];
            std::memcpy(result.data(), tile.data(), sizeof(tile));
        } else {
            for (int i = 0; i < 8; ++i) {
                result[i] = sample(node, bit, {p.x + (i & 1), p.y + ((i >> 1) & 1), p.z + (i >> 2)});
            }
        }
        return result;
    }

    std::size_t bytes() const override {
        return sizeof(*this) + (branches_.capacity() + tiles_.capacity()) * sizeof(Children)
            + uniform_.capacity() * sizeof(std::uint32_t);
    }
    std::size_t hash() const { return hash_; }
    bool equals(const HashDag& other) const {
        return root_ == other.root_ && size_ == other.size_ && branches_ == other.branches_ &&
            tiles_ == other.tiles_ && uniform_ == other.uniform_;
    }

private:
    static bool identical(const Children& words) {
        return std::all_of(words.begin() + 1, words.end(), [&](auto word) { return word == words[0]; });
    }
    static float fromBits(std::uint32_t bits) {
        float value;
        std::memcpy(&value, &bits, sizeof(value));
        return value;
    }
    static int octant(int bit, Key p) {
        return ((p.x & bit) != 0) | (((p.y & bit) != 0) << 1) | (((p.z & bit) != 0) << 2);
    }
    float sample(NodeId node, int bit, Key p) const {
        for (; !(node & tags); bit /= 2) node = branches_[node][octant(bit, p)];
        if (node & uniformTag) return fromBits(uniform_[node & ~tags]);
        return fromBits(tiles_[node & ~tags][octant(1, p)]);
    }

    static constexpr NodeId uniformTag = NodeId(1) << 31;
    static constexpr NodeId tileTag = NodeId(1) << 30;
    static constexpr NodeId tags = uniformTag | tileTag;
    std::vector<Children> branches_, tiles_;
    std::vector<std::uint32_t> uniform_;
    std::size_t hash_{0xcbf29ce484222325ULL};
    NodeId root_{};
    int size_{1};
};

using ChunkGrid = openvdb::Grid<openvdb::tree::Tree4<float, 3, 2, 2>::Type>;

class Vdb final : public Storage {
public:
    Vdb(int count, const std::vector<float>& values, double spacing, Vec origin)
        : grid_(ChunkGrid::create(background)) {
        auto transform = openvdb::math::Transform::createLinearTransform(spacing);
        transform->postTranslate(openvdb::Vec3d(origin.x, origin.y, origin.z));
        grid_->setTransform(transform);
        {
            auto access = grid_->getAccessor();
            for (int z = 0; z < count; ++z) for (int y = 0; y < count; ++y) {
                for (int x = 0; x < count; ++x) {
                    const float value = values[linear(count, x, y, z)];
                    if (value == background) continue;
                    if (value == -background) access.setValueOff(openvdb::Coord(x, y, z), value);
                    else access.setValue(openvdb::Coord(x, y, z), value);
                }
            }
        }
        grid_->tree().prune();
        access_ = std::make_unique<ChunkGrid::ConstAccessor>(grid_->getConstAccessor());
    }
    float get(int x, int y, int z) const override { return access_->getValue(openvdb::Coord(x, y, z)); }
    std::array<float, 8> corners(Key p) const override {
        using Leaf = ChunkGrid::TreeType::LeafNodeType;
        if (p.x % Leaf::DIM != Leaf::DIM - 1 && p.y % Leaf::DIM != Leaf::DIM - 1 && p.z % Leaf::DIM != Leaf::DIM - 1) {
            if (const auto* leaf = access_->probeConstLeaf(openvdb::Coord(p.x, p.y, p.z))) {
                std::array<float, 8> result;
                const auto first = Leaf::coordToOffset(openvdb::Coord(p.x, p.y, p.z));
                for (int i = 0; i < 8; ++i) {
                    result[i] = leaf->getValue(first + (i & 1) * Leaf::DIM * Leaf::DIM +
                                               ((i >> 1) & 1) * Leaf::DIM + (i >> 2));
                }
                return result;
            }
        }
        return Storage::corners(p);
    }
    std::size_t bytes() const override { return sizeof(*this) + sizeof(*access_) + grid_->memUsage(); }
private:
    ChunkGrid::Ptr grid_;
    std::unique_ptr<ChunkGrid::ConstAccessor> access_;
};

}  // namespace

std::size_t dagFieldHash(const Storage& field) {
    if (const auto* value = dynamic_cast<const Constant*>(&field)) return floatBits(value->value());
    return dynamic_cast<const HashDag&>(field).hash();
}

bool sameDagField(const Storage& a, const Storage& b) {
    if (&a == &b) return true;
    if (const auto* value = dynamic_cast<const Constant*>(&a)) {
        const auto* other = dynamic_cast<const Constant*>(&b);
        return other && floatBits(value->value()) == floatBits(other->value());
    }
    const auto* other = dynamic_cast<const HashDag*>(&b);
    return other && dynamic_cast<const HashDag&>(a).equals(*other);
}

std::unique_ptr<Storage> makeStorage(Method method, int count, const std::vector<float>& values,
                                     bool morton, double spacing, Vec origin) {
    if (!values.empty() && std::all_of(values.begin(), values.end(), [&](float v) { return v == values.front(); }))
        return std::make_unique<Constant>(values.front());
    switch (method) {
        case Method::Mesh: return std::make_unique<Dense>(count, values, false);
        case Method::Grid: return std::make_unique<Dense>(count, values, morton);
        case Method::Dag: return std::make_unique<HashDag>(count, values);
        case Method::Vdb: {
            static const bool initialized = [] { openvdb::initialize(); return true; }();
            (void)initialized;
            return std::make_unique<Vdb>(count, values, spacing, origin);
        }
    }
    throw std::invalid_argument("Unknown terrain storage");
}

}  // namespace voxel
