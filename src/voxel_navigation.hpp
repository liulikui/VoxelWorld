#pragma once

#include "world.hpp"

namespace voxel {

struct NavigationRegion {
    Vec origin; // Tangent-plane origin at the foot level, in planet coordinates.
    int columns{}, rows{};
    double spacing{0.75}, below{3}, above{8};
};

struct GroundAgent {
    double radius{0.25}, height{1.4}, maxStep{0.4}, minUpDot{0.7};
};

NavigationRegion navigationRegionBetween(Vec start, Vec goal, double spacing = 0.75);

struct NavigationPath {
    enum class State { Found, NoPath, Pending };
    State state{State::NoPath};
    std::vector<Vec> points;
    std::size_t rebuiltClusters{}, portalsVisited{};
};

class GroundNavigation {
public:
    GroundNavigation(const World& world, NavigationRegion region, GroundAgent agent = {});
    ~GroundNavigation();

    NavigationPath path(Vec start, Vec goal);

private:
    struct Data;
    std::unique_ptr<Data> data_;
};

} // namespace voxel
