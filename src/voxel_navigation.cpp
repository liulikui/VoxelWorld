#include "voxel_navigation.hpp"

#include <limits>
#include <queue>
#include <stdexcept>

namespace voxel {
namespace {

constexpr int clusterEdge = 8;
constexpr double infinity = std::numeric_limits<double>::infinity();
constexpr double skin = 0.04;

struct Edge { int target; double cost; };
struct NavNode {
    Vec support;
    int cluster;
    std::vector<Edge> edges;
    bool portal{};
};
using Queue = std::priority_queue<std::pair<double,int>, std::vector<std::pair<double,int>>, std::greater<>>;

} // namespace

struct GroundNavigation::Data {
    struct Column {
        struct Links {
            std::optional<std::uint64_t> neighborRevision;
            std::vector<std::pair<std::size_t,std::size_t>> pairs;
            bool pending{};
        };
        std::vector<Vec> support;
        std::array<Links, 2> links;
        bool pending{};
    };
    struct Cluster {
        std::optional<std::uint64_t> revision;
        std::array<Column, clusterEdge * clusterEdge> columns;
    };

    const World& world;
    NavigationRegion region;
    GroundAgent agent;
    std::array<Vec,3> axes;
    int nx{}, ny{};
    std::vector<Cluster> clusters;
    std::vector<NavNode> graph;
    bool pending{};

    Data(const World& w, NavigationRegion r, GroundAgent a)
        : world(w), region(r), agent(a), axes(frameAt(unit(r.origin))) {
        if (!(r.columns > 0 && r.columns <= 128 && r.rows > 0 && r.rows <= 128 &&
              r.spacing >= 0.125 && r.spacing <= 8 && r.above >= a.height && r.above <= 64 &&
              r.below >= 0 && r.below <= 64 && a.radius > 0 && a.height >= 2 * a.radius && a.height <= 10 &&
              a.maxStep >= 0 && a.maxStep <= 2 && a.minUpDot >= 0 && a.minUpDot <= 1 &&
              length(r.origin) > 1 && length(r.origin) < fieldSideLength / 2))
            throw std::invalid_argument("Invalid ground navigation region or agent");
        nx = (r.columns + clusterEdge - 1) / clusterEdge;
        ny = (r.rows + clusterEdge - 1) / clusterEdge;
        clusters.resize(std::size_t(nx) * ny);
    }

    Vec base(int x, int y) const {
        return region.origin + axes[0] * (x * region.spacing) + axes[1] * (y * region.spacing);
    }

    Shape capsule() const {
        return {ShapeKind::Capsule, {agent.radius, 0, agent.height / 2 - agent.radius}, axes};
    }

    Vec feetToCenter(Vec feet) const { return feet + axes[2] * (agent.height / 2 + skin); }

    Box clusterBounds(int x, int y, int endX, int endY) const {
        const auto first = base(x, y);
        Box box{first, first};
        for (const auto p : {first, base(endX, y), base(x, endY), base(endX, endY)}) {
            for (const auto height : {-region.below, region.above + agent.height + agent.maxStep}) {
                const auto corner = p + axes[2] * height;
                box.lo = min(box.lo, corner);
                box.hi = max(box.hi, corner);
            }
        }
        return box.expanded(splat(agent.radius + region.spacing));
    }

    Column sample(int x, int y) const {
        Column column;
        const Vec ground = base(x, y), up = axes[2];
        const Vec bottom = ground - up * region.below;
        const double stride = std::min(region.spacing, agent.height / 3);
        const auto shape = capsule();
        double height = region.above;
        while (height >= -region.below) {
            const auto hit = world.physics.ray(ground + up * height, bottom);
            if (hit.state == Hit::State::Unresolved) { column.pending = true; break; }
            if (hit.state == Hit::State::Miss) {
                if (!world.terrainSpacingAt(bottom)) column.pending = true;
                break;
            }
            if (!hit.initial) {
                const auto spacing = world.terrainSpacingAt(hit.position);
                const bool coarse = !hit.instance && (!spacing || *spacing > region.spacing * 2);
                if (coarse) column.pending = true;
                if (!coarse && dot(hit.normal, unit(hit.position, up)) >= agent.minUpDot) {
                    const auto center = feetToCenter(hit.position);
                    const auto clearance = world.physics.sweep(shape, center, center);
                    if (clearance.state == Hit::State::Miss) column.support.push_back(hit.position);
                    if (clearance.state == Hit::State::Unresolved) column.pending = true;
                }
                if (!hit.instance) break;
            } else if (!hit.instance) break;
            height = std::min(height, dot(hit.position - ground, up)) - stride;
        }
        return column;
    }

    std::size_t refresh() {
        std::size_t rebuilt = 0;
        for (int cy = 0; cy < ny; ++cy) for (int cx = 0; cx < nx; ++cx) {
            auto& cluster = clusters[std::size_t(cy) * nx + cx];
            const int startX = cx * clusterEdge, startY = cy * clusterEdge;
            const int endX = std::min(startX + clusterEdge, region.columns);
            const int endY = std::min(startY + clusterEdge, region.rows);
            const auto revision = world.collisionRevision(clusterBounds(startX, startY, endX - 1, endY - 1));
            if (cluster.revision == revision) continue;
            for (int y = startY; y < endY; ++y) for (int x = startX; x < endX; ++x)
                cluster.columns[std::size_t(y - startY) * clusterEdge + x - startX] = sample(x, y);
            cluster.revision = revision;
            ++rebuilt;
        }
        if (rebuilt) rebuildGraph();
        return rebuilt;
    }

    std::array<Vec, 4> stepPoints(Vec a, Vec b) const {
        const double rise = dot(b - a, axes[2]);
        const Vec lift = axes[2] * rise;
        return {a, rise > 0 ? a + lift : a, rise < 0 ? b - lift : b, b};
    }

    bool connected(Vec a, Vec b, bool& unresolved) const {
        if (std::abs(dot(b - a, axes[2])) > agent.maxStep) return false;
        const auto shape = capsule();
        const auto points = stepPoints(a, b);
        for (std::size_t i = 1; i < points.size(); ++i) {
            if (length(points[i] - points[i - 1]) < 1e-7) continue;
            const auto hit = world.physics.sweep(shape, feetToCenter(points[i - 1]), feetToCenter(points[i]));
            if (hit.state == Hit::State::Unresolved) unresolved = true;
            if (hit.state != Hit::State::Miss) return false;
        }
        return true;
    }

    void rebuildGraph() {
        graph.clear();
        portalRoutes.clear();
        pending = false;
        std::vector<std::vector<int>> columns(std::size_t(region.columns) * region.rows);
        const auto at = [&](int x, int y) -> std::vector<int>& { return columns[std::size_t(y) * region.columns + x]; };
        const auto clusterId = [&](int x, int y) { return y / clusterEdge * nx + x / clusterEdge; };
        for (int y = 0; y < region.rows; ++y) for (int x = 0; x < region.columns; ++x) {
            const int id = clusterId(x, y);
            auto& column = clusters[id].columns[std::size_t(y % clusterEdge) * clusterEdge + x % clusterEdge];
            pending |= column.pending;
            for (Vec p : column.support) {
                at(x, y).push_back(int(graph.size()));
                graph.push_back({p, id, {}});
            }
            for (int side = 0; side < 2; ++side) {
                const int neighborX = x - (side == 0), neighborY = y - (side == 1);
                if (neighborX < 0 || neighborY < 0) continue;
                auto& links = column.links[side];
                const auto revision = clusters[clusterId(neighborX, neighborY)].revision;
                const auto& here = at(x, y);
                const auto& there = at(neighborX, neighborY);
                if (links.neighborRevision != revision) {
                    links = {};
                    links.neighborRevision = revision;
                    for (std::size_t a = 0; a < here.size(); ++a) for (std::size_t b = 0; b < there.size(); ++b) {
                        if (connected(graph[here[a]].support, graph[there[b]].support, links.pending))
                            links.pairs.emplace_back(a, b);
                    }
                }
                pending |= links.pending;
                for (const auto& [a, b] : links.pairs) {
                    auto& from = graph[here[a]];
                    auto& to = graph[there[b]];
                    const auto delta = to.support - from.support;
                    const double vertical = dot(delta, axes[2]);
                    const double cost = length(delta - axes[2] * vertical) + std::abs(vertical);
                    from.edges.push_back({there[b], cost});
                    to.edges.push_back({here[a], cost});
                    if (from.cluster != to.cluster) from.portal = to.portal = true;
                }
            }
        }
    }

    int nearest(Vec p, bool& unresolved) const {
        int best = -1;
        double distance = infinity;
        for (std::size_t i = 0; i < graph.size(); ++i) {
            const auto delta = graph[i].support - p;
            const double height = dot(delta, axes[2]);
            if (std::abs(height) > agent.maxStep + skin ||
                length(delta - axes[2] * height) > region.spacing * 0.8) continue;
            const double candidate = length(delta);
            if (candidate < distance && connected(p, graph[i].support, unresolved)) {
                best = int(i);
                distance = candidate;
            }
        }
        return best;
    }

    struct LocalSearch {
        std::map<int, double> costs;
        std::map<int, int> previous;
    };
    std::map<int, LocalSearch> portalRoutes;

    LocalSearch localSearch(int source) const {
        LocalSearch local;
        Queue queue;
        local.costs[source] = 0;
        queue.emplace(0, source);
        while (!queue.empty()) {
            const auto [cost, node] = queue.top();
            queue.pop();
            if (cost > local.costs.at(node)) continue;
            for (const auto& edge : graph[node].edges) {
                if (graph[edge.target].cluster != graph[source].cluster) continue;
                const double next = cost + edge.cost;
                auto [it, inserted] = local.costs.try_emplace(edge.target, infinity);
                if (next >= it->second) continue;
                it->second = next;
                local.previous[edge.target] = node;
                queue.emplace(next, edge.target);
            }
        }
        return local;
    }

    NavigationPath search(Vec start, Vec goal) {
        NavigationPath result;
        result.rebuiltClusters = refresh();
        bool unresolved = pending;
        const int source = nearest(start, unresolved), target = nearest(goal, unresolved);
        if (unresolved) result.state = NavigationPath::State::Pending;
        if (source < 0 || target < 0) return result;
        std::vector<double> costs(graph.size(), infinity);
        std::vector<int> parent(graph.size(), -1);
        std::optional<LocalSearch> startRoute;
        const auto routesFrom = [&](int node) -> const LocalSearch& {
            if (!graph[node].portal) {
                if (!startRoute) startRoute = localSearch(node);
                return *startRoute;
            }
            const auto found = portalRoutes.find(node);
            if (found != portalRoutes.end()) return found->second;
            return portalRoutes.emplace(node, localSearch(node)).first->second;
        };
        Queue queue;
        const auto heuristic = [&](int node) { return length(graph[node].support - graph[target].support); };
        costs[source] = 0;
        queue.emplace(heuristic(source), source);
        while (!queue.empty()) {
            const auto [estimate, from] = queue.top();
            queue.pop();
            if (estimate > costs[from] + heuristic(from)) continue;
            ++result.portalsVisited;
            if (from == target) break;
            const auto relax = [&](int to, double weight) {
                const double cost = costs[from] + weight;
                if (cost >= costs[to]) return;
                costs[to] = cost;
                parent[to] = from;
                queue.emplace(cost + heuristic(to), to);
            };
            for (const auto& edge : graph[from].edges)
                if (graph[from].cluster != graph[edge.target].cluster) relax(edge.target, edge.cost);
            const auto& routes = routesFrom(from);
            for (const auto& [to, cost] : routes.costs)
                if (to != from && (graph[to].portal || to == target)) relax(to, cost);
        }
        if (!std::isfinite(costs[target])) return result;
        result.state = NavigationPath::State::Found;
        result.points.push_back(graph[target].support);
        for (int to = target; parent[to] >= 0;) {
            const int from = parent[to];
            if (graph[to].cluster == graph[from].cluster) {
                while (to != from) {
                    to = routesFrom(from).previous.at(to);
                    result.points.push_back(graph[to].support);
                }
            } else {
                to = from;
                result.points.push_back(graph[to].support);
            }
        }
        std::reverse(result.points.begin(), result.points.end());
        result.points.insert(result.points.begin(), start);
        result.points.push_back(goal);
        std::vector<Vec> route{start};
        for (std::size_t i = 1; i < result.points.size(); ++i) for (Vec point : stepPoints(result.points[i-1], result.points[i]))
            if (length(point - route.back()) >= 1e-7) route.push_back(point);
        result.points = std::move(route);
        return result;
    }
};

GroundNavigation::GroundNavigation(const World& world, NavigationRegion region, GroundAgent agent)
    : data_(std::make_unique<Data>(world, region, agent)) {}
GroundNavigation::~GroundNavigation() = default;
NavigationPath GroundNavigation::path(Vec start, Vec goal) { return data_->search(start, goal); }

NavigationRegion navigationRegionBetween(Vec start, Vec goal, double spacing) {
    const auto axes = frameAt(unit(start));
    const auto delta = goal - start;
    const double x = dot(delta, axes[0]), y = dot(delta, axes[1]), height = dot(delta, axes[2]);
    if (!(spacing >= 0.125 && spacing <= 8 && std::abs(x) <= 119 * spacing &&
          std::abs(y) <= 119 * spacing && std::abs(height) <= 61))
        throw std::invalid_argument("Navigation endpoints exceed the local region; adjust spacing or split the route");
    const auto lowerX = std::min(0.0, std::floor(x / spacing)) * spacing;
    const auto lowerY = std::min(0.0, std::floor(y / spacing)) * spacing;
    return {start + axes[0] * (lowerX - 4 * spacing) + axes[1] * (lowerY - 4 * spacing),
            int(std::ceil(std::abs(x) / spacing)) + 9, int(std::ceil(std::abs(y) / spacing)) + 9,
            spacing, std::max(3.0, 3 - height), std::max(8.0, 3 + height)};
}

} // namespace voxel
