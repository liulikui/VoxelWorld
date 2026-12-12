#include "voxel_navigation.hpp"

#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace voxel;

namespace {

void check(bool condition, const char* what) {
    if (!condition) throw std::runtime_error(what);
}

void contact(const Hit& hit, InstanceId id, const char* what) {
    if (hit.state != Hit::State::Contact || hit.instance != id) {
        std::cerr << "state=" << int(hit.state) << " instance=" << hit.instance << " fraction=" << hit.fraction << '\n';
        throw std::runtime_error(what);
    }
}

} // namespace

int main(int argc, char** argv) {
    try {
        if (argc != 3) throw std::invalid_argument("Expected bridge and doorway OBJ paths");
        const auto bridge = ModelAsset::loadObj(argv[1], 0.0625, 0.25);
        const auto doorway = ModelAsset::loadObj(argv[2], 0.0625, 0.125);
        const Planet mars(42, TerrainPreset::Mars);
        const Vec ground = mars.surface(unit(Vec{1, 1, 1}));
        const auto frame = frameAt(unit(ground));
        const ModelTransform pose{ground + frame[2] * 3, frame, 1};
        const auto at = [&](Vec local) { return pose.point(local); };
        const auto posed = [&](Vec offset) { return ModelTransform{at(offset), frame, 1}; };
        World world(mars, Method::Dag, false, 0.0625);
        world.setClipmapEnabled(false);
        world.setLod0Cells(64);
        ModelInstances instances{{17, bridge, pose}, {21, doorway, posed({0, 4, 0})}};
        world.setModelInstances(instances);
        world.update({ground}, true);
        check(!world.modelsPending() && world.models()->instances().size() == 2, "publish instances with terrain");
        check(world.models()->instances()[0].voxels &&
              world.models()->instances()[0].voxels->spacing == 0.0625, "load finest model LOD");

        const auto ray = [&](Vec from, Vec to) { return world.physics.ray(at(from), at(to)); };
        contact(ray({0,0,4}, {0,0,-0.2}), 17, "ray gets the visible deck");
        contact(ray({0,0,1.5}, {0,0,-0.2}), 17, "ray gets the surface below the deck");
        contact(ray({-0.4,0,0.15}, {0.4,0,0.15}), 17, "ray reports an initial solid overlap");
        check(ray({0,3,1}, {0,5,1}).state == Hit::State::Miss, "open doorway is traversable");
        contact(ray({1,3,1}, {1,5,1}), 21, "doorframe ray returns separate model ID");
        for (const auto kind : {ShapeKind::Sphere, ShapeKind::Capsule, ShapeKind::Box}) {
            const Shape shape{kind, {0.16, 0.16, 0.21}, frame};
            contact(world.physics.sweep(shape, at({0,0,4}), at({0,0,2.2})), 17, "shape hits deck");
            contact(world.physics.sweep(shape, at({1,3,1}), at({1,5,1})), 21, "shape hits doorframe");
            check(world.physics.sweep(shape, at({0,3,1}), at({0,5,1})).state == Hit::State::Miss,
                  "shape fits through the door");
        }

        GroundNavigation nav(world, {at({-2.5,-0.5,0}), 11, 3, 0.5, 0.5, 4.6});
        const auto lower = nav.path(at({-2.5,0,0.3}), at({2.5,0,0.3}));
        check(lower.state == NavigationPath::State::Found && lower.portalsVisited >= 2 && lower.points.size() >= 11,
              "HPA* crosses a cluster boundary below the deck");
        const auto upper = nav.path(at({-2.5,0,2.7}), at({2.5,0,2.7}));
        check(upper.state == NavigationPath::State::Found && !upper.rebuiltClusters, "upper route reuses clusters");
        check(dot(upper.points.front() - lower.points.front(), frame[2]) > 2, "two independent walking layers");
        const auto crossed = nav.path(at({-2.5,0,0.3}), at({2.5,0,2.7}));
        check(crossed.state == NavigationPath::State::NoPath, "upper and lower layers have no link in the tested area");

        world.update({mars.surface(unit(at({34,0,0})))}, true);
        const auto coarse = world.models()->instances()[0].voxels;
        check(coarse && coarse->spacing > 0.0625, "terrain demand selects a coarser model LOD");
        contact(ray({0,0,4}, {0,0,1.2}), 17, "coarse LOD preserves model ID");
        world.update({mars.surface(unit(at({4096,0,0})))}, true);
        check(!world.models()->instances()[0].voxels, "release model voxels outside the terrain demand");
        const auto missing = ray({0,0,4}, {0,0,2});
        check(missing.state == Hit::State::Unresolved && missing.instance == 17, "unloaded model is not free space");
        check(nav.path(at({-2.5,0,0.3}), at({2.5,0,0.3})).state == NavigationPath::State::Pending,
              "unloaded navigation reports pending data");

        instances[0].transform = posed({0,0,0.4});
        world.setModelInstances(instances);
        check(world.requestUpdate({ground}, true, ground + frame[2] * 3), "start asynchronous publish");
        instances[0].transform = posed({0,0,0.8});
        world.setModelInstances(instances);
        while (world.updatePending()) world.pollUpdate();
        world.update({ground}, true);
        contact(ray({0,0,4}, {0,0,1.2}), 17, "asynchronous scene edit preserves ID");
        check(dot(ray({0,0,4}, {0,0,1.2}).position - pose.position, frame[2]) > 3.3, "latest transform wins");
        const auto changed = nav.path(at({-2.5,0,1.1}), at({2.5,0,1.1}));
        check(changed.state == NavigationPath::State::Found && changed.rebuiltClusters > 0, "resample affected navigation tiles after edit");

        instances.erase(instances.begin());
        world.setModelInstances(instances);
        world.update({ground}, true);
        check(ray({0,0,4}, {0,0,2}).state == Hit::State::Miss, "removed model collision is retired");
        const auto scene = std::filesystem::current_path() / "model-navigation-test.vmodels";
        saveModelScene(scene, instances);
        saveModelScene(scene, instances);
        const auto restored = loadModelScene(scene);
        std::filesystem::remove(scene);
        check(restored.size() == 1 && restored.front().id == 21 &&
              length(restored.front().transform.position - instances.front().transform.position) < 1e-8,
              "scene save and load preserve model ID and transform");
        std::cout << std::setprecision(17) << "Mars bridge fixture:";
        for (const auto v : {pose.position, frame[0], frame[1], frame[2], at({-2.5,0,0.3}), at({2.5,0,0.3})})
            std::cout << ' ' << v.x << ',' << v.y << ',' << v.z;
        std::cout << '\n';
        std::cout << "Model voxel LOD, stream residency, stable IDs, scene edits and layered HPA* passed.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
