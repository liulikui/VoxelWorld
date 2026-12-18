#include "ecology_shadow.hpp"

namespace voxel {
namespace {
constexpr double proxyPadding = 2.7;
constexpr double casterRange = 1310;

Vec location(const EcologyGpuInstance& item) {
    return {double(item.hi[0]) + item.lo[0], double(item.hi[1]) + item.lo[1], double(item.hi[2]) + item.lo[2]};
}

int binCoordinate(double value) {
    return int(std::floor(value / ecologyShadowBinSize)) + ecologyShadowBinsPerAxis / 2;
}
}

bool ecologyDistanceCaster(const EcologyGpuInstance& item) {
    if (ecologyDistantPine(item)) return false;
    const auto kind = PlantKind(item.kind);
    return (kind >= PlantKind::Shrub && kind <= PlantKind::BerryShrub) || ecologyTree(kind) ||
           (kind == PlantKind::Boulder && item.scale > .98f);
}

EcologyShadowField makeEcologyShadowField(const std::vector<EcologyGpuInstance>& instances, Vec origin, Vec sun) {
    EcologyShadowField field{};
    field.origin = origin;
    const Vec light = unit(sun);
    const Vec right = unit(cross(std::abs(light.z) < .95 ? Vec{0,0,1} : Vec{0,1,0}, light));
    field.axes = {right, cross(light,right), light};
    constexpr int edge = ecologyShadowBinsPerAxis;
    field.bins.resize(edge * edge);
    const auto append = [&](Vec offset, double radius, double opacity, const EcologyGpuInstance& item) {
        const auto& axes = field.axes;
        const auto x = dot(offset,axes[0]), y = dot(offset,axes[1]), z = dot(offset,axes[2]);
        const auto pad = radius + proxyPadding;
        if (binCoordinate(x + pad) < 0 || binCoordinate(x - pad) >= edge ||
            binCoordinate(y + pad) < 0 || binCoordinate(y - pad) >= edge) return;
        field.proxies.push_back({{float(x),float(y),float(z)},float(radius),
                                 item.transition,item.from,item.to,float(opacity)});
    };
    for (const auto& item : instances) {
        if (!ecologyDistanceCaster(item)) continue;
        const Vec offset = location(item) - origin;
        if (dot(offset, offset) > casterRange * casterRange) continue;
        const Vec up{item.up[0],item.up[1],item.up[2]};
        const auto place = [&](double height, double radius, double opacity) {
            append(offset + up * (height * item.scale), radius * item.scale, opacity, item);
        };
        switch (PlantKind(item.kind)) {
            case PlantKind::Broadleaf:
                place(5.0,2.65,.82); place(7.15,2.08,.80);
                break;
            case PlantKind::Birch:
                place(6.35,1.93,.71); place(8.4,1.59,.76);
                break;
            case PlantKind::Pine:
                place(4.1,1.68,.86); place(6.2,1.37,.87); place(8.1,.98,.80);
                break;
            case PlantKind::Maple:
                place(4.5,2.99,.83); place(6.3,2.34,.74);
                break;
            case PlantKind::Willow:
                place(3.3,3.41,.64); place(5.75,2.74,.84);
                break;
            case PlantKind::Boulder: place(.37,.90,.92); break;
            default: place(.59,.78,.65); break;
        }
    }

    const auto visitBins = [&](const EcologyShadowProxy& proxy, auto visit) {
        const auto pad = proxy.radius + proxyPadding;
        const int x0 = std::clamp(binCoordinate(proxy.projected[0] - pad),0,edge-1);
        const int x1 = std::clamp(binCoordinate(proxy.projected[0] + pad),0,edge-1);
        const int y0 = std::clamp(binCoordinate(proxy.projected[1] - pad),0,edge-1);
        const int y1 = std::clamp(binCoordinate(proxy.projected[1] + pad),0,edge-1);
        for(int y=y0;y<=y1;++y)for(int x=x0;x<=x1;++x)visit(field.bins[std::size_t(y)*edge+x]);
    };
    for (const auto& proxy : field.proxies) visitBins(proxy, [](auto& bin) { ++bin.count; });
    std::uint32_t count = 0;
    for (auto& bin : field.bins) {
        const auto size = bin.count;
        bin.offset = count;
        count += size;
        bin.count = 0;
    }
    field.indices.resize(count);
    for (std::uint32_t i = 0; i < field.proxies.size(); ++i)
        visitBins(field.proxies[i], [&](auto& bin) { field.indices[bin.offset + bin.count++] = i; });
    return field;
}

} // namespace voxel
