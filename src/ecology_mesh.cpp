#include "ecology_mesh.hpp"

namespace voxel {
namespace {

constexpr double tau = 6.283185307179586;
constexpr Vec soil{0.24, 0.13, 0.068};
constexpr Vec green{0.21, 0.36, 0.077};
constexpr Vec meadow{0.28, 0.42, 0.105};
constexpr Vec fern{0.19, 0.39, 0.104};
constexpr Vec leaf{0.16, 0.29, 0.071};
constexpr Vec pine{0.096, 0.217, 0.125};
constexpr Vec scrub{0.29, 0.36, 0.18};
constexpr Vec stone{0.38, 0.32, 0.25};

double noise(unsigned seed) {
    seed = (seed ^ (seed >> 16)) * 0x7feb352du;
    seed = (seed ^ (seed >> 15)) * 0x846ca68bu;
    return double((seed ^ (seed >> 16)) & 0xffffu) / 65535;
}
std::uint32_t color(Vec rgb) {
    const auto channel = [](double v) { return unsigned(std::clamp(v, 0.0, 1.0) * 255 + 0.5); };
    return channel(rgb.x) | channel(rgb.y) << 8 | channel(rgb.z) << 16 | (254u << 24);
}

struct MeshBuilder {
    std::vector<GpuVertex>& out;

    void triangle(Vec a, Vec b, Vec c, Vec hue, Vec normal = {}) {
        if (length(normal) < 0.01) normal = unit(cross(b - a, c - a));
        for (Vec p : {a,b,c}) out.push_back(packVertex({p, normal, color(hue)}));
    }
    void tube(Vec base, Vec tip, double root, double end, Vec tint, int sides) {
        const Vec direction = unit(tip - base);
        const Vec x = unit(cross(direction, std::abs(direction.z) < .9 ? Vec{0,0,1} : Vec{0,1,0}));
        const Vec y = cross(direction, x);
        for (int i = 0; i < sides; ++i) {
            const auto spoke = [&](int index) {
                const auto a = index * tau / sides;
                return x * std::cos(a) + y * std::sin(a);
            };
            const auto a = spoke(i), b = spoke(i + 1);
            const auto hue = tint * (0.70 + 0.46 * noise(unsigned(i + 517)));
            const auto normal = unit(a + b);
            triangle(base + a * root, base + b * root, tip + b * end, hue, normal);
            triangle(base + a * root, tip + b * end, tip + a * end, hue, normal);
        }
    }

    void organic(Vec center, Vec size, Vec tint, unsigned seed, int sides, int rings, bool stoneFaces = false) {
        const auto vertex = [&](int ring, int side) {
            const int i = side % sides;
            const double a = tau * (i + (ring % 2) * 0.32) / sides;
            const double t = 3.141592653589793 * (ring + 1) / (rings + 1);
            const double jitter = 0.79 + 0.42 * noise(seed + unsigned(ring * 29 + i * 93));
            return center + Vec{size.x * std::cos(a) * std::sin(t) * jitter,
                                size.y * std::sin(a) * std::sin(t) * jitter,
                                size.z * std::cos(t) * jitter};
        };
        for (int ring = 0; ring < rings; ++ring) for (int i = 0; i < sides; ++i) {
            const Vec a = vertex(ring, i), b = vertex(ring, i + 1);
            const Vec tone = tint * (0.80 + noise(seed + unsigned(i + 41 * ring)) * 0.40);
            const auto emit = [&](Vec p, Vec q, Vec r) {
                auto normal = unit(cross(q - p, r - p));
                if (dot(normal, p + q + r - center * 3) < 0) normal = normal * -1;
                if (!stoneFaces) normal = unit(normal * 0.68 + unit(p + q + r - center * 3) * 0.25 + Vec{0,0,.19});
                triangle(p, q, r, tone, normal);
            };
            if (ring == 0) emit(center + Vec{0,0,size.z}, b, a);
            if (ring == rings - 1) emit(center - Vec{0,0,size.z}, a, b);
            else {
                const Vec c = vertex(ring + 1, i), d = vertex(ring + 1, i + 1);
                emit(a, b, c);
                emit(b, d, c);
            }
        }
    }

    void blade(Vec p, double angle, double height, double width, double bend, Vec hue, bool far) {
        const Vec outward{std::cos(angle), std::sin(angle), 0};
        const Vec across{-outward.y, outward.x, 0};
        const Vec rootA = p - across * width, rootB = p + across * width;
        const Vec knee = p + outward * (bend * .25) + Vec{0,0,height * .55};
        const Vec tip = p + outward * bend + Vec{0,0,height};
        const Vec normal = unit(outward * .25 + Vec{0,0,1});
        if (far) triangle(rootA, rootB, tip, hue, normal);
        else {
            const Vec kneeA = knee - across * (width * .55), kneeB = knee + across * (width * .55);
            triangle(rootA, rootB, kneeA, hue * .85, normal);
            triangle(rootB, kneeB, kneeA, hue, normal);
            triangle(kneeA, kneeB, tip, hue * 1.12, normal);
        }
    }

    void grass(bool bloom, bool far) {
        const int blades = bloom ? (far ? 5 : 13) : (far ? 6 : 15);
        for (int i = 0; i < blades; ++i) {
            const double a = i * 2.39996323;
            const double radius = 0.08 + 0.58 * noise(unsigned(i + 14));
            const Vec base{std::cos(a) * radius, std::sin(a) * radius, -0.025};
            const double h = .30 + .39 * noise(unsigned(i * 25 + 551));
            const Vec hue = (bloom ? meadow : green) * (.72 + .50 * noise(unsigned(i * 14 + 9)));
            blade(base, a + .4, h, far ? .065 : .035, .18 + .30 * noise(unsigned(i + 41)), hue, far);
            if (bloom && i % (far ? 2 : 3) == 0) {
                const Vec top = base + Vec{.09 * std::cos(a), .09 * std::sin(a), h + .17};
                tube(base, top, .014, .008, hue * .81, 3);
                organic(top, {.07,.075,.06}, (i % 2) ? Vec{.84,.59,.15} : Vec{.77,.53,.72}, unsigned(i + 23),
                        far ? 3 : 5, 1);
            }
        }
    }

    void fronds(bool far) {
        const int count = far ? 4 : 8;
        for (int i = 0; i < count; ++i) {
            const double a = i * tau / count + noise(unsigned(i + 713)) * .3;
            const Vec along{std::cos(a),std::sin(a),0}, side{-along.y,along.x,0};
            const double span = .63 + .32 * noise(unsigned(32 + i));
            const auto stemAt = [&](double t) {
                return along * (t * span) + Vec{0,0, .78 * t - .40 * t * t};
            };
            if (far) {
                triangle({}, stemAt(.57) + side * .24, stemAt(1), fern, {0,0,1});
                triangle({}, stemAt(1), stemAt(.57) - side * .24, fern * .8, {0,0,1});
                continue;
            }
            for (int j = 1; j <= 7; ++j) {
                const double t = .11 * j;
                const auto mid = stemAt(t), shared = stemAt(t - .08);
                const double width = .05 + .22 * std::sin(t * 3.14159);
                for (int sign : {-1,1}) {
                    const auto edge = mid + side * (sign * width) + along * .08;
                    const Vec tint = fern * (0.85 + 0.22 * noise(unsigned(i * 7 + j)));
                    triangle(shared, edge, mid, tint, {0,0,1});
                    triangle(mid, edge, stemAt(t + .065), tint * .90, {0,0,1});
                }
            }
        }
    }

    void bush(bool dry, bool far) {
        const Vec tint = dry ? scrub : leaf * 1.13;
        const int count = far ? 3 : 7;
        for (int i = 0; i < count; ++i) {
            const double a = i * 2.39996323;
            const double r = 0.26 + 0.65 * noise(unsigned(i + 33));
            const auto tip = Vec{std::cos(a)*r, std::sin(a)*r, .38 + .63 * noise(unsigned(i + 321))};
            tube({}, tip, .045, .018, soil * (dry ? 1.4 : 1), far ? 3 : 5);
            organic(tip, {.34,.29,dry ? .21 : .34}, tint, unsigned(i + 820), far ? 5 : 7, far ? 1 : 2);
            if (dry && !far && i % 2 == 0)
                organic(tip + Vec{.11,0,.17}, {.09,.09,.065}, {.69,.53,.27}, unsigned(i), 5, 1);
        }
    }

    void tree(bool conifer, bool far) {
        const double height = conifer ? 8.7 : 7.5;
        tube({0,0,-.24}, {.11,.07,height*.88}, conifer ? .29 : .35, .063, soil, far ? 5 : 8);
        if (conifer) {
            const int tiers = far ? 4 : 8;
            for (int i = 0; i < tiers; ++i) {
                const double t = double(i) / tiers;
                const double width = (1-t) * (1.9 + .2 * noise(unsigned(i + 13)));
                const Vec center{.09 * i, .15 * (noise(unsigned(i + 23)) - .5), 2.3 + t * 6.0};
                const int sides = far ? 7 : 11;
                const auto point = [&](int j) {
                    j %= sides;
                    const double a = j * tau / sides + i * 1.12;
                    return center + Vec{std::cos(a)*width, std::sin(a)*width,
                                        -.32 - .48 * noise(unsigned(i * 14 + j + 8))};
                };
                const Vec top = center + Vec{-.22,0, (far ? 2.12 : 1.66) - .45*t};
                for (int j = 0; j < sides; ++j) {
                    const auto a = point(j), b = point(j + 1);
                    const Vec hue = pine * (.90 + .33 * noise(unsigned(i * 22 + j)));
                    triangle(a,b,top,hue);
                    triangle(center - Vec{0,0,.24}, b, a, hue * .7);
                }
            }
        } else {
            const int branches = far ? 4 : 10;
            for (int i = 0; i < branches; ++i) {
                const double a = i * 2.39996323;
                const double r = 1.0 + 1.20 * noise(unsigned(i + 71));
                const Vec crown{r * std::cos(a), r * std::sin(a), 4.2 + 2.65 * noise(unsigned(i + 241))};
                tube({0,0,2.65 + .22 * i}, crown, .17 - .009*i, .027, soil, far ? 3 : 5);
                organic(crown, {1.16 + .40 * noise(unsigned(i + 13)),1.35,1.41}, leaf * (.93 + .24 * noise(unsigned(i))),
                        unsigned(713 + i), far ? 6 : 9, far ? 2 : 3);
                if (!far) organic(crown + Vec{.71*std::cos(a),.71*std::sin(a),.46}, {.70,.62,.80},
                                  leaf * 1.12, unsigned(i + 71), 6, 2);
            }
            organic({.13,.08,height}, {1.50,1.4,1.39}, leaf * 1.18, 671, far ? 6 : 9, far ? 2 : 4);
        }
    }

    void stones(PlantKind kind, bool far) {
        const int count = kind == PlantKind::Pebbles ? (far ? 3 : 7) : 1;
        for (int i = 0; i < count; ++i) {
            const double a = i * 2.39996323, radius = i ? .13 + .72 * noise(unsigned(i * 97)) : 0;
            const double size = kind == PlantKind::Boulder ? 0.80 : kind == PlantKind::Shale ? .44 : .14 + .08 * noise(unsigned(i + 31));
            const double vertical = kind == PlantKind::Shale ? .41 : .78;
            organic({std::cos(a)*radius,std::sin(a)*radius,size*vertical*.37},
                    {size * (1.22 + .4 * noise(unsigned(i + 4))),size*.81,size*vertical},
                    stone * (.78 + .39 * noise(unsigned(i * 17 + (kind == PlantKind::Shale ? 3 : 13)))),
                    unsigned(i + 807), far ? 5 : 7, far ? 1 : 2, true);
        }
    }
};

} // namespace

EcologyMeshes makeEcologyMeshes() {
    EcologyMeshes output{};
    MeshBuilder builder{output.vertices};
    for (unsigned tier = 0; tier < 2; ++tier) for (unsigned index = 0; index < plantKinds; ++index) {
        const bool far = tier != 0;
        auto& range = output.ranges[tier * plantKinds + index];
        range.first = std::uint32_t(output.vertices.size());
        switch (PlantKind(index)) {
            case PlantKind::Grass: builder.grass(false, far); break;
            case PlantKind::Meadow: builder.grass(true, far); break;
            case PlantKind::Fern: builder.fronds(far); break;
            case PlantKind::Shrub: builder.bush(false, far); break;
            case PlantKind::DryScrub: builder.bush(true, far); break;
            case PlantKind::Broadleaf: builder.tree(false, far); break;
            case PlantKind::Pine: builder.tree(true, far); break;
            default: builder.stones(PlantKind(index), far); break;
        }
        range.count = std::uint32_t(output.vertices.size()) - range.first;
    }
    return output;
}

} // namespace voxel
