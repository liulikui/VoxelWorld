#include "voxel_birds.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>
#include <unordered_set>

namespace voxel {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTau = 2.0 * kPi;
constexpr std::uint32_t kBirdPlumageMaterialCode = 249u;

enum BirdBone : std::uint8_t {
    kBoneBody = 0,
    kBoneNeck = 1,
    kBoneHead = 2,
    kBoneTailBase = 3,
    kBoneTailL = 4,
    kBoneTailR = 5,
    kBoneShoulderL = 6,
    kBoneElbowL = 7,
    kBoneWristL = 8,
    kBoneWingTipL = 9,
    kBoneShoulderR = 10,
    kBoneElbowR = 11,
    kBoneWristR = 12,
    kBoneWingTipR = 13,
};

std::uint64_t splitmix64(std::uint64_t& state) {
    std::uint64_t z = (state += 0x9e3779b97f4a7c15ull);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
    return z ^ (z >> 31);
}

double randUnit(std::uint64_t& state) {
    return double(splitmix64(state) >> 11) * (1.0 / 9007199254740992.0);
}

double clamp01(double v) { return std::clamp(v, 0.0, 1.0); }

double smoothstep(double e0, double e1, double x) {
    const double t = clamp01((x - e0) / (e1 - e0));
    return t * t * (3.0 - 2.0 * t);
}

Vec lerpVec(Vec a, Vec b, double t) { return a + (b - a) * t; }

void tangentBasis(Vec up, Vec& outEast, Vec& outNorth) {
    const Vec ref = std::abs(up.z) < 0.9 ? Vec{0.0, 0.0, 1.0} : Vec{1.0, 0.0, 0.0};
    outEast = unit(cross(ref, up));
    outNorth = unit(cross(up, outEast));
}

std::uint32_t packPlumage(Vec rgb, std::uint32_t code = kBirdPlumageMaterialCode) {
    auto byte = [](double v) -> std::uint32_t {
        return std::uint32_t(std::lround(std::clamp(v, 0.0, 1.0) * 255.0));
    };
    return byte(rgb.x) | (byte(rgb.y) << 8) | (byte(rgb.z) << 16) | ((code & 0xffu) << 24);
}

// Smooth multi-bone weight assignment helper (normalizes top 4 weights to sum to 1.0).
struct SkinWeights {
    std::array<std::uint8_t, 4> joints{0, 0, 0, 0};
    std::array<float, 4> weights{1.0f, 0.0f, 0.0f, 0.0f};
};

SkinWeights makeWeights(std::initializer_list<std::pair<BirdBone, double>> pairs) {
    struct Entry { std::uint8_t j; double w; };
    std::vector<Entry> list;
    list.reserve(pairs.size());
    for (const auto& [b, w] : pairs) {
        if (w > 1e-6) list.push_back({std::uint8_t(b), w});
    }
    if (list.empty()) return {};
    std::sort(list.begin(), list.end(), [](const Entry& a, const Entry& b) { return a.w > b.w; });
    if (list.size() > 4) list.resize(4);
    double sum = 0.0;
    for (const auto& e : list) sum += e.w;
    SkinWeights out{};
    out.weights = {0.0f, 0.0f, 0.0f, 0.0f};
    if (sum <= 1e-9) {
        out.weights[0] = 1.0f;
        return out;
    }
    for (std::size_t i = 0; i < list.size(); ++i) {
        out.joints[i] = list[i].j;
        out.weights[i] = float(list[i].w / sum);
    }
    return out;
}

// Continuous smooth wing weight falloff along span X (x = 0 -> 100% Body, smooth organic bend across joints!).
SkinWeights wingWeightsAt(double x) {
    const double ax = std::abs(x);
    if (ax <= 0.035) return makeWeights({{kBoneBody, 1.0}});
    const bool left = (x < 0.0);
    const BirdBone bSh = left ? kBoneShoulderL : kBoneShoulderR;
    const BirdBone bEl = left ? kBoneElbowL    : kBoneElbowR;
    const BirdBone bWr = left ? kBoneWristL    : kBoneWristR;
    const BirdBone bTp = left ? kBoneWingTipL  : kBoneWingTipR;

    // Smooth overlapping bell weights centered on anatomical wing joints:
    // Body (0.00), Shoulder (0.12), Elbow (0.29), Wrist (0.49), WingTip (0.80+)
    const double wBody = 1.0 - smoothstep(0.035, 0.16, ax);
    const double wSh   = smoothstep(0.035, 0.14, ax) * (1.0 - smoothstep(0.20, 0.36, ax));
    const double wEl   = smoothstep(0.18,  0.30, ax) * (1.0 - smoothstep(0.36, 0.54, ax));
    const double wWr   = smoothstep(0.34,  0.50, ax) * (1.0 - smoothstep(0.64, 0.86, ax));
    const double wTp   = smoothstep(0.62,  0.84, ax);
    return makeWeights({{kBoneBody, wBody}, {bSh, wSh}, {bEl, wEl}, {bWr, wWr}, {bTp, wTp}});
}

SkinWeights bodyWeightsAt(double y) {
    if (y >= 0.20) {
        const double wHead = smoothstep(0.29, 0.38, y);
        const double wNeck = smoothstep(0.20, 0.28, y) * (1.0 - wHead);
        const double wBody = 1.0 - smoothstep(0.20, 0.30, y);
        return makeWeights({{kBoneBody, wBody}, {kBoneNeck, wNeck}, {kBoneHead, wHead}});
    }
    if (y <= -0.20) {
        const double wTail = smoothstep(-0.20, -0.31, y);
        return makeWeights({{kBoneBody, 1.0 - wTail}, {kBoneTailBase, wTail}});
    }
    return makeWeights({{kBoneBody, 1.0}});
}

SkinWeights tailWeightsAt(double x, double y) {
    const double wBase = smoothstep(-0.20, -0.32, y);
    const double wBody = 1.0 - wBase;
    const double sideSpread = smoothstep(0.02, 0.14, std::abs(x)) * smoothstep(-0.28, -0.45, y);
    const BirdBone bSide = (x < 0.0) ? kBoneTailL : kBoneTailR;
    return makeWeights({{kBoneBody, wBody}, {kBoneTailBase, wBase * (1.0 - 0.72 * sideSpread)}, {bSide, wBase * 0.72 * sideSpread}});
}

// Watertight closed-loft mesh builder: guarantees 0 open boundary edges, consistent outward CCW winding,
// and smooth area-weighted vertex normals across every shared ring/pole vertex!
struct LoftNode {
    Vec pos{};
    std::uint32_t color{};
    SkinWeights skin{};
};

void appendClosedLoft(SkinnedMesh& out, const LoftNode& startPole, const LoftNode& endPole,
                      const std::vector<std::vector<LoftNode>>& rings) {
    const std::size_t R = rings.size();
    if (R < 1) return;
    const std::size_t S = rings[0].size();
    if (S < 3) return;

    // Indexed vertex table: 0 = startPole, 1..R*S = rings, 1+R*S = endPole
    const std::size_t totalVerts = 2 + R * S;
    std::vector<LoftNode> nodes(totalVerts);
    nodes[0] = startPole;
    for (std::size_t r = 0; r < R; ++r) {
        for (std::size_t s = 0; s < S; ++s) {
            nodes[1 + r * S + s] = rings[r][s];
        }
    }
    nodes[totalVerts - 1] = endPole;

    std::vector<std::array<std::size_t, 3>> tris;
    tris.reserve(2 * S + 2 * (R > 0 ? R - 1 : 0) * S);

    // Start cap fan
    for (std::size_t s = 0; s < S; ++s) {
        const std::size_t sNext = (s + 1) % S;
        tris.push_back({0, 1 + sNext, 1 + s});
    }
    // Ring strips
    for (std::size_t r = 0; r + 1 < R; ++r) {
        const std::size_t base0 = 1 + r * S;
        const std::size_t base1 = 1 + (r + 1) * S;
        for (std::size_t s = 0; s < S; ++s) {
            const std::size_t sNext = (s + 1) % S;
            tris.push_back({base0 + s, base0 + sNext, base1 + sNext});
            tris.push_back({base0 + s, base1 + sNext, base1 + s});
        }
    }
    // End cap fan
    const std::size_t lastBase = 1 + (R - 1) * S;
    const std::size_t endIdx = totalVerts - 1;
    for (std::size_t s = 0; s < S; ++s) {
        const std::size_t sNext = (s + 1) % S;
        tris.push_back({lastBase + s, lastBase + sNext, endIdx});
    }

    // Verify signed volume so outward winding is 100% guaranteed for every loft!
    double signedVol6 = 0.0;
    for (const auto& t : tris) {
        const Vec& a = nodes[t[0]].pos;
        const Vec& b = nodes[t[1]].pos;
        const Vec& c = nodes[t[2]].pos;
        signedVol6 += dot(a, cross(b, c));
    }
    if (signedVol6 < 0.0) {
        for (auto& t : tris) std::swap(t[1], t[2]);
    }

    // Area-weighted smooth vertex normals
    std::vector<Vec> accumN(totalVerts, Vec{});
    for (const auto& t : tris) {
        const Vec& a = nodes[t[0]].pos;
        const Vec& b = nodes[t[1]].pos;
        const Vec& c = nodes[t[2]].pos;
        const Vec fn = cross(b - a, c - a);
        accumN[t[0]] = accumN[t[0]] + fn;
        accumN[t[1]] = accumN[t[1]] + fn;
        accumN[t[2]] = accumN[t[2]] + fn;
    }

    out.vertices.reserve(out.vertices.size() + tris.size() * 3);
    for (const auto& t : tris) {
        const Vec faceN = unit(cross(nodes[t[1]].pos - nodes[t[0]].pos, nodes[t[2]].pos - nodes[t[0]].pos), {0, 0, 1});
        for (int k = 0; k < 3; ++k) {
            const std::size_t vi = t[std::size_t(k)];
            const Vec n = unit(accumN[vi], faceN);
            SkinnedVertex sv{};
            sv.position = nodes[vi].pos;
            sv.normal = n;
            sv.color = nodes[vi].color;
            sv.joints = nodes[vi].skin.joints;
            sv.weights = nodes[vi].skin.weights;
            out.vertices.push_back(sv);
        }
    }
}

// Anatomical Black Kite / Golden Eagle plumage palette functions
Vec bodyPlumageColor(double y, double phi, double nx, double nz) {
    // Stout hooked raptor beak & golden cere (y in [0.395, 0.468])
    if (y > 0.412) {
        const double tipDark = smoothstep(0.415, 0.448, y);
        return lerpVec({0.14, 0.11, 0.08}, {0.028, 0.028, 0.034}, tipDark);
    }
    if (y > 0.388) {
        const double cere = smoothstep(0.388, 0.402, y) * (1.0 - smoothstep(0.406, 0.416, y));
        return lerpVec({0.20, 0.15, 0.10}, {0.58, 0.44, 0.11}, cere);
    }
    const double dorsal = smoothstep(-0.20, 0.45, nz);
    const double streak = 0.5 + 0.5 * std::sin(phi * 11.0 + y * 34.0);
    // Head & nape: tawny-buff streaked crown with dark eye mask
    if (y > 0.25) {
        const double eyeMask = smoothstep(0.30, 0.34, y) * (1.0 - smoothstep(0.37, 0.40, y)) *
                               smoothstep(0.42, 0.78, std::abs(nx)) * smoothstep(-0.1, 0.35, nz);
        const Vec crown = lerpVec({0.19, 0.14, 0.095}, {0.34, 0.26, 0.17}, streak * 0.55);
        const Vec throat = lerpVec({0.26, 0.20, 0.13}, {0.40, 0.31, 0.21}, streak * 0.50);
        Vec col = lerpVec(throat, crown, dorsal);
        return lerpVec(col, {0.042, 0.038, 0.038}, eyeMask * 0.85);
    }
    // Torso: dark espresso-bronze mantle on top, warm rufous/cream-streaked breast & belly underneath
    const Vec mantle = lerpVec({0.095, 0.072, 0.056}, {0.18, 0.135, 0.092}, streak * 0.40);
    const Vec breast = lerpVec({0.22, 0.15, 0.095}, {0.36, 0.28, 0.18}, streak * 0.60);
    const double tailCovert = smoothstep(-0.18, -0.32, y);
    return lerpVec(lerpVec(breast, mantle, dorsal), {0.14, 0.10, 0.075}, tailCovert * 0.55);
}

Vec wingPlumageColor(double absSpan, double chordU, bool isUpper) {
    // Sleek smooth lesser coverts near leading edge, crisp spanwise flight feathers toward trailing edge.
    const double flightZone = smoothstep(0.32, 0.60, chordU);
    const double featherEdge = std::pow(0.5 + 0.5 * std::sin(absSpan * 38.0), 2.0);
    const double covertScale = 0.5 + 0.5 * std::sin(absSpan * 24.0 + std::floor(chordU * 6.0) * 1.7);
    const double subtleBar = 0.5 + 0.5 * std::sin(chordU * 18.0);

    if (isUpper) {
        const Vec lesserCov = lerpVec({0.105, 0.080, 0.060}, {0.165, 0.125, 0.088}, covertScale * 0.35);
        const Vec carpalBar = lerpVec({0.25, 0.19, 0.125}, {0.34, 0.265, 0.185}, covertScale * 0.45);
        const Vec flightDark = lerpVec({0.044, 0.040, 0.042}, {0.082, 0.068, 0.056}, featherEdge * 0.55 * (0.7 + 0.3 * subtleBar));
        const Vec outerTip = {0.025, 0.025, 0.031};

        const double barCenter = 0.34 + 0.14 * (1.0 - absSpan);
        const double barMask = std::exp(-std::pow((chordU - barCenter) / 0.11, 2.0)) *
                               smoothstep(0.10, 0.26, absSpan) * (1.0 - smoothstep(0.60, 0.80, absSpan));
        const double tipMask = smoothstep(0.62, 0.90, absSpan);

        Vec col = lerpVec(lesserCov, flightDark, flightZone);
        col = lerpVec(col, carpalBar, barMask * 0.78);
        col = lerpVec(col, outerTip, tipMask * (0.45 + 0.55 * flightZone));
        return col;
    } else {
        const Vec underCov = lerpVec({0.22, 0.155, 0.100}, {0.33, 0.25, 0.17}, covertScale * 0.45);
        const Vec paleWindow = lerpVec({0.34, 0.29, 0.22}, {0.42, 0.36, 0.28}, subtleBar * 0.35);
        const Vec darkFlight = lerpVec({0.062, 0.055, 0.054}, {0.115, 0.095, 0.080}, featherEdge * 0.55);

        const double covMask = 1.0 - smoothstep(0.36, 0.56, chordU);
        const double winMask = smoothstep(0.42, 0.58, absSpan) * (1.0 - smoothstep(0.76, 0.94, absSpan)) *
                               smoothstep(0.18, 0.42, chordU) * (1.0 - smoothstep(0.68, 0.88, chordU));
        const double darkTip = smoothstep(0.74, 0.96, absSpan);

        Vec col = lerpVec(darkFlight, underCov, covMask);
        col = lerpVec(col, paleWindow, winMask * 0.78);
        col = lerpVec(col, {0.028, 0.028, 0.034}, darkTip * 0.85);
        return col;
    }
}

void buildBirdLod(SkinnedMesh& out, int lod) {
    out.vertices.clear();

    // =========================================================================
    // 1. CONTINUOUS SCULPTED ANATOMICAL BODY -> NECK -> HEAD -> STOUT HOOKED BEAK
    // =========================================================================
    const int bodyRings = (lod == 0) ? 32 : (lod == 1 ? 18 : 10);
    const int bodySlices = (lod == 0) ? 20 : (lod == 1 ? 12 : 8);

    auto bodyProfile = [](double t, double& outY, double& outZ, double& outRx, double& outRzTop, double& outRzBot) {
        // t in [0, 1] maps from rump tail-socket (y = -0.34) to stout hooked eagle beak tip (y = +0.45)
        outY = -0.34 + 0.79 * t;
        // Compact proud raptor neck + level eagle cranium + crisp 1.8 cm downward beak hook
        const double neckLift = 0.048 * smoothstep(0.56, 0.80, t);
        const double beakHook = -0.018 * std::pow(smoothstep(0.90, 1.0, t), 1.8);
        outZ = 0.008 + neckLift + beakHook;

        // Horizontal half-width: muscular chest, stout raptor neck, broad eagle cranium, compact beak
        const double torsoW = 0.098 * std::sin(kPi * clamp01((t - 0.01) / 0.78));
        const double chestBoost = 0.020 * std::exp(-std::pow((t - 0.48) / 0.15, 2.0));
        const double neckW = 0.052 * smoothstep(0.56, 0.74, t) * (1.0 - smoothstep(0.84, 0.94, t));
        const double headW = 0.052 * std::exp(-std::pow((t - 0.85) / 0.068, 2.0));
        const double beakW = 0.022 * std::pow(1.0 - clamp01((t - 0.89) / 0.115), 0.75) * smoothstep(0.86, 0.91, t);
        outRx = std::max(0.0035, std::max({torsoW + chestBoost, neckW, headW, beakW}));

        // Dorsal height (back + rounded eagle brow + arched upper culmen of beak)
        const double backH = 0.065 * std::sin(kPi * clamp01((t - 0.01) / 0.78));
        const double neckTop = 0.044 * smoothstep(0.56, 0.74, t) * (1.0 - smoothstep(0.86, 0.95, t));
        const double headH = 0.048 * std::exp(-std::pow((t - 0.85) / 0.066, 2.0));
        const double beakTop = 0.024 * std::pow(1.0 - clamp01((t - 0.89) / 0.115), 0.70) * smoothstep(0.86, 0.91, t);
        outRzTop = std::max(0.0035, std::max({backH, neckTop, headH, beakTop}));

        // Ventral depth (deep muscular breast keel + sturdy throat + compact lower mandible)
        const double keelD = 0.098 * std::pow(std::sin(kPi * clamp01((t - 0.01) / 0.78)), 0.85) * (0.74 + 0.38 * smoothstep(0.28, 0.58, t));
        const double throatD = 0.044 * smoothstep(0.56, 0.75, t) * (1.0 - smoothstep(0.86, 0.94, t));
        const double beakBot = 0.013 * std::pow(1.0 - clamp01((t - 0.89) / 0.105), 1.1) * smoothstep(0.86, 0.91, t);
        outRzBot = std::max(0.003, std::max({keelD, throatD, beakBot}));
    };

    auto bRings = std::vector<std::vector<LoftNode>>(static_cast<std::size_t>(bodyRings), std::vector<LoftNode>(static_cast<std::size_t>(bodySlices)));
    for (int r = 0; r < bodyRings; ++r) {
        const double t = (double(r) + 0.5) / double(bodyRings);
        double y, zc, rx, rzTop, rzBot;
        bodyProfile(t, y, zc, rx, rzTop, rzBot);
        const SkinWeights sw = bodyWeightsAt(y);
        for (int s = 0; s < bodySlices; ++s) {
            const double phi = (kTau * double(s)) / double(bodySlices);
            const double cs = std::cos(phi), sn = std::sin(phi);
            // Subtle aerodynamic breast keel pinch underneath & rounded mantle on top
            const double rz = (sn >= 0.0) ? rzTop : rzBot;
            const double keelNarrow = (sn < -0.3 && y > -0.16 && y < 0.24) ? (1.0 - 0.14 * (-sn - 0.3)) : 1.0;
            const Vec p{rx * cs * keelNarrow, y, zc + rz * sn};
            const std::uint32_t col = packPlumage(bodyPlumageColor(y, phi, cs, sn));
            bRings[std::size_t(r)][std::size_t(s)] = LoftNode{p, col, sw};
        }
    }
    const LoftNode bodyTailPole{{-0.0, -0.355, 0.006}, packPlumage({0.12, 0.09, 0.068}), bodyWeightsAt(-0.355)};
    const LoftNode bodyBeakPole{{0.0, 0.456, 0.036}, packPlumage({0.026, 0.026, 0.032}), bodyWeightsAt(0.456)};
    appendClosedLoft(out, bodyTailPole, bodyBeakPole, bRings);

    // =========================================================================
    // 2. SEAMLESS SINGLE-MANIFOLD WINGTIP-TO-WINGTIP 3D AIRFOIL + TORSO BRIDGE
    //    (Runs continuously from Left Tip s=-1 across Chest/Mantle s=0 to Right Tip s=+1 -> ZERO CRACKS!)
    // =========================================================================
    const int halfSpanRings = (lod == 0) ? 19 : (lod == 1 ? 10 : 6);
    const int totalSpanRings = halfSpanRings * 2 + 1;
    const int chordSlices = (lod == 0) ? 18 : (lod == 1 ? 10 : 6); // closed airfoil perimeter loop

    auto wingPlanform = [](double absS, double& outX, double& outYLead, double& outYTrail,
                           double& outThick, double& outCamber, double& outZRef) {
        // absS in [0, 1] -> x in [0, 0.90]
        outX = 0.90 * absS;
        // Anatomical soaring raptor planform:
        // Shoulder at x=0.06..0.14 blends seamlessly into torso chest (yLead=+0.17, yTrail=-0.20),
        // curves gracefully forward to the prominent carpal wrist (absS=0.48, yLead=+0.185),
        // then sweeps back cleanly into the outer hand (absS=1.0, yLead=-0.015).
        const double wristArch = std::sin(kPi * clamp01(absS / 0.85));
        const double tipSweep = std::pow(smoothstep(0.42, 1.0, absS), 1.45);
        outYLead = 0.145 + 0.048 * wristArch - 0.175 * tipSweep;

        const double secondaryBelly = 0.055 * std::sin(kPi * clamp01((absS - 0.08) / 0.55));
        const double handTaper = 0.125 * smoothstep(0.48, 1.0, absS);
        outYTrail = -0.215 - secondaryBelly + handTaper;
        if (outYTrail > outYLead - 0.07) outYTrail = outYLead - 0.07;

        // Thickness: thick muscular shoulder fairing inside torso (absS < 0.16) tapering smoothly to sleek airfoil
        const double rootFairing = smoothstep(0.22, 0.0, absS);
        outThick = 0.012 + 0.030 * (1.0 - smoothstep(0.10, 0.95, absS)) + 0.038 * rootFairing;
        outCamber = 0.016 * (1.0 - 0.55 * absS) * (1.0 - 0.65 * rootFairing);
        // Subtle natural gull-wing rest arch (shoulder rises slightly, mid-wing gentle arch)
        outZRef = 0.022 + 0.016 * std::sin(kPi * clamp01(absS * 0.92)) - 0.010 * rootFairing;
    };

    auto wRings = std::vector<std::vector<LoftNode>>(static_cast<std::size_t>(totalSpanRings), std::vector<LoftNode>(static_cast<std::size_t>(chordSlices)));
    for (int ri = 0; ri < totalSpanRings; ++ri) {
        const double sNorm = (double(ri) / double(totalSpanRings - 1)) * 2.0 - 1.0; // -1 .. +1
        const double absS = std::abs(sNorm);
        const double sign = (sNorm < 0.0) ? -1.0 : 1.0;
        double ax, yLead, yTrail, thick, camber, zRef;
        wingPlanform(absS, ax, yLead, yTrail, thick, camber, zRef);
        const double x = sign * ax;
        const double chord = yLead - yTrail;
        const SkinWeights sw = wingWeightsAt(x);

        for (int ci = 0; ci < chordSlices; ++ci) {
            // Parameterize closed airfoil loop smoothly: theta in [0, 2*pi)
            // theta = 0 -> leading edge, theta in (0, pi) -> upper surface, theta = pi -> trailing edge, (pi, 2*pi) -> lower surface
            const double theta = (kTau * double(ci)) / double(chordSlices);
            const double u = 0.5 * (1.0 - std::cos(theta)); // cosine clustering for crisp leading & trailing edges!
            const bool isUpper = (std::sin(theta) >= 0.0);

            // Classic NACA-style smooth aerodynamic thickness distribution
            const double yt = thick * (1.42 * std::sqrt(std::max(0.0, u)) - 0.60 * u - 0.64 * u * u - 0.18 * u * u * u);
            const double yc = camber * 4.0 * u * (1.0 - u);

            // Sculpted 3D overlapping feather-row relief on LOD0 (smooth leading edge, subtle flight-feather ridges aft)
            double featherRelief = 0.0;
            if (lod == 0 && absS > 0.14 && absS < 0.96) {
                const double spanFeather = std::sin(absS * 38.0) * 0.5 + 0.5;
                const double covertStep = 0.0022 * std::sin(u * 3.0 * kPi) * smoothstep(0.28, 0.85, u);
                featherRelief = (isUpper ? 1.0 : -0.40) * (0.0018 * spanFeather * smoothstep(0.45, 0.95, u) + covertStep);
            }

            const double y = yLead - chord * u;
            const double z = zRef + yc + (isUpper ? yt : -yt * 0.58) + featherRelief;
            const std::uint32_t col = packPlumage(wingPlumageColor(absS, u, isUpper));
            wRings[std::size_t(ri)][std::size_t(ci)] = LoftNode{{x, y, z}, col, sw};
        }
    }
    double tx, tyl, tyt, tth, tca, tzr;
    wingPlanform(1.0, tx, tyl, tyt, tth, tca, tzr);
    const Vec tipMidL{-0.915, 0.5 * (tyl + tyt), tzr};
    const Vec tipMidR{ 0.915, 0.5 * (tyl + tyt), tzr};
    const LoftNode wPoleL{tipMidL, packPlumage({0.028, 0.028, 0.034}), wingWeightsAt(-0.915)};
    const LoftNode wPoleR{tipMidR, packPlumage({0.028, 0.028, 0.034}), wingWeightsAt( 0.915)};
    appendClosedLoft(out, wPoleL, wPoleR, wRings);

    // =========================================================================
    // 3. INDIVIDUAL SCULPTED 3D SLOTTED PRIMARY WINGTIP FEATHERS (0 CRACKS!)
    //    Rooted 0.12 m deep inside the closed wing hand loft, fanning out with aero-elastic curl.
    // =========================================================================
    const int primaryCount = (lod == 0) ? 6 : (lod == 1 ? 5 : 4);
    const int pRings = (lod == 0) ? 7 : (lod == 1 ? 4 : 3);
    const int pSlices = (lod == 0) ? 8 : (lod == 1 ? 6 : 4);

    for (double side : {-1.0, 1.0}) {
        const BirdBone bWr = (side < 0.0) ? kBoneWristL   : kBoneWristR;
        const BirdBone bTp = (side < 0.0) ? kBoneWingTipL : kBoneWingTipR;
        for (int f = 0; f < primaryCount; ++f) {
            const double frac = double(f) / double(std::max(1, primaryCount - 1)); // 0 = outermost leading primary, 1 = inner trailing primary
            // Anchor deeply inside the closed hand wingtip (x = 0.72..0.82) so roots are 100% seamless!
            const double rootX = side * (0.78 - 0.07 * frac);
            const double rootY = -0.02 - 0.095 * frac;
            const double rootZ = 0.022 - 0.004 * frac;
            const double featherLen = 0.34 - 0.085 * frac;
            const double sweepAngle = -0.06 - 0.52 * frac; // fans gracefully backward from outermost tip
            const double maxHalfW = 0.024 - 0.004 * frac;
            const double maxThick = 0.0055;

            const Vec fDir = unit({side * std::cos(sweepAngle), std::sin(sweepAngle), 0.0});
            const Vec fSide = unit({-fDir.y * side, fDir.x * side, 0.0}); // chordwise vane normal (points toward leading edge)
            const Vec fUp{0.0, 0.0, 1.0};

            auto evalFeatherPos = [&](double t) -> Vec {
                // Gentle aero-elastic upward curl near the slotted feather tip (classic soaring eagle/kite!)
                const double tipCurl = (0.048 - 0.022 * frac) * std::pow(t, 2.2);
                return Vec{rootX, rootY, rootZ} + fDir * (featherLen * t) + fUp * tipCurl;
            };

            auto fRings = std::vector<std::vector<LoftNode>>(static_cast<std::size_t>(pRings), std::vector<LoftNode>(static_cast<std::size_t>(pSlices)));
            for (int r = 0; r < pRings; ++r) {
                const double t = (double(r) + 0.5) / double(pRings);
                const Vec center = evalFeatherPos(t);
                // Broad overlapping base, classic raptor "emarginated" notched narrow tip on outer primaries!
                const double notch = (f < 4) ? (1.0 - 0.36 * smoothstep(0.45, 0.65, t)) : 1.0;
                const double wScale = std::sin(kPi * std::pow(t, 0.72)) * notch;
                const double thScale = (1.0 - 0.72 * t) * std::sin(kPi * std::pow(t, 0.45));
                const double wTipWeight = smoothstep(0.08, 0.55, t);
                const SkinWeights sw = makeWeights({{bWr, 1.0 - wTipWeight}, {bTp, wTipWeight}});

                const Vec fColBase = lerpVec({0.072, 0.062, 0.056}, {0.024, 0.024, 0.030}, smoothstep(0.25, 0.80, t));
                const Vec fColUnder = lerpVec({0.145, 0.125, 0.105}, {0.028, 0.028, 0.034}, smoothstep(0.32, 0.82, t));
                const double barring = 0.88 + 0.18 * std::sin(t * 24.0);

                for (int s = 0; s < pSlices; ++s) {
                    const double a = (kTau * double(s)) / double(pSlices);
                    const double ca = std::cos(a), sa = std::sin(a);
                    // Asymmetric aerodynamic feather vane (narrower leading vane, broader trailing vane) + raised rachis
                    const double asymW = (ca >= 0.0) ? (maxHalfW * 0.72) : (maxHalfW * 1.22);
                    const double rachis = 0.0022 * (1.0 - t) * std::exp(-ca * ca * 8.0) * (sa >= 0.0 ? 1.0 : 0.4);
                    const Vec p = center + fSide * (ca * asymW * wScale) + fUp * (sa * maxThick * thScale + rachis);
                    const Vec col = ((sa >= 0.0) ? fColBase : fColUnder) * barring;
                    fRings[std::size_t(r)][std::size_t(s)] = LoftNode{p, packPlumage(col), sw};
                }
            }
            const SkinWeights swRoot = makeWeights({{bWr, 0.85}, {bTp, 0.15}});
            const SkinWeights swTip  = makeWeights({{bTp, 1.0}});
            const LoftNode fStart{evalFeatherPos(0.0), packPlumage({0.055, 0.048, 0.046}), swRoot};
            const LoftNode fEnd{evalFeatherPos(1.0), packPlumage({0.022, 0.022, 0.028}), swTip};
            appendClosedLoft(out, fStart, fEnd, fRings);
        }
    }

    // =========================================================================
    // 4. SEAMLESS LAYERED FORKED RAPTOR TAIL (ROOTED DEEP INSIDE RUMP SOCKET!)
    // =========================================================================
    if (lod <= 1) {
        const int tailFeathers = (lod == 0) ? 9 : 5;
        const int tRings = (lod == 0) ? 7 : 4;
        const int tSlices = (lod == 0) ? 6 : 6;
        for (int tf = 0; tf < tailFeathers; ++tf) {
            const double sNorm = (double(tf) / double(tailFeathers - 1)) * 2.0 - 1.0; // -1 .. +1
            const double absS = std::abs(sNorm);
            // Black Kite shallow forked tail: outer rectrices longer (-0.64 m), central slightly shorter (-0.56 m)
            const double len = 0.34 + 0.085 * absS * absS;
            const double fanAngle = sNorm * 0.36;
            const Vec root{sNorm * 0.032, -0.23, 0.006 - 0.003 * absS}; // 0.11 m deep inside rump!
            const Vec dir{std::sin(fanAngle), -std::cos(fanAngle), 0.025 * (1.0 - 0.4 * absS)};
            const Vec tDir = unit(dir);
            const Vec tSide = unit({tDir.y, -tDir.x, 0.0});
            const Vec tUp{0.0, 0.0, 1.0};
            const double halfW = (lod == 0) ? 0.036 : 0.054;
            const double thick = 0.0055;

            auto rgs = std::vector<std::vector<LoftNode>>(static_cast<std::size_t>(tRings), std::vector<LoftNode>(static_cast<std::size_t>(tSlices)));
            for (int r = 0; r < tRings; ++r) {
                const double t = (double(r) + 0.5) / double(tRings);
                const Vec center = root + tDir * (len * t);
                const double wScale = 0.45 + 0.65 * std::sin(kPi * std::pow(t, 0.72));
                const double thScale = (1.0 - 0.65 * t) * std::sin(kPi * std::pow(t, 0.45));
                const SkinWeights sw = tailWeightsAt(center.x, center.y);

                // Realistic raptor tail barring: 6 transverse dark bands + dark subterminal band
                const double band = smoothstep(0.25, 0.75, 0.5 + 0.5 * std::sin(t * 6.0 * kTau));
                const double termBand = smoothstep(0.76, 0.90, t);
                const Vec colTop = lerpVec(lerpVec({0.145, 0.105, 0.072}, {0.068, 0.052, 0.044}, band),
                                           {0.038, 0.034, 0.036}, termBand);
                const Vec colBot = lerpVec(lerpVec({0.21, 0.165, 0.120}, {0.11, 0.088, 0.072}, band),
                                           {0.055, 0.048, 0.048}, termBand);

                for (int s = 0; s < tSlices; ++s) {
                    const double a = (kTau * double(s)) / double(tSlices);
                    const double ca = std::cos(a), sa = std::sin(a);
                    const Vec p = center + tSide * (ca * halfW * wScale) + tUp * (sa * thick * thScale);
                    rgs[std::size_t(r)][std::size_t(s)] = LoftNode{p, packPlumage(sa >= 0.0 ? colTop : colBot), sw};
                }
            }
            const LoftNode p0{root, packPlumage({0.12, 0.09, 0.068}), tailWeightsAt(root.x, root.y)};
            const Vec tipPos = root + tDir * len;
            const LoftNode p1{tipPos, packPlumage({0.036, 0.032, 0.034}), tailWeightsAt(tipPos.x, tipPos.y)};
            appendClosedLoft(out, p0, p1, rgs);
        }
    } else {
        // LOD2: sleek closed cambered forked tail fan rooted deeply inside rump
        const int tRings = 6, tSlices = 6;
        auto rgs = std::vector<std::vector<LoftNode>>(static_cast<std::size_t>(tRings), std::vector<LoftNode>(static_cast<std::size_t>(tSlices)));
        for (int r = 0; r < tRings; ++r) {
            const double sNorm = (double(r) / double(tRings - 1)) * 2.0 - 1.0;
            const double absS = std::abs(sNorm);
            const double x = sNorm * 0.19;
            const double yLead = -0.22;
            const double yTrail = -0.56 - 0.075 * absS * absS;
            const double chord = yLead - yTrail;
            const SkinWeights sw = tailWeightsAt(x, 0.5 * (yLead + yTrail));
            for (int s = 0; s < tSlices; ++s) {
                const double theta = (kTau * double(s)) / double(tSlices);
                const double u = 0.5 * (1.0 - std::cos(theta));
                const bool isUpper = (std::sin(theta) >= 0.0);
                const double yt = 0.008 * std::sin(kPi * u) * (1.0 - 0.4 * absS);
                const Vec p{x, yLead - chord * u, 0.008 + 0.008 * u + (isUpper ? yt : -yt)};
                const Vec col = isUpper ? Vec{0.09, 0.07, 0.056} : Vec{0.14, 0.11, 0.088};
                rgs[std::size_t(r)][std::size_t(s)] = LoftNode{p, packPlumage(col), sw};
            }
        }
        const LoftNode pL{{-0.20, -0.60, 0.014}, packPlumage({0.06, 0.05, 0.046}), tailWeightsAt(-0.20, -0.60)};
        const LoftNode pR{{ 0.20, -0.60, 0.014}, packPlumage({0.06, 0.05, 0.046}), tailWeightsAt( 0.20, -0.60)};
        appendClosedLoft(out, pL, pR, rgs);
    }

    // =========================================================================
    // 5. CLOSE-UP ANATOMICAL DETAILS (LOD0 & LOD1): GLOSSY EYES + TUCKED TALONS
    // =========================================================================
    if (lod <= 1) {
        const int eRings = (lod == 0) ? 5 : 3;
        const int eSlices = (lod == 0) ? 8 : 6;
        const SkinWeights headSw = makeWeights({{kBoneHead, 1.0}});
        for (double side : {-1.0, 1.0}) {
            const Vec eyeCenter{side * 0.038, 0.348, 0.068};
            const double eyeR = 0.012;
            auto eRgs = std::vector<std::vector<LoftNode>>(static_cast<std::size_t>(eRings), std::vector<LoftNode>(static_cast<std::size_t>(eSlices)));
            for (int r = 0; r < eRings; ++r) {
                const double lat = -0.5 * kPi + kPi * (double(r) + 0.5) / double(eRings);
                const double cl = std::cos(lat), sl = std::sin(lat);
                for (int s = 0; s < eSlices; ++s) {
                    const double lon = (kTau * double(s)) / double(eSlices);
                    const Vec dir{cl * std::cos(lon), cl * std::sin(lon), sl};
                    const Vec p = eyeCenter + dir * eyeR;
                    // Outward-facing dark glossy pupil surrounded by golden-amber raptor iris!
                    const double outDot = dir.x * side * 0.85 + dir.y * 0.52;
                    const Vec eCol = (outDot > 0.72) ? Vec{0.015, 0.015, 0.020}
                                   : (outDot > 0.30) ? Vec{0.58, 0.42, 0.10}
                                   : Vec{0.045, 0.040, 0.040};
                    eRgs[std::size_t(r)][std::size_t(s)] = LoftNode{p, packPlumage(eCol), headSw};
                }
            }
            const LoftNode eBot{eyeCenter - Vec{0, 0, eyeR}, packPlumage({0.04, 0.035, 0.035}), headSw};
            const LoftNode eTop{eyeCenter + Vec{0, 0, eyeR}, packPlumage({0.04, 0.035, 0.035}), headSw};
            appendClosedLoft(out, eBot, eTop, eRgs);

            // Feathered leg + tucked yellow talon neatly nested under the rear belly
            const int lRings = (lod == 0) ? 6 : 3;
            const int lSlices = (lod == 0) ? 6 : 5;
            const SkinWeights legSw = makeWeights({{kBoneBody, 0.85}, {kBoneTailBase, 0.15}});
            auto lRgs = std::vector<std::vector<LoftNode>>(static_cast<std::size_t>(lRings), std::vector<LoftNode>(static_cast<std::size_t>(lSlices)));
            for (int r = 0; r < lRings; ++r) {
                const double t = (double(r) + 0.5) / double(lRings);
                const Vec c{side * (0.042 - 0.014 * t), -0.08 - 0.18 * t, -0.045 - 0.012 * std::sin(kPi * t)};
                const double rad = 0.022 * (1.0 - 0.55 * t) * std::sin(kPi * std::pow(t, 0.55));
                const Vec col = (t < 0.58) ? Vec{0.18, 0.13, 0.088}
                              : (t < 0.86) ? Vec{0.50, 0.38, 0.12}
                              : Vec{0.04, 0.04, 0.045};
                for (int s = 0; s < lSlices; ++s) {
                    const double a = (kTau * double(s)) / double(lSlices);
                    const Vec p{c.x + rad * std::cos(a), c.y, c.z + rad * std::sin(a)};
                    lRgs[std::size_t(r)][std::size_t(s)] = LoftNode{p, packPlumage(col), legSw};
                }
            }
            const LoftNode lStart{{side * 0.042, -0.075, -0.042}, packPlumage({0.18, 0.13, 0.088}), legSw};
            const LoftNode lEnd{{side * 0.028, -0.265, -0.045}, packPlumage({0.035, 0.035, 0.040}), legSw};
            appendClosedLoft(out, lStart, lEnd, lRgs);
        }
    }
}

Skeleton buildBirdSkeleton() {
    Skeleton sk;
    // All local offsets are relative to parent in VoxelWorld local space (+X right, +Y forward, +Z up).
    const int jBody      = sk.addJoint("Body",      -1,          {{0.0,   0.0,   0.0},   {}, {1, 1, 1}});
    const int jNeck      = sk.addJoint("Neck",      jBody,       {{0.0,   0.22,  0.025}, {}, {1, 1, 1}});
    /*jHead*/              sk.addJoint("Head",      jNeck,       {{0.0,   0.11,  0.025}, {}, {1, 1, 1}});
    const int jTailBase  = sk.addJoint("TailBase",  jBody,       {{0.0,  -0.25,  0.008}, {}, {1, 1, 1}});
    /*jTailL*/             sk.addJoint("TailL",     jTailBase,   {{-0.05,-0.06,  0.0},   {}, {1, 1, 1}});
    /*jTailR*/             sk.addJoint("TailR",     jTailBase,   {{ 0.05,-0.06,  0.0},   {}, {1, 1, 1}});

    const int jShL       = sk.addJoint("ShoulderL", jBody,       {{-0.09, 0.02,  0.024}, {}, {1, 1, 1}});
    const int jElL       = sk.addJoint("ElbowL",    jShL,        {{-0.18, 0.03,  0.0},   {}, {1, 1, 1}});
    const int jWrL       = sk.addJoint("WristL",    jElL,        {{-0.19, 0.04,  0.0},   {}, {1, 1, 1}});
    /*jTipL*/              sk.addJoint("WingTipL",  jWrL,        {{-0.30,-0.10,  0.0},   {}, {1, 1, 1}});

    const int jShR       = sk.addJoint("ShoulderR", jBody,       {{ 0.09, 0.02,  0.024}, {}, {1, 1, 1}});
    const int jElR       = sk.addJoint("ElbowR",    jShR,        {{ 0.18, 0.03,  0.0},   {}, {1, 1, 1}});
    const int jWrR       = sk.addJoint("WristR",    jElR,        {{ 0.19, 0.04,  0.0},   {}, {1, 1, 1}});
    /*jTipR*/              sk.addJoint("WingTipR",  jWrR,        {{ 0.30,-0.10,  0.0},   {}, {1, 1, 1}});

    sk.finalize();
    return sk;
}

}  // namespace

BirdAsset makeBirdAsset() {
    BirdAsset asset;
    asset.skeleton = buildBirdSkeleton();
    for (int lod = 0; lod < 3; ++lod) {
        buildBirdLod(asset.meshLods[std::size_t(lod)], lod);
    }
    return asset;
}

BirdFlockManager::BirdFlockManager(const Planet& planet, std::uint64_t seed)
    : planet_(planet), baseSeed_(seed ^ 0x42697264466c6f63ull), asset_(makeBirdAsset()) {}

void BirdFlockManager::reset() {
    flocks_.clear();
    birds_.clear();
    nextFlockId_ = 1;
    nextBirdId_ = 1;
    stepTick_ = 0;
    spawnCheckTimer_ = 0.0;
}

std::array<std::vector<GpuSkinnedVertex>, 3> BirdFlockManager::gpuLodMeshes() const {
    std::array<std::vector<GpuSkinnedVertex>, 3> out;
    for (std::size_t lod = 0; lod < 3; ++lod) {
        const auto& src = asset_.meshLods[lod].vertices;
        auto& dst = out[lod];
        dst.resize(src.size());
        for (std::size_t i = 0; i < src.size(); ++i) {
            dst[i].position[0] = float(src[i].position.x);
            dst[i].position[1] = float(src[i].position.y);
            dst[i].position[2] = float(src[i].position.z);
            dst[i].normal[0]   = float(src[i].normal.x);
            dst[i].normal[1]   = float(src[i].normal.y);
            dst[i].normal[2]   = float(src[i].normal.z);
            dst[i].color       = src[i].color;
            for (int b = 0; b < 4; ++b) {
                dst[i].joints[b]  = src[i].joints[std::size_t(b)];
                dst[i].weights[b] = src[i].weights[std::size_t(b)];
            }
        }
    }
    return out;
}

bool BirdFlockManager::isBirdHabitat(Vec dir, double& outElevation) const {
    if (planet_.preset() != TerrainPreset::Ecology) return false;
    const auto surface = planet_.sampleSurface(dir, 1.0, false);
    outElevation = surface.elevation;
    const auto climate = planet_.climate(dir, surface.elevation);
    const Biome biome = climate.biome();
    if (biome != Biome::Grassland && biome != Biome::Forest) return false;
    const auto bands = vegetationElevationBands(climate, surface.elevation);
    return bands.grass > 0.25;
}

void BirdFlockManager::despawnFar(const std::vector<Vec>& sources) {
    constexpr double kDespawnDist = 480.0;
    if (sources.empty()) {
        flocks_.clear();
        birds_.clear();
        return;
    }

    std::unordered_set<std::uint64_t> keepFlocks;
    std::size_t writeFlock = 0;
    for (std::size_t i = 0; i < flocks_.size(); ++i) {
        const Vec flockSkyCenter = flocks_[i].homePos + flocks_[i].homeUp * flocks_[i].baseAltitude;
        double minDist = 1e30;
        for (const Vec& src : sources) minDist = std::min(minDist, length(flockSkyCenter - src));
        if (minDist <= kDespawnDist) {
            keepFlocks.insert(flocks_[i].id);
            if (writeFlock != i) flocks_[writeFlock] = flocks_[i];
            ++writeFlock;
        }
    }
    flocks_.resize(writeFlock);

    std::size_t writeBird = 0;
    for (std::size_t i = 0; i < birds_.size(); ++i) {
        if (keepFlocks.find(birds_[i].flockId) != keepFlocks.end()) {
            if (writeBird != i) birds_[writeBird] = birds_[i];
            ++writeBird;
        }
    }
    birds_.resize(writeBird);
}

void BirdFlockManager::spawnFlocksNear(const std::vector<Vec>& sources) {
    constexpr double kFlockTileSize = 200.0;
    constexpr double kFlockSpawnRadius = 240.0;
    constexpr double kFlockOccupancy = 0.65;
    constexpr double kFlockSpacing = 110.0;
    constexpr std::size_t kMaxTotalBirds = 88u;

    if (sources.empty() || birds_.size() >= kMaxTotalBirds) return;

    struct TileHash {
        std::size_t operator()(const SkyTileKey& k) const {
            std::uint64_t h = (std::uint64_t(std::uint32_t(k.u)) << 32) | std::uint32_t(k.v);
            h ^= std::uint64_t(k.face) * 0xabc98388fb8fac03ull;
            return std::size_t(splitmix64(h));
        }
    };
    auto tileEdge = [kFlockTileSize](int index) {
        return std::clamp(double(index) * kFlockTileSize, -planetRadius, planetRadius);
    };
    auto tileIndexAt = [kFlockTileSize](double coord) {
        return int(std::floor(std::clamp(coord, -planetRadius, std::nextafter(planetRadius, 0.0)) / kFlockTileSize));
    };
    auto cubeFaceDir = [](int face, double uCoord, double vCoord) {
        Vec d{};
        const int axis = face / 2;
        d[axis] = (face & 1) ? -planetRadius : planetRadius;
        d[(axis + 1) % 3] = uCoord;
        d[(axis + 2) % 3] = vCoord;
        return unit(d);
    };

    std::unordered_set<SkyTileKey, TileHash> occupiedTiles;
    occupiedTiles.reserve(flocks_.size());
    for (const auto& f : flocks_) occupiedTiles.insert(f.tileKey);

    struct CandidateFlock {
        SkyTileKey key;
        Vec dir;
        std::uint64_t seed;
        double approxDist;
    };
    std::unordered_map<SkyTileKey, CandidateFlock, TileHash> candidates;

    const double maxSourceRadius = planetRadius + planet_.elevationRange().upper + kFlockSpawnRadius + 200.0;
    for (const Vec& src : sources) {
        const double r = length(src);
        if (r < planetRadius * 0.5 || r > maxSourceRadius) continue;
        const Vec dir = src * (1.0 / r);
        const Vec comps = abs(dir);
        const double major = std::max({comps.x, comps.y, comps.z});

        for (int axis = 0; axis < 3; ++axis) {
            const double proj = comps[axis];
            if (major - proj > (kFlockSpawnRadius + 2.0 * kFlockTileSize) * 2.0 / planetRadius) continue;
            const int face = axis * 2 + (dir[axis] < 0.0 ? 1 : 0);
            const double u = dir[(axis + 1) % 3] * planetRadius / proj;
            const double v = dir[(axis + 2) % 3] * planetRadius / proj;
            const double extent = kFlockSpawnRadius + kFlockTileSize * 1.15;

            for (int ty = tileIndexAt(v - extent); ty <= tileIndexAt(v + extent); ++ty) {
                for (int tx = tileIndexAt(u - extent); tx <= tileIndexAt(u + extent); ++tx) {
                    const SkyTileKey key{face, tx, ty};
                    if (occupiedTiles.find(key) != occupiedTiles.end()) continue;

                    std::uint64_t h = baseSeed_ ^ 0x536b79466c6f636bull ^
                                      ((std::uint64_t(std::uint32_t(tx)) << 32) | std::uint32_t(ty)) ^
                                      (std::uint64_t(face) * 0x9e3779b97f4a7c15ull);
                    splitmix64(h);
                    if (randUnit(h) >= kFlockOccupancy) continue;

                    const double u0 = tileEdge(tx), u1 = tileEdge(tx + 1);
                    const double v0 = tileEdge(ty), v1 = tileEdge(ty + 1);
                    const double uPos = u0 + (u1 - u0) * (0.18 + 0.64 * randUnit(h));
                    const double vPos = v0 + (v1 - v0) * (0.18 + 0.64 * randUnit(h));
                    const Vec flockDir = cubeFaceDir(face, uPos, vPos);
                    const double approxDist = length(flockDir - dir) * planetRadius;
                    if (approxDist > kFlockSpawnRadius + 60.0) continue;

                    auto it = candidates.find(key);
                    if (it == candidates.end()) {
                        candidates.emplace(key, CandidateFlock{key, flockDir, h, approxDist});
                    } else if (approxDist < it->second.approxDist) {
                        it->second.approxDist = approxDist;
                    }
                }
            }
        }
    }

    if (candidates.empty()) return;
    std::vector<CandidateFlock> ordered;
    ordered.reserve(candidates.size());
    for (const auto& [k, cand] : candidates) ordered.push_back(cand);
    std::sort(ordered.begin(), ordered.end(), [](const CandidateFlock& a, const CandidateFlock& b) {
        return a.approxDist < b.approxDist;
    });

    for (auto& cand : ordered) {
        if (birds_.size() + 8u > kMaxTotalBirds) break;
        double elev = 0.0;
        if (!isBirdHabitat(cand.dir, elev)) continue;
        const Vec homePos = cand.dir * (planetRadius + elev);
        const Vec homeUp = unit(homePos);

        std::uint64_t rng = cand.seed;
        const double baseAlt = 16.0 + randUnit(rng) * 24.0;
        const Vec skyCenter = homePos + homeUp * baseAlt;

        double minSrcDist = 1e30;
        for (const Vec& src : sources) minSrcDist = std::min(minSrcDist, length(skyCenter - src));
        if (minSrcDist > kFlockSpawnRadius) continue;

        bool tooClose = false;
        for (const auto& existing : flocks_) {
            if (length(existing.homePos - homePos) < kFlockSpacing) {
                tooClose = true;
                break;
            }
        }
        if (tooClose) continue;

        Flock flock;
        flock.id = nextFlockId_++;
        flock.tileKey = cand.key;
        flock.homePos = homePos;
        flock.homeUp = homeUp;
        tangentBasis(homeUp, flock.homeEast, flock.homeNorth);
        flock.orbitRadius = 34.0 + randUnit(rng) * 34.0;
        flock.orbitPhase = randUnit(rng) * kTau;
        const double angularSpeed = (7.5 + randUnit(rng) * 3.0) / flock.orbitRadius;
        flock.orbitSpeed = (randUnit(rng) < 0.5 ? 1.0 : -1.0) * angularSpeed;
        flock.baseAltitude = baseAlt;
        flock.homeGroundR = length(homePos);
        flock.dormant = false;
        flocks_.push_back(flock);
        occupiedTiles.insert(cand.key);

        const int count = std::min<int>(14 + int(randUnit(rng) * 8.0), int(kMaxTotalBirds - birds_.size()));
        const Vec centerDir = unit(flock.homeEast * std::cos(flock.orbitPhase) + flock.homeNorth * std::sin(flock.orbitPhase));
        const Vec tangentDir = unit(cross(flock.homeUp, centerDir)) * (flock.orbitSpeed >= 0.0 ? 1.0 : -1.0);

        for (int m = 0; m < count; ++m) {
            Bird b;
            b.id = nextBirdId_++;
            b.flockId = flock.id;
            b.slotAngle = (randUnit(rng) - 0.5) * 1.15;
            b.slotRadius = (randUnit(rng) - 0.5) * 26.0;
            b.altOffset = (randUnit(rng) - 0.5) * 16.0;
            const double ang = flock.orbitPhase + b.slotAngle;
            const double rad = std::max(14.0, flock.orbitRadius + b.slotRadius);
            const Vec offset = (flock.homeEast * std::cos(ang) + flock.homeNorth * std::sin(ang)) * rad;
            const Vec groundDir = unit(homePos + offset);
            const double groundR = planetRadius + planet_.elevation(groundDir);
            const double targetAlt = std::max(15.0, baseAlt + b.altOffset);
            b.position = groundDir * (groundR + targetAlt);
            b.up = groundDir;
            b.cachedGroundR = groundR;
            b.cachedSlotGroundR = groundR;

            const Vec localRadial = unit(offset, centerDir);
            const Vec localTang = unit(cross(b.up, localRadial), tangentDir) * (flock.orbitSpeed >= 0.0 ? 1.0 : -1.0);
            b.cruiseSpeed = 8.2 + randUnit(rng) * 3.4;
            b.velocity = localTang * b.cruiseSpeed;
            b.bank = (flock.orbitSpeed >= 0.0 ? -0.32 : 0.32) * (0.6 + 0.8 * randUnit(rng));
            b.scale = 0.88 + randUnit(rng) * 0.42; // ~1.9..2.8 m soaring wingspan
            b.flapPhase = randUnit(rng) * kTau;
            b.flapFreq = 2.9 + randUnit(rng) * 1.1;
            const bool startGliding = (randUnit(rng) < 0.54);
            b.glideTimer = startGliding ? (1.2 + randUnit(rng) * 3.6) : -(1.0 + randUnit(rng) * 2.4);
            b.flapWeight = startGliding ? 0.0 : 1.0;
            evaluateBirdBones(b, b.curBones);
            b.prevBones = b.curBones;
            birds_.push_back(b);
        }
    }
}

void BirdFlockManager::stepFlocks(const std::vector<Vec>& sources, double dt) {
    constexpr double kSleepDist = 340.0;
    constexpr double kWakeDist = 300.0;

    std::unordered_map<std::uint64_t, Flock*> flockById;
    flockById.reserve(flocks_.size());
    for (auto& f : flocks_) {
        const Vec skyCenter = f.homePos + f.homeUp * f.baseAltitude;
        double minDist = 1e30;
        for (const Vec& src : sources) minDist = std::min(minDist, length(skyCenter - src));
        if (f.dormant) {
            if (minDist < kWakeDist) f.dormant = false;
        } else if (minDist > kSleepDist) {
            f.dormant = true;
        }
        if (!f.dormant && dt > 0.0) {
            f.orbitPhase = std::fmod(f.orbitPhase + f.orbitSpeed * dt, kTau);
        }
        flockById.emplace(f.id, &f);
    }

    if (dt <= 0.0) return;
    ++stepTick_;

    for (std::size_t i = 0; i < birds_.size(); ++i) {
        auto& b = birds_[i];
        const auto it = flockById.find(b.flockId);
        if (it == flockById.end() || it->second->dormant) continue;
        const Flock& f = *it->second;

        const Vec up = unit(b.position);
        b.up = up;

        // 1. Target soaring slot along the flock's sweeping thermal ribbon
        const double ang = f.orbitPhase + b.slotAngle;
        const double wobble = 1.0 + 0.16 * std::sin(2.0 * ang + double(b.id % 7));
        const double rad = std::max(14.0, (f.orbitRadius + b.slotRadius) * wobble);
        const Vec slotOffset = (f.homeEast * std::cos(ang) + f.homeNorth * std::sin(ang)) * rad;
        const Vec slotDir = unit(f.homePos + slotOffset);
        const bool refreshGround = ((b.id + stepTick_) % 12ull) == 0ull || b.cachedGroundR <= 0.0;
        if (refreshGround) {
            b.cachedSlotGroundR = planetRadius + planet_.elevation(slotDir);
            b.cachedGroundR = planetRadius + planet_.elevation(up);
        }
        const double thermalWave = 3.5 * std::sin(ang * 1.5 + double(b.id % 11) * 0.6);
        const double desiredAgl = std::max(14.0, f.baseAltitude + b.altOffset + thermalWave);
        const Vec slotTarget = slotDir * (b.cachedSlotGroundR + desiredAgl);

        Vec steer = (slotTarget - b.position) * 0.85;

        // 2. Boids separation + alignment with nearby flockmates
        Vec sep{};
        Vec align{};
        int neighbors = 0;
        for (std::size_t j = 0; j < birds_.size(); ++j) {
            if (j == i || birds_[j].flockId != b.flockId) continue;
            const Vec diff = b.position - birds_[j].position;
            const double d = length(diff);
            if (d > 1e-4 && d < 14.0) {
                align = align + birds_[j].velocity;
                ++neighbors;
                if (d < 4.2) {
                    sep = sep + diff * ((4.2 - d) / (4.2 * d)) * 9.5;
                }
            }
        }
        if (neighbors > 0) {
            align = align * (1.0 / double(neighbors));
            steer = steer + (align - b.velocity) * 0.55;
        }
        steer = steer + sep;

        // 3. Soft terrain clearance guard
        double curAgl = length(b.position) - b.cachedGroundR;
        if (curAgl < 16.0 && !refreshGround) {
            b.cachedGroundR = planetRadius + planet_.elevation(up);
            curAgl = length(b.position) - b.cachedGroundR;
        }
        if (curAgl < 12.0) {
            steer = steer + up * ((12.0 - curAgl) * 3.8);
        }

        const double maxAccel = 14.0;
        const double steerMag = length(steer);
        if (steerMag > maxAccel) steer = steer * (maxAccel / steerMag);

        const Vec prevVel = b.velocity;
        b.velocity = b.velocity + steer * dt;
        const double spd = length(b.velocity);
        const double clampedSpd = std::clamp(spd, b.cruiseSpeed * 0.72, b.cruiseSpeed * 1.28);
        if (spd > 1e-4) b.velocity = b.velocity * (clampedSpd / spd);

        b.position = b.position + b.velocity * dt;
        b.up = unit(b.position);

        // 4. Aerodynamic banking roll into turns
        const Vec fwd = unit(b.velocity, {0, 1, 0});
        const Vec right0 = unit(cross(fwd, b.up), {1, 0, 0});
        const Vec accel = (b.velocity - prevVel) * (1.0 / std::max(dt, 1e-4));
        const double latAccel = dot(accel, right0);
        const double targetBank = std::clamp(std::atan2(latAccel, 9.81) * 1.35, -0.92, 0.92);
        b.bank += (targetBank - b.bank) * (1.0 - std::exp(-5.0 * dt));

        // 5. Natural flap / soar-glide alternation
        const double climbRate = dot(b.velocity, b.up);
        const bool climbingHard = climbRate > 1.35;
        if (b.glideTimer > 0.0) {
            b.glideTimer -= dt * (climbingHard ? 2.4 : 1.0);
            if (b.glideTimer <= 0.0) {
                std::uint64_t h = baseSeed_ ^ (b.id * 0x9e3779b97f4a7c15ull) ^ std::uint64_t(b.flapPhase * 1000.0);
                b.glideTimer = -(1.4 + randUnit(h) * 2.2);
            }
        } else {
            b.glideTimer += dt;
            if (b.glideTimer >= 0.0 && !climbingHard) {
                std::uint64_t h = baseSeed_ ^ (b.id * 0xbf58476d1ce4e5b9ull) ^ std::uint64_t(b.flapPhase * 1000.0);
                b.glideTimer = 2.2 + randUnit(h) * 3.8;
            }
        }
        const double targetFlap = (b.glideTimer <= 0.0 || climbingHard) ? 1.0 : 0.0;
        b.flapWeight += (targetFlap - b.flapWeight) * (1.0 - std::exp(-6.5 * dt));
        const double activeFreq = b.flapFreq * (climbingHard ? 1.15 : 1.0);
        b.flapPhase = std::fmod(b.flapPhase + kTau * activeFreq * dt * (0.25 + 0.75 * b.flapWeight), kTau);
    }
}

void BirdFlockManager::computeBirdFrame(const Bird& bird, Vec& outRight, Vec& outFwd, Vec& outUp) const {
    const Vec fwd = unit(bird.velocity, {0, 1, 0});
    const Vec up0 = unit(bird.up, {0, 0, 1});
    const Vec right0 = unit(cross(fwd, up0), {1, 0, 0});
    const Vec up1 = unit(cross(right0, fwd), up0);
    const double cb = std::cos(bird.bank), sb = std::sin(bird.bank);
    outRight = right0 * cb - up1 * sb;
    outFwd = fwd;
    outUp = up1 * cb + right0 * sb;
}

void BirdFlockManager::evaluateBirdBones(const Bird& bird,
                                         std::array<GpuSkinMatrix, BirdAsset::kJointCount>& outBones) const {
    Pose pose;
    pose.local.resize(BirdAsset::kJointCount);
    for (std::size_t j = 0; j < BirdAsset::kJointCount; ++j) {
        pose.local[j] = asset_.skeleton.joint(j).bindLocal;
    }

    // Organic aero-elastic flapping + soaring dihedral across the 4-segment wing chain!
    // Downstroke pronates (twists leading edge down) & sweeps slightly forward; upstroke folds wrist smoothly.
    const double ph = bird.flapPhase;
    const double fw = bird.flapWeight;
    const double waveSh  = std::sin(ph) - 0.16 * std::sin(2.0 * ph);
    const double waveEl  = std::sin(ph - 0.45) - 0.12 * std::sin(2.0 * (ph - 0.45));
    const double waveWr  = std::sin(ph - 0.95) - 0.10 * std::sin(2.0 * (ph - 0.95));
    const double waveTip = std::sin(ph - 1.35);

    // Subtle soaring dihedral arch when gliding + smooth dynamic flap when flapping
    const double shRoll  = 0.10 + (0.42 * waveSh  - 0.04) * fw;
    const double elRoll  = -0.04 + (0.28 * waveEl) * fw;
    const double wrRoll  = -0.08 + (0.40 * waveWr) * fw;
    const double tipRoll = 0.05 + (0.22 * waveTip) * fw;

    const double twistSh = 0.08 * std::cos(ph) * fw;
    const double twistWr = 0.16 * std::cos(ph - 0.65) * fw;
    const double sweepWr = -0.10 * std::max(0.0, -waveWr) * fw;

    // Subtle body heave counter-phase to wingbeat + head/tail aerodynamic stabilization
    pose.local[kBoneBody].translation.z += -0.028 * waveSh * fw;
    pose.local[kBoneNeck].rotation = Quat::fromEuler(0.04 * waveSh * fw, 0.0, -bird.bank * 0.12);
    pose.local[kBoneHead].rotation = Quat::fromEuler(-0.04 * waveSh * fw, -bird.bank * 0.25, -bird.bank * 0.18);

    // Tail tilts & fans gently into banked turns as a living aerodynamic rudder
    pose.local[kBoneTailBase].rotation = Quat::fromEuler(-0.05 - 0.06 * waveSh * fw, bird.bank * 0.35, -bird.bank * 0.14);
    const double tailSpread = 0.06 + 0.14 * std::min(1.0, std::abs(bird.bank));
    pose.local[kBoneTailL].rotation = Quat::fromEuler(0.0, 0.0, -tailSpread);
    pose.local[kBoneTailR].rotation = Quat::fromEuler(0.0, 0.0,  tailSpread);

    // Right wing (+X): rotation around +Y (roll) by -angle lifts +X wing UP (+Z)!
    // Wait: let's verify RH rotation around +Y: R_y(theta)*(1,0,0) = (cos, 0, -sin), so -theta lifts +X to +Z!
    // Left wing (-X): R_y(theta)*(-1,0,0) = (-cos, 0, +sin), so +theta lifts -X to +Z!
    pose.local[kBoneShoulderR].rotation = Quat::fromEuler(twistSh,  -shRoll,  0.0);
    pose.local[kBoneElbowR].rotation    = Quat::fromEuler(0.0,      -elRoll,  0.0);
    pose.local[kBoneWristR].rotation    = Quat::fromEuler(twistWr,  -wrRoll,  sweepWr);
    pose.local[kBoneWingTipR].rotation  = Quat::fromEuler(0.0,      -tipRoll, 0.0);

    pose.local[kBoneShoulderL].rotation = Quat::fromEuler(twistSh,   shRoll,  0.0);
    pose.local[kBoneElbowL].rotation    = Quat::fromEuler(0.0,       elRoll,  0.0);
    pose.local[kBoneWristL].rotation    = Quat::fromEuler(twistWr,   wrRoll, -sweepWr);
    pose.local[kBoneWingTipL].rotation  = Quat::fromEuler(0.0,       tipRoll, 0.0);

    SkinningPalette pal;
    computeSkinningPalette(asset_.skeleton, pose, pal);
    for (std::size_t j = 0; j < BirdAsset::kJointCount; ++j) {
        GpuSkinMatrix gm{};
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) gm.m[r * 4 + c] = float(pal.skinMatrices[j].m[r][c]);
        }
        outBones[j] = gm;
    }
}

BirdFlockStats BirdFlockManager::updateGpu(const std::vector<Vec>& spawnSources, Vec focusPos, double dt,
                                           std::vector<GpuSkinnedInstance>& outInstances,
                                           std::vector<GpuSkinMatrix>& outBones) {
    BirdFlockStats stats{};
    if (planet_.preset() != TerrainPreset::Ecology) return stats;

    const double clampedDt = std::clamp(dt, 0.0, 0.05);
    spawnCheckTimer_ -= clampedDt;
    if (spawnCheckTimer_ <= 0.0) {
        despawnFar(spawnSources);
        spawnFlocksNear(spawnSources);
        spawnCheckTimer_ = 0.60;
    }

    if (birds_.empty()) return stats;
    stepFlocks(spawnSources, clampedDt);

    std::unordered_set<std::uint64_t> dormantFlocks;
    for (const auto& f : flocks_) {
        if (f.dormant) dormantFlocks.insert(f.id);
    }

    auto splitVec = [](Vec v, float hi[4], float lo[4], float wHi, float wLo) {
        hi[0] = float(v.x); lo[0] = float(v.x - double(hi[0]));
        hi[1] = float(v.y); lo[1] = float(v.y - double(hi[1]));
        hi[2] = float(v.z); lo[2] = float(v.z - double(hi[2]));
        hi[3] = wHi;        lo[3] = wLo;
    };
    auto copyDir = [](Vec v, float dst[4]) {
        dst[0] = float(v.x); dst[1] = float(v.y); dst[2] = float(v.z); dst[3] = 0.0f;
    };

    outInstances.reserve(outInstances.size() + birds_.size());
    outBones.reserve(outBones.size() + birds_.size() * BirdAsset::kJointCount * 2);

    for (auto& b : birds_) {
        const bool dormant = (dormantFlocks.find(b.flockId) != dormantFlocks.end());
        if (dormant) ++stats.dormantBirds;

        const double dist = length(b.position - focusPos);
        b.lod = (dist < 34.0) ? 0 : (dist < 95.0 ? 1 : 2);
        ++stats.lodCounts[std::size_t(b.lod)];

        if (!dormant && clampedDt > 0.0) {
            evaluateBirdBones(b, b.curBones);
        }

        Vec right, fwd, up;
        computeBirdFrame(b, right, fwd, up);

        const std::uint32_t curOffset = std::uint32_t(outBones.size());
        outBones.insert(outBones.end(), b.curBones.begin(), b.curBones.end());

        const bool hasPrev = !dormant && b.hasPrevFrame;
        const std::uint32_t prevOffset = hasPrev ? std::uint32_t(outBones.size()) : curOffset;
        if (hasPrev) {
            outBones.insert(outBones.end(), b.prevBones.begin(), b.prevBones.end());
        }

        GpuSkinnedInstance gi{};
        splitVec(b.position, gi.originHi, gi.originLo, float(b.scale), 0.0f);
        copyDir(right, gi.right);
        copyDir(fwd, gi.forward);
        copyDir(up, gi.up);
        splitVec(hasPrev ? b.prevOrigin : b.position, gi.prevOriginHi, gi.prevOriginLo,
                 float(hasPrev ? b.prevScale : b.scale), hasPrev ? 1.0f : 0.0f);
        copyDir(hasPrev ? b.prevRight : right, gi.prevRight);
        copyDir(hasPrev ? b.prevForward : fwd, gi.prevForward);
        copyDir(hasPrev ? b.prevUp : up, gi.prevUp);
        gi.lod = std::uint32_t(b.lod);
        gi.boneOffset = curOffset;
        gi.prevBoneOffset = prevOffset;
        gi.species = kSkinnedSpeciesId;
        outInstances.push_back(gi);

        if ((clampedDt > 0.0 && !dormant) || !b.hasPrevFrame) {
            b.hasPrevFrame = true;
            b.prevOrigin = b.position;
            b.prevRight = right;
            b.prevForward = fwd;
            b.prevUp = up;
            b.prevScale = b.scale;
            b.prevBones = b.curBones;
        }
    }

    stats.activeBirds = birds_.size();
    stats.activeFlocks = flocks_.size();
    return stats;
}

BirdFlockStats BirdFlockManager::update(const std::vector<Vec>& spawnSources, double dt, std::vector<Vertex>& outVertices) {
    std::vector<GpuSkinnedInstance> insts;
    std::vector<GpuSkinMatrix> bones;
    const Vec focus = spawnSources.empty() ? Vec{} : spawnSources.front();
    const BirdFlockStats stats = updateGpu(spawnSources, focus, dt, insts, bones);

    // CPU-skinning evaluation for headless test verification (uses LOD2 silhouette to stay fast).
    for (std::size_t idx = 0; idx < insts.size() && idx < birds_.size(); ++idx) {
        const auto& gi = insts[idx];
        const auto& mesh = asset_.meshLods[std::min<std::size_t>(gi.lod, 2)];
        const Vec origin{double(gi.originHi[0]) + double(gi.originLo[0]),
                         double(gi.originHi[1]) + double(gi.originLo[1]),
                         double(gi.originHi[2]) + double(gi.originLo[2])};
        const Vec right{gi.right[0], gi.right[1], gi.right[2]};
        const Vec fwd{gi.forward[0], gi.forward[1], gi.forward[2]};
        const Vec up{gi.up[0], gi.up[1], gi.up[2]};
        const double sc = double(gi.originHi[3]);
        const std::uint64_t mid = (2ull << 62) | birds_[idx].id;

        outVertices.reserve(outVertices.size() + mesh.vertices.size());
        for (const auto& sv : mesh.vertices) {
            Vec lp{}, ln{};
            for (int k = 0; k < 4; ++k) {
                const float w = sv.weights[std::size_t(k)];
                if (w <= 1e-6f) continue;
                const auto& m = bones[gi.boneOffset + sv.joints[std::size_t(k)]].m;
                const double px = m[0] * sv.position.x + m[1] * sv.position.y + m[2] * sv.position.z + m[3];
                const double py = m[4] * sv.position.x + m[5] * sv.position.y + m[6] * sv.position.z + m[7];
                const double pz = m[8] * sv.position.x + m[9] * sv.position.y + m[10] * sv.position.z + m[11];
                const double nx = m[0] * sv.normal.x + m[1] * sv.normal.y + m[2] * sv.normal.z;
                const double ny = m[4] * sv.normal.x + m[5] * sv.normal.y + m[6] * sv.normal.z;
                const double nz = m[8] * sv.normal.x + m[9] * sv.normal.y + m[10] * sv.normal.z;
                lp = lp + Vec{px, py, pz} * double(w);
                ln = ln + Vec{nx, ny, nz} * double(w);
            }
            const Vec wp = origin + (right * lp.x + fwd * lp.y + up * lp.z) * sc;
            const Vec wn = unit(right * ln.x + fwd * ln.y + up * ln.z, up);
            outVertices.push_back(Vertex{wp, wn, sv.color, mid});
        }
    }
    return stats;
}

}  // namespace voxel
