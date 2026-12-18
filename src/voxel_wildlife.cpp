#include "voxel_wildlife.hpp"
#include "voxel_glb.hpp"
#include "snow_tracks.hpp"

#include "../third_party/marching_cases.hpp"

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <unordered_map>
#include <unordered_set>

namespace voxel {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTau = 2.0 * kPi;
constexpr std::uint32_t kFurMaterialCode = 250u;
constexpr std::uint32_t kGlossyMaterialCode = 254u;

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

double smoothstep(double edge0, double edge1, double x) {
    const double t = clamp01((x - edge0) / (edge1 - edge0));
    return t * t * (3.0 - 2.0 * t);
}

Vec lerpVec(Vec a, Vec b, double t) { return a + (b - a) * t; }

std::uint32_t packColor(Vec rgb, std::uint32_t code = kFurMaterialCode) {
    auto byte = [](double v) -> std::uint32_t {
        return std::uint32_t(std::lround(std::clamp(v, 0.0, 1.0) * 255.0));
    };
    return byte(rgb.x) | (byte(rgb.y) << 8) | (byte(rgb.z) << 16) | ((code & 0xffu) << 24);
}

Vec tangentFrame(Vec up, Vec& outEast, Vec& outNorth) {
    const Vec ref = std::abs(up.z) < 0.9 ? Vec{0.0, 0.0, 1.0} : Vec{1.0, 0.0, 0.0};
    outEast = unit(cross(ref, up));
    outNorth = unit(cross(up, outEast));
    return up;
}

double hash3D(double x, double y, double z) {
    const double s = std::sin(x * 127.1 + y * 311.7 + z * 74.7) * 43758.5453123;
    return s - std::floor(s);
}

double valueNoise3D(Vec p) {
    const double ix = std::floor(p.x), iy = std::floor(p.y), iz = std::floor(p.z);
    double fx = p.x - ix, fy = p.y - iy, fz = p.z - iz;
    fx = fx * fx * (3.0 - 2.0 * fx);
    fy = fy * fy * (3.0 - 2.0 * fy);
    fz = fz * fz * (3.0 - 2.0 * fz);
    const double n000 = hash3D(ix, iy, iz),         n100 = hash3D(ix + 1, iy, iz);
    const double n010 = hash3D(ix, iy + 1, iz),     n110 = hash3D(ix + 1, iy + 1, iz);
    const double n001 = hash3D(ix, iy, iz + 1),     n101 = hash3D(ix + 1, iy, iz + 1);
    const double n011 = hash3D(ix, iy + 1, iz + 1), n111 = hash3D(ix + 1, iy + 1, iz + 1);
    const double nx00 = n000 + (n100 - n000) * fx;
    const double nx10 = n010 + (n110 - n010) * fx;
    const double nx01 = n001 + (n101 - n001) * fx;
    const double nx11 = n011 + (n111 - n011) * fx;
    const double nxy0 = nx00 + (nx10 - nx00) * fy;
    const double nxy1 = nx01 + (nx11 - nx01) * fy;
    return nxy0 + (nxy1 - nxy0) * fz;
}

// ============================================================================
// 32-Bone Anatomical Canine Skeleton (+X right, +Y forward, +Z up, paws Z=0)
// Includes: 5-segment Spine, 2-segment Neck, 5-segment Tail,
//           Scapula -> Shoulder -> Elbow -> Wrist/Paw (front),
//           Hip -> Stifle(Knee) -> Hock(Ankle) -> Paw (digitigrade hind).
// ============================================================================
enum WolfJoint : int {
    J_Pelvis = 0,
    J_Lumbar = 1,
    J_Spine = 2,
    J_MidSpine = 3,
    J_Chest = 4,
    J_NeckBase = 5,
    J_NeckUpper = 6,
    J_Head = 7,
    J_Jaw = 8,
    J_EarL = 9,
    J_EarR = 10,
    J_Tail1 = 11,
    J_Tail2 = 12,
    J_Tail3 = 13,
    J_Tail4 = 14,
    J_Tail5 = 15,
    J_ScapulaL = 16,
    J_FrontUpperL = 17,
    J_FrontLowerL = 18,
    J_FrontPawL = 19,
    J_ScapulaR = 20,
    J_FrontUpperR = 21,
    J_FrontLowerR = 22,
    J_FrontPawR = 23,
    J_BackUpperL = 24,
    J_BackLowerL = 25,
    J_BackHockL = 26,
    J_BackPawL = 27,
    J_BackUpperR = 28,
    J_BackLowerR = 29,
    J_BackHockR = 30,
    J_BackPawR = 31,
    J_Count = 32
};

Skeleton makeWolfSkeleton() {
    Skeleton s;
    const int pelvis   = s.addJoint("Pelvis", -1, {{0.0, -0.35, 0.72}});
    const int lumbar   = s.addJoint("Lumbar", pelvis, {{0.0, 0.14, 0.015}});
    const int spine    = s.addJoint("Spine", lumbar, {{0.0, 0.15, 0.015}});
    const int midSpine = s.addJoint("MidSpine", spine, {{0.0, 0.16, 0.015}});
    const int chest    = s.addJoint("Chest", midSpine, {{0.0, 0.18, 0.015}});
    const int neckBase = s.addJoint("NeckBase", chest, {{0.0, 0.12, 0.09}});
    const int neckUp   = s.addJoint("NeckUpper", neckBase, {{0.0, 0.12, 0.08}});
    const int head     = s.addJoint("Head", neckUp, {{0.0, 0.11, 0.07}});
    s.addJoint("Jaw", head, {{0.0, 0.09, -0.045}});
    s.addJoint("EarL", head, {{-0.064, -0.01, 0.09}});
    s.addJoint("EarR", head, {{0.064, -0.01, 0.09}});

    const int t1 = s.addJoint("Tail1", pelvis, {{0.0, -0.10, 0.03}});
    const int t2 = s.addJoint("Tail2", t1, {{0.0, -0.12, -0.03}});
    const int t3 = s.addJoint("Tail3", t2, {{0.0, -0.13, -0.05}});
    const int t4 = s.addJoint("Tail4", t3, {{0.0, -0.13, -0.06}});
    s.addJoint("Tail5", t4, {{0.0, -0.12, -0.06}});

    // Front legs: Scapula -> Shoulder -> Elbow -> Wrist/Paw
    const int scL = s.addJoint("ScapulaL", chest, {{-0.115, -0.02, 0.05}});
    const int flU = s.addJoint("FrontUpperL", scL, {{-0.010, 0.03, -0.10}});
    const int flL = s.addJoint("FrontLowerL", flU, {{0.005, -0.06, -0.31}});
    s.addJoint("FrontPawL", flL, {{0.002, 0.03, -0.34}});

    const int scR = s.addJoint("ScapulaR", chest, {{0.115, -0.02, 0.05}});
    const int frU = s.addJoint("FrontUpperR", scR, {{0.010, 0.03, -0.10}});
    const int frL = s.addJoint("FrontLowerR", frU, {{-0.005, -0.06, -0.31}});
    s.addJoint("FrontPawR", frL, {{-0.002, 0.03, -0.34}});

    // Digitigrade Hind legs: Hip -> Stifle(Knee) -> Hock(Ankle) -> Paw
    const int blU = s.addJoint("BackUpperL", pelvis, {{-0.120, 0.00, -0.02}});
    const int blL = s.addJoint("BackLowerL", blU, {{0.004, 0.08, -0.26}});
    const int blH = s.addJoint("BackHockL", blL, {{0.004, -0.14, -0.20}});
    s.addJoint("BackPawL", blH, {{0.000, 0.03, -0.21}});

    const int brU = s.addJoint("BackUpperR", pelvis, {{0.120, 0.00, -0.02}});
    const int brL = s.addJoint("BackLowerR", brU, {{-0.004, 0.08, -0.26}});
    const int brH = s.addJoint("BackHockR", brL, {{-0.004, -0.14, -0.20}});
    s.addJoint("BackPawR", brH, {{0.000, 0.03, -0.21}});

    s.finalize();
    return s;
}

// ============================================================================
// Pure Noise-Free Smooth Analytical Wolf Skin SDF (100% Watertight, Zero Holes)
// ============================================================================
double smin(double a, double b, double k) {
    const double h = clamp01(0.5 + 0.5 * (b - a) / k);
    return b * (1.0 - h) + a * h - k * h * (1.0 - h);
}

double smax(double a, double b, double k) { return -smin(-a, -b, k); }

double sdTaperedCapsule(Vec p, Vec a, Vec b, double ra, double rb) {
    const Vec pa = p - a, ba = b - a;
    const double h = clamp01(dot(pa, ba) / std::max(dot(ba, ba), 1e-12));
    const double r = ra + (rb - ra) * h;
    return length(pa - ba * h) - r;
}

double sdEllipsoid(Vec p, Vec c, Vec r) {
    const Vec q{(p.x - c.x) / r.x, (p.y - c.y) / r.y, (p.z - c.z) / r.z};
    const double k0 = length(q);
    if (k0 < 1e-9) return -std::min({r.x, r.y, r.z});
    const Vec q2{q.x / r.x, q.y / r.y, q.z / r.z};
    const double k1 = length(q2);
    return k0 * (k0 - 1.0) / k1;
}

// Pure smooth macro SDF (NO high-frequency noise cavities!)
double evalWolfSkinSdf(Vec p) {
    const Vec sym{std::abs(p.x), p.y, p.z};

    // 1. Sculpted athletic torso (pelvis -> tucked waist -> deep chest -> withers)
    double d = sdEllipsoid(p, {0.0, -0.35, 0.72}, {0.145, 0.205, 0.144});
    d = smin(d, sdTaperedCapsule(p, {0.0, -0.33, 0.74}, {0.0, -0.02, 0.76}, 0.134, 0.116), 0.095);
    d = smin(d, sdEllipsoid(p, {0.0, 0.19, 0.74}, {0.168, 0.255, 0.212}), 0.115);
    d = smin(d, sdEllipsoid(p, {0.0, 0.29, 0.865}, {0.138, 0.155, 0.114}), 0.085);

    // 2. Thick muscular neck & shoulder ruff
    d = smin(d, sdTaperedCapsule(p, {0.0, 0.30, 0.80}, {0.0, 0.56, 1.00}, 0.162, 0.112), 0.088);
    d = smin(d, sdEllipsoid(p, {0.0, 0.43, 0.845}, {0.150, 0.155, 0.148}), 0.088);

    // 3. Sculpted wolf head, cheek ruffs, brow ridge, tapered muzzle & concave ears
    double head = sdEllipsoid(p, {0.0, 0.65, 1.04}, {0.112, 0.134, 0.106});
    head = smin(head, sdEllipsoid(sym, {0.094, 0.64, 1.00}, {0.070, 0.084, 0.068}), 0.048);
    head = smin(head, sdEllipsoid(p, {0.0, 0.72, 1.086}, {0.080, 0.064, 0.046}), 0.034);
    head = smin(head, sdTaperedCapsule(p, {0.0, 0.74, 1.028}, {0.0, 1.005, 0.996}, 0.068, 0.030), 0.034);
    head = smin(head, sdEllipsoid(p, {0.0, 1.028, 1.002}, {0.025, 0.023, 0.020}), 0.014);
    head = smin(head, sdTaperedCapsule(p, {0.0, 0.73, 0.978}, {0.0, 0.96, 0.962}, 0.045, 0.020), 0.022);
    // Eye socket recess
    head = smax(head, -sdEllipsoid(sym, {0.066, 0.772, 1.074}, {0.022, 0.025, 0.020}), 0.012);
    // Seamless concave upright wolf ears
    double ear = sdTaperedCapsule(sym, {0.062, 0.635, 1.105}, {0.098, 0.652, 1.275}, 0.048, 0.012);
    ear = smax(ear, -sdTaperedCapsule(sym, {0.066, 0.672, 1.140}, {0.094, 0.682, 1.245}, 0.026, 0.008), 0.012);
    head = smin(head, ear, 0.028);
    d = smin(d, head, 0.058);

    // 4. Plush curved tail seamlessly flowing out of pelvis
    double tail = sdTaperedCapsule(p, {0.0, -0.45, 0.75}, {0.0, -0.64, 0.69}, 0.058, 0.086);
    tail = smin(tail, sdTaperedCapsule(p, {0.0, -0.64, 0.69}, {0.0, -0.84, 0.58}, 0.086, 0.082), 0.038);
    tail = smin(tail, sdTaperedCapsule(p, {0.0, -0.84, 0.58}, {0.0, -1.04, 0.45}, 0.080, 0.024), 0.038);
    d = smin(d, tail, 0.075);

    // 5. Seamless muscular front legs (Scapula/Shoulder -> Elbow -> Wrist -> Splayed Paw)
    double fLeg = sdTaperedCapsule(sym, {0.125, 0.28, 0.73}, {0.118, 0.22, 0.42}, 0.086, 0.048);
    fLeg = smin(fLeg, sdTaperedCapsule(sym, {0.118, 0.22, 0.42}, {0.116, 0.24, 0.11}, 0.047, 0.034), 0.026);
    fLeg = smin(fLeg, sdTaperedCapsule(sym, {0.116, 0.24, 0.11}, {0.116, 0.29, 0.032}, 0.034, 0.038), 0.020);
    fLeg = smin(fLeg, sdEllipsoid(sym, {0.116, 0.305, 0.028}, {0.047, 0.064, 0.029}), 0.020);
    d = smin(d, fLeg, 0.080);

    // 6. Seamless digitigrade hind legs (Thigh -> Knee -> Backward Hock -> Metatarsus -> Paw)
    double bLeg = sdTaperedCapsule(sym, {0.122, -0.35, 0.70}, {0.116, -0.27, 0.44}, 0.096, 0.056);
    bLeg = smin(bLeg, sdTaperedCapsule(sym, {0.116, -0.27, 0.44}, {0.112, -0.41, 0.24}, 0.054, 0.038), 0.030);
    bLeg = smin(bLeg, sdTaperedCapsule(sym, {0.112, -0.41, 0.24}, {0.112, -0.38, 0.032}, 0.036, 0.037), 0.024);
    bLeg = smin(bLeg, sdEllipsoid(sym, {0.112, -0.360, 0.028}, {0.045, 0.060, 0.029}), 0.020);
    d = smin(d, bLeg, 0.090);

    return d;
}

Vec evalWolfSkinGrad(Vec p) {
    const double e = 0.004;
    return unit({
        evalWolfSkinSdf({p.x + e, p.y, p.z}) - evalWolfSkinSdf({p.x - e, p.y, p.z}),
        evalWolfSkinSdf({p.x, p.y + e, p.z}) - evalWolfSkinSdf({p.x, p.y - e, p.z}),
        evalWolfSkinSdf({p.x, p.y, p.z + e}) - evalWolfSkinSdf({p.x, p.y, p.z - e}),
    }, {0, 0, 1});
}

// Fur silhouette length map for clean groomed fur layer on top of solid skin.
double wolfFurLength(Vec p) {
    const double ax = std::abs(p.x);
    if (p.y > 0.82 && p.z > 0.88) return 0.0;
    if (p.z < 0.14) return 0.0;
    const double ruff = smoothstep(0.16, 0.32, p.y) * (1.0 - smoothstep(0.56, 0.70, p.y)) * smoothstep(0.68, 0.86, p.z);
    const double cheeks = smoothstep(0.56, 0.65, p.y) * (1.0 - smoothstep(0.71, 0.79, p.y)) *
                          smoothstep(0.065, 0.11, ax) * smoothstep(0.92, 1.02, p.z);
    const double tail = (1.0 - smoothstep(-0.56, -0.46, p.y)) * smoothstep(-1.06, -0.92, p.y);
    const double dorsal = smoothstep(-0.44, -0.26, p.y) * (1.0 - smoothstep(0.32, 0.48, p.y)) * smoothstep(0.70, 0.84, p.z);
    const double haunch = smoothstep(-0.48, -0.36, p.y) * (1.0 - smoothstep(-0.24, -0.14, p.y)) * smoothstep(0.42, 0.66, p.z);
    return std::min(0.072, 0.044 * ruff + 0.028 * cheeks + 0.056 * tail + 0.024 * dorsal + 0.022 * haunch);
}

Vec wolfFurFlow(Vec p) {
    if (p.y < -0.46) return unit({p.x * 0.18, -0.90, -0.38});
    if (p.y > 0.56 && p.z > 0.92) return unit({p.x * 1.1, -0.88, -0.24});
    if (p.z < 0.54) return unit({p.x * 0.12, -0.42, -0.90});
    return unit({p.x * 0.14, -0.94, -0.28});
}

Vec evalWolfAlbedo(Vec p, Vec normal, double& outCode) {
    outCode = double(kFurMaterialCode);
    const Vec darkSaddle{0.14, 0.135, 0.13};
    const Vec grizzleGrey{0.35, 0.32, 0.28};
    const Vec warmOchre{0.48, 0.40, 0.30};
    const Vec creamWhite{0.73, 0.68, 0.59};
    const Vec pawTan{0.51, 0.43, 0.33};
    const Vec earInner{0.58, 0.45, 0.39};
    const Vec noseBlack{0.035, 0.035, 0.04};

    if (p.y > 0.995 && p.z > 0.975) {
        outCode = double(kGlossyMaterialCode);
        return noseBlack;
    }

    const double mottle = valueNoise3D({p.x * 14.0, p.y * 8.0, p.z * 12.0});
    const double dorsalFactor = smoothstep(0.12, 0.72, normal.z) * smoothstep(0.64, 0.86, p.z);
    const double bellyFactor = smoothstep(-0.15, -0.68, normal.z);

    Vec col = lerpVec(grizzleGrey, warmOchre, smoothstep(0.25, 0.75, mottle));
    const double saddleMask = dorsalFactor * smoothstep(-0.54, -0.24, p.y) * (1.0 - smoothstep(0.54, 0.72, p.y));
    col = lerpVec(col, darkSaddle, saddleMask * 0.86);
    col = lerpVec(col, creamWhite, bellyFactor * 0.78);

    const double cheekMask = smoothstep(0.54, 0.66, p.y) * (1.0 - smoothstep(0.76, 0.86, p.y)) *
                             smoothstep(0.05, 0.11, std::abs(p.x)) * (1.0 - smoothstep(1.03, 1.11, p.z));
    col = lerpVec(col, creamWhite, cheekMask * 0.72);
    if (p.y > 0.76) {
        const double bridge = smoothstep(0.99, 1.04, p.z) * smoothstep(0.76, 0.92, p.y);
        col = lerpVec(col, darkSaddle, bridge * 0.72);
        const double lowerChin = (1.0 - smoothstep(0.97, 1.00, p.z));
        col = lerpVec(col, creamWhite, lowerChin * 0.65);
    }
    if (p.z > 1.11 && p.y > 0.56 && p.y < 0.72) {
        const double frontEar = smoothstep(0.20, 0.75, normal.y);
        col = lerpVec(lerpVec(warmOchre, darkSaddle, smoothstep(1.18, 1.27, p.z)), earInner, frontEar * 0.85);
    }
    if (p.y < -0.48) {
        const double tipDark = smoothstep(-0.80, -1.00, p.y);
        col = lerpVec(col, noseBlack, tipDark * 0.82);
        col = lerpVec(col, darkSaddle, smoothstep(0.15, 0.75, normal.z) * 0.62);
    }
    if (p.z < 0.48) {
        col = lerpVec(col, pawTan, smoothstep(0.48, 0.18, p.z) * 0.78);
    }
    return col;
}

// ============================================================================
// Continuous Smooth Multi-Bone Skinning Weights + Topology Weight Diffusion
// ZERO hard cutoffs -> mathematically impossible for triangles to tear!
// ============================================================================
struct BoneCapsule {
    int joint{};
    Vec a{};
    Vec b{};
    double radius{};
    int side{};   // -1 = Left, 0 = Center, +1 = Right
    int group{};  // 0=Spine/Head, 1=Jaw, 2=Ear, 3=Tail, 4=FrontLeg, 5=BackLeg
};

std::vector<BoneCapsule> makeWolfBoneCapsules() {
    return {
        {J_Pelvis,      {0.0, -0.44, 0.72}, {0.0, -0.26, 0.73}, 0.15, 0, 0},
        {J_Lumbar,      {0.0, -0.26, 0.73}, {0.0, -0.10, 0.75}, 0.14, 0, 0},
        {J_Spine,       {0.0, -0.10, 0.75}, {0.0,  0.05, 0.77}, 0.14, 0, 0},
        {J_MidSpine,    {0.0,  0.05, 0.77}, {0.0,  0.20, 0.78}, 0.16, 0, 0},
        {J_Chest,       {0.0,  0.18, 0.76}, {0.0,  0.36, 0.84}, 0.18, 0, 0},
        {J_NeckBase,    {0.0,  0.35, 0.85}, {0.0,  0.48, 0.94}, 0.14, 0, 0},
        {J_NeckUpper,   {0.0,  0.48, 0.94}, {0.0,  0.60, 1.02}, 0.12, 0, 0},
        {J_Head,        {0.0,  0.60, 1.03}, {0.0,  1.01, 1.01}, 0.11, 0, 0},
        {J_Jaw,         {0.0,  0.72, 0.97}, {0.0,  0.97, 0.96}, 0.04, 0, 1},
        {J_EarL,        {-0.062, 0.635, 1.11}, {-0.098, 0.652, 1.275}, 0.04, -1, 2},
        {J_EarR,        { 0.062, 0.635, 1.11}, { 0.098, 0.652, 1.275}, 0.04,  1, 2},
        {J_Tail1,       {0.0, -0.44, 0.75}, {0.0, -0.56, 0.72}, 0.07, 0, 3},
        {J_Tail2,       {0.0, -0.56, 0.72}, {0.0, -0.69, 0.66}, 0.08, 0, 3},
        {J_Tail3,       {0.0, -0.69, 0.66}, {0.0, -0.82, 0.59}, 0.08, 0, 3},
        {J_Tail4,       {0.0, -0.82, 0.59}, {0.0, -0.94, 0.52}, 0.07, 0, 3},
        {J_Tail5,       {0.0, -0.94, 0.52}, {0.0, -1.06, 0.44}, 0.05, 0, 3},
        {J_ScapulaL,    {-0.115, 0.25, 0.80}, {-0.125, 0.28, 0.70}, 0.09, -1, 4},
        {J_FrontUpperL, {-0.125, 0.28, 0.72}, {-0.118, 0.22, 0.42}, 0.08, -1, 4},
        {J_FrontLowerL, {-0.118, 0.22, 0.42}, {-0.116, 0.24, 0.11}, 0.05, -1, 4},
        {J_FrontPawL,   {-0.116, 0.24, 0.11}, {-0.116, 0.31, 0.02}, 0.05, -1, 4},
        {J_ScapulaR,    { 0.115, 0.25, 0.80}, { 0.125, 0.28, 0.70}, 0.09,  1, 4},
        {J_FrontUpperR, { 0.125, 0.28, 0.72}, { 0.118, 0.22, 0.42}, 0.08,  1, 4},
        {J_FrontLowerR, { 0.118, 0.22, 0.42}, { 0.116, 0.24, 0.11}, 0.05,  1, 4},
        {J_FrontPawR,   { 0.116, 0.24, 0.11}, { 0.116, 0.31, 0.02}, 0.05,  1, 4},
        {J_BackUpperL,  {-0.122, -0.35, 0.70}, {-0.116, -0.27, 0.44}, 0.09, -1, 5},
        {J_BackLowerL,  {-0.116, -0.27, 0.44}, {-0.112, -0.41, 0.24}, 0.06, -1, 5},
        {J_BackHockL,   {-0.112, -0.41, 0.24}, {-0.112, -0.38, 0.07}, 0.05, -1, 5},
        {J_BackPawL,    {-0.112, -0.38, 0.07}, {-0.112, -0.35, 0.02}, 0.05, -1, 5},
        {J_BackUpperR,  { 0.122, -0.35, 0.70}, { 0.116, -0.27, 0.44}, 0.09,  1, 5},
        {J_BackLowerR,  { 0.116, -0.27, 0.44}, { 0.112, -0.41, 0.24}, 0.06,  1, 5},
        {J_BackHockR,   { 0.112, -0.41, 0.24}, { 0.112, -0.38, 0.07}, 0.05,  1, 5},
        {J_BackPawR,    { 0.112, -0.38, 0.07}, { 0.112, -0.35, 0.02}, 0.05,  1, 5},
    };
}

double pointSegmentDist(Vec p, Vec a, Vec b) {
    const Vec pa = p - a, ba = b - a;
    const double h = clamp01(dot(pa, ba) / std::max(dot(ba, ba), 1e-12));
    return length(pa - ba * h);
}

// Smooth continuous bone affinity (NO discontinuous if-cutoffs!).
std::array<double, J_Count> evalContinuousBoneWeights(Vec p, const std::vector<BoneCapsule>& capsules) {
    std::array<double, J_Count> weights{};
    double sum = 0.0;
    for (const auto& c : capsules) {
        double mask = 1.0;
        // Continuous left/right fade across sagittal plane (no hard cliff!)
        if (c.side < 0) mask *= smoothstep(0.03, -0.02, p.x);
        if (c.side > 0) mask *= smoothstep(-0.03, 0.02, p.x);
        // Continuous regional masks
        if (c.group == 1) mask *= smoothstep(1.005, 0.985, p.z) * smoothstep(0.68, 0.74, p.y); // Jaw
        if (c.group == 2) mask *= smoothstep(1.06, 1.12, p.z);                               // Ears
        if (c.group == 3) mask *= smoothstep(-0.36, -0.46, p.y);                             // Tail
        if (c.group == 4) mask *= smoothstep(-0.08, 0.08, p.y);                              // Front legs
        if (c.group == 5) mask *= smoothstep(0.06, -0.10, p.y);                              // Back legs
        if (mask <= 1e-5) continue;

        const double dist = std::max(0.0, pointSegmentDist(p, c.a, c.b) - c.radius * 0.22);
        double w = mask / std::pow(dist + 0.038, 3.8);
        if (c.group >= 4 && p.z < 0.56) w *= 3.0;
        if (c.group == 3 && p.y < -0.52) w *= 3.2;
        if (c.group == 2 && p.z > 1.14) w *= 3.5;

        weights[std::size_t(c.joint)] += w;
        sum += w;
    }
    if (sum < 1e-12) {
        weights[J_Pelvis] = 1.0;
    } else {
        for (double& w : weights) w /= sum;
    }
    return weights;
}

void packTop4Weights(const std::array<double, J_Count>& fullW,
                     std::array<std::uint8_t, 4>& outJoints, std::array<float, 4>& outWeights) {
    double bestW[4] = {0, 0, 0, 0};
    int bestJ[4] = {0, 0, 0, 0};
    for (int j = 0; j < J_Count; ++j) {
        const double w = fullW[std::size_t(j)];
        if (w <= 1e-6) continue;
        int minIdx = 0;
        for (int k = 1; k < 4; ++k) if (bestW[k] < bestW[minIdx]) minIdx = k;
        if (w > bestW[minIdx]) {
            bestW[minIdx] = w;
            bestJ[minIdx] = j;
        }
    }
    const double sum = bestW[0] + bestW[1] + bestW[2] + bestW[3];
    if (sum < 1e-12) {
        outJoints = {J_Pelvis, 0, 0, 0};
        outWeights = {1.0f, 0.0f, 0.0f, 0.0f};
        return;
    }
    for (int k = 0; k < 4; ++k) {
        outJoints[std::size_t(k)] = std::uint8_t(bestJ[k]);
        outWeights[std::size_t(k)] = float(bestW[k] / sum);
    }
}

void appendEyeSphere(SkinnedMesh& mesh, Vec center, double rx, double ry, double rz, Vec col, int slices, int stacks,
                     std::uint8_t joint) {
    const std::uint32_t packed = packColor(col, kGlossyMaterialCode);
    auto pt = [&](int st, int sl) -> std::pair<Vec, Vec> {
        const double phi = -0.5 * kPi + kPi * double(st) / stacks;
        const double th = kTau * double(sl) / slices;
        const Vec d{std::cos(phi) * std::cos(th), std::cos(phi) * std::sin(th), std::sin(phi)};
        return {center + Vec{d.x * rx, d.y * ry, d.z * rz}, unit({d.x / rx, d.y / ry, d.z / rz})};
    };
    const std::array<std::uint8_t, 4> j{joint, 0, 0, 0};
    const std::array<float, 4> w{1.0f, 0.0f, 0.0f, 0.0f};
    for (int st = 0; st < stacks; ++st) {
        for (int sl = 0; sl < slices; ++sl) {
            const auto [p00, n00] = pt(st, sl);
            const auto [p10, n10] = pt(st + 1, sl);
            const auto [p11, n11] = pt(st + 1, sl + 1);
            const auto [p01, n01] = pt(st, sl + 1);
            if (st > 0) {
                mesh.vertices.push_back({p00, n00, packed, j, w});
                mesh.vertices.push_back({p10, n10, packed, j, w});
                mesh.vertices.push_back({p11, n11, packed, j, w});
            }
            if (st + 1 < stacks) {
                mesh.vertices.push_back({p00, n00, packed, j, w});
                mesh.vertices.push_back({p11, n11, packed, j, w});
                mesh.vertices.push_back({p01, n01, packed, j, w});
            }
        }
    }
}

// Emits a sleek, low-profile groomed fur lock lying smoothly along the coat flow on top of the solid skin.
void appendGroomedFurLock(SkinnedMesh& mesh, Vec anchor, Vec surfNormal, Vec baseColor, double furLen,
                          const std::array<std::uint8_t, 4>& j, const std::array<float, 4>& w, std::uint64_t& rng) {
    const Vec flow = wolfFurFlow(anchor);
    // Keep fur streamlined along the body (low lift ~12-18 deg, never porcupine spikes!)
    const Vec dir = unit(flow * 0.92 + surfNormal * (0.16 + 0.08 * randUnit(rng)));
    Vec side = cross(dir, surfNormal);
    if (length(side) < 1e-4) side = cross(dir, {1, 0, 0});
    side = unit(side);

    const double width = furLen * (0.28 + 0.12 * randUnit(rng));
    const double len = furLen * (0.78 + 0.42 * randUnit(rng));
    const Vec pRoot = anchor - surfNormal * 0.005;
    const Vec pMid = pRoot + dir * (len * 0.55) + surfNormal * (len * 0.07);
    const Vec pTip = pRoot + dir * len + surfNormal * (len * 0.02);

    const Vec pL0 = pRoot - side * width;
    const Vec pR0 = pRoot + side * width;
    const Vec pL1 = pMid - side * (width * 0.54);
    const Vec pR1 = pMid + side * (width * 0.54);

    const double tipJitter = 0.90 + 0.20 * randUnit(rng);
    const Vec cRoot = baseColor * 0.74;
    const Vec cMid = baseColor * (1.00 * tipJitter);
    const Vec cTip = (anchor.z > 0.76 && anchor.y > -0.45 && anchor.y < 0.45)
        ? (baseColor * 0.72)
        : Vec{std::min(1.0, baseColor.x * 1.12), std::min(1.0, baseColor.y * 1.08), std::min(1.0, baseColor.z * 1.03)};
    const std::uint32_t colR = packColor(cRoot, kFurMaterialCode);
    const std::uint32_t colM = packColor(cMid, kFurMaterialCode);
    const std::uint32_t colT = packColor(cTip, kFurMaterialCode);

    // Smooth blended normal aligned closely with underlying skin normal so shading blends seamlessly!
    const Vec nSmooth = unit(surfNormal * 0.88 + dir * 0.12);
    mesh.vertices.push_back({pL0, nSmooth, colR, j, w});
    mesh.vertices.push_back({pR0, nSmooth, colR, j, w});
    mesh.vertices.push_back({pR1, nSmooth, colM, j, w});
    mesh.vertices.push_back({pL0, nSmooth, colR, j, w});
    mesh.vertices.push_back({pR1, nSmooth, colM, j, w});
    mesh.vertices.push_back({pL1, nSmooth, colM, j, w});
    mesh.vertices.push_back({pL1, nSmooth, colM, j, w});
    mesh.vertices.push_back({pR1, nSmooth, colM, j, w});
    mesh.vertices.push_back({pTip, nSmooth, colT, j, w});
}

// Builds a 100% solid, watertight, Taubin-smoothed wolf SKIN mesh first, diffuses skinning weights
// across mesh edges (zero tearing!), and then layers clean groomed fur locks on top for LOD0/LOD1.
SkinnedMesh buildWolfLodMesh(double spacing, int furStep, bool withEyes, const std::vector<BoneCapsule>& capsules) {
    const Vec lo{-0.26, -1.12, -0.02};
    const Vec hi{ 0.26,  1.08,  1.32};
    const int nx = int(std::ceil((hi.x - lo.x) / spacing)) + 1;
    const int ny = int(std::ceil((hi.y - lo.y) / spacing)) + 1;
    const int nz = int(std::ceil((hi.z - lo.z) / spacing)) + 1;

    std::vector<float> field(std::size_t(nx) * std::size_t(ny) * std::size_t(nz));
    auto fIdx = [&](int x, int y, int z) -> std::size_t {
        return (std::size_t(z) * std::size_t(ny) + std::size_t(y)) * std::size_t(nx) + std::size_t(x);
    };

    tbb::parallel_for(tbb::blocked_range<int>(0, nz), [&](const tbb::blocked_range<int>& r) {
        for (int z = r.begin(); z != r.end(); ++z) {
            const double pz = lo.z + double(z) * spacing;
            for (int y = 0; y < ny; ++y) {
                const double py = lo.y + double(y) * spacing;
                for (int x = 0; x < nx; ++x) {
                    const double px = lo.x + double(x) * spacing;
                    field[fIdx(x, y, z)] = float(evalWolfSkinSdf({px, py, pz}));
                }
            }
        }
    });

    // 1. Extract indexed watertight Marching Cubes skin mesh (quantized vertex welding)
    struct GridKey {
        std::int64_t x, y, z;
        bool operator==(const GridKey& o) const { return x == o.x && y == o.y && z == o.z; }
    };
    struct GridKeyHash {
        std::size_t operator()(const GridKey& k) const {
            return std::size_t(k.x * 73856093ll) ^ std::size_t(k.y * 19349663ll) ^ std::size_t(k.z * 83492791ll);
        }
    };
    std::unordered_map<GridKey, std::uint32_t, GridKeyHash> weldMap;
    std::vector<Vec> positions;
    std::vector<std::array<std::uint32_t, 3>> triangles;

    auto addWelded = [&](Vec p) -> std::uint32_t {
        const GridKey k{std::llround(p.x * 2000.0), std::llround(p.y * 2000.0), std::llround(p.z * 2000.0)};
        auto it = weldMap.find(k);
        if (it != weldMap.end()) return it->second;
        const auto id = std::uint32_t(positions.size());
        positions.push_back(p);
        weldMap.emplace(k, id);
        return id;
    };

    constexpr int edge[12][2] = {{0,1},{1,3},{3,2},{2,0},{4,5},{5,7},{7,6},{6,4},{0,4},{1,5},{2,6},{3,7}};
    constexpr int corner[8] = {0, 1, 3, 2, 4, 5, 7, 6}; // VTK marchingCases cyclic corner bit order!
    for (int z = 0; z < nz - 1; ++z) {
        for (int y = 0; y < ny - 1; ++y) {
            for (int x = 0; x < nx - 1; ++x) {
                double val[8];
                for (int c = 0; c < 8; ++c) {
                    val[c] = field[fIdx(x + (c & 1), y + ((c >> 1) & 1), z + ((c >> 2) & 1))];
                }
                int mask = 0;
                for (int i = 0; i < 8; ++i) if (val[corner[i]] < 0.0) mask |= (1 << i);
                if (mask == 0 || mask == 255) continue;

                const Vec cellOrigin{lo.x + double(x) * spacing, lo.y + double(y) * spacing, lo.z + double(z) * spacing};
                const auto& table = marchingCases[mask];
                for (int k = 0; table[k] >= 0; k += 3) {
                    Vec p[3];
                    for (int i = 0; i < 3; ++i) {
                        const int a = edge[table[k + i]][0], b = edge[table[k + i]][1];
                        const Vec u{double(a & 1), double((a >> 1) & 1), double(a >> 2)};
                        const Vec v{double(b & 1), double((b >> 1) & 1), double(b >> 2)};
                        const double denom = val[a] - val[b];
                        const double f = std::abs(denom) > 1e-12 ? clamp01(val[a] / denom) : 0.5;
                        p[i] = cellOrigin + (u + (v - u) * f) * spacing;
                    }
                    const Vec faceN = cross(p[1] - p[0], p[2] - p[0]);
                    if (dot(faceN, faceN) < 1e-15) continue;
                    const Vec centroid = (p[0] + p[1] + p[2]) * (1.0 / 3.0);
                    if (dot(faceN, evalWolfSkinGrad(centroid)) < 0.0) std::swap(p[1], p[2]);
                    const std::uint32_t i0 = addWelded(p[0]);
                    const std::uint32_t i1 = addWelded(p[1]);
                    const std::uint32_t i2 = addWelded(p[2]);
                    if (i0 != i1 && i1 != i2 && i2 != i0) triangles.push_back({i0, i1, i2});
                }
            }
        }
    }

    const std::size_t vCount = positions.size();
    std::vector<std::vector<std::uint32_t>> adj(vCount);
    for (const auto& t : triangles) {
        adj[t[0]].push_back(t[1]); adj[t[0]].push_back(t[2]);
        adj[t[1]].push_back(t[0]); adj[t[1]].push_back(t[2]);
        adj[t[2]].push_back(t[0]); adj[t[2]].push_back(t[1]);
    }
    for (auto& nb : adj) {
        std::sort(nb.begin(), nb.end());
        nb.erase(std::unique(nb.begin(), nb.end()), nb.end());
    }

    // 2. Two-pass Taubin Volume-Preserving Mesh Smoothing (silky-smooth studio skin!)
    auto taubinStep = [&](double lambda) {
        std::vector<Vec> next = positions;
        for (std::size_t i = 0; i < vCount; ++i) {
            if (adj[i].empty()) continue;
            Vec avg{};
            for (const auto j : adj[i]) avg = avg + positions[j];
            avg = avg * (1.0 / double(adj[i].size()));
            next[i] = positions[i] + (avg - positions[i]) * lambda;
        }
        positions.swap(next);
    };
    taubinStep(0.48); taubinStep(-0.50);
    taubinStep(0.45); taubinStep(-0.47);

    // 3. Recompute exact area-weighted smooth vertex normals from the welded watertight skin
    std::vector<Vec> normals(vCount, {0, 0, 0});
    for (const auto& t : triangles) {
        const Vec fn = cross(positions[t[1]] - positions[t[0]], positions[t[2]] - positions[t[0]]);
        normals[t[0]] = normals[t[0]] + fn;
        normals[t[1]] = normals[t[1]] + fn;
        normals[t[2]] = normals[t[2]] + fn;
    }
    for (std::size_t i = 0; i < vCount; ++i) {
        normals[i] = unit(normals[i], evalWolfSkinGrad(positions[i]));
    }

    // 4. Compute continuous bone weights + 3 passes of mesh-topology weight diffusion (ZERO tearing!)
    std::vector<std::array<double, J_Count>> fullWeights(vCount);
    for (std::size_t i = 0; i < vCount; ++i) {
        fullWeights[i] = evalContinuousBoneWeights(positions[i], capsules);
    }
    std::vector<std::array<double, J_Count>> nextWeights(vCount);
    for (int pass = 0; pass < 3; ++pass) {
        for (std::size_t i = 0; i < vCount; ++i) {
            if (adj[i].empty()) { nextWeights[i] = fullWeights[i]; continue; }
            const double invN = 1.0 / double(adj[i].size());
            double sum = 0.0;
            for (int b = 0; b < J_Count; ++b) {
                double nbSum = 0.0;
                for (const auto nb : adj[i]) nbSum += fullWeights[nb][std::size_t(b)];
                const double blended = fullWeights[i][std::size_t(b)] * 0.55 + (nbSum * invN) * 0.45;
                nextWeights[i][std::size_t(b)] = blended;
                sum += blended;
            }
            if (sum > 1e-12) for (double& w : nextWeights[i]) w /= sum;
        }
        fullWeights.swap(nextWeights);
    }

    // Pre-pack per-vertex albedo, joints, weights
    std::vector<std::uint32_t> colors(vCount);
    std::vector<Vec> albedos(vCount);
    std::vector<std::array<std::uint8_t, 4>> vJoints(vCount);
    std::vector<std::array<float, 4>> vWeights(vCount);
    for (std::size_t i = 0; i < vCount; ++i) {
        double code = double(kFurMaterialCode);
        albedos[i] = evalWolfAlbedo(positions[i], normals[i], code);
        colors[i] = packColor(albedos[i], std::uint32_t(code));
        packTop4Weights(fullWeights[i], vJoints[i], vWeights[i]);
    }

    // 5. Emit 100% solid watertight skin triangles FIRST
    SkinnedMesh mesh;
    mesh.vertices.reserve(triangles.size() * 3 + (furStep > 0 ? triangles.size() : 0));
    for (const auto& t : triangles) {
        for (int k = 0; k < 3; ++k) {
            const auto vi = t[std::size_t(k)];
            mesh.vertices.push_back({positions[vi], normals[vi], colors[vi], vJoints[vi], vWeights[vi]});
        }
    }

    // 6. Layer clean groomed 3D fur locks ON TOP of the solid skin (LOD0 & LOD1 only)
    if (furStep > 0) {
        std::uint64_t rng = 0x71a9c00du ^ std::uint64_t(furStep * 97);
        for (std::size_t i = 0; i < vCount; i += std::size_t(furStep)) {
            const double fl = wolfFurLength(positions[i]);
            if (fl < (furStep > 10 ? 0.036 : 0.022)) continue;
            appendGroomedFurLock(mesh, positions[i], normals[i], albedos[i], fl, vJoints[i], vWeights[i], rng);
        }
    }

    // 7. Glossy amber wolf eyes tucked cleanly inside the sculpted eye sockets
    if (withEyes) {
        const Vec eyeAmber{0.88, 0.58, 0.10};
        const Vec pupilBlack{0.02, 0.02, 0.025};
        appendEyeSphere(mesh, {-0.066, 0.774, 1.074}, 0.016, 0.017, 0.015, eyeAmber, 10, 6, J_Head);
        appendEyeSphere(mesh, { 0.066, 0.774, 1.074}, 0.016, 0.017, 0.015, eyeAmber, 10, 6, J_Head);
        appendEyeSphere(mesh, {-0.072, 0.785, 1.075}, 0.008, 0.008, 0.008, pupilBlack, 8, 5, J_Head);
        appendEyeSphere(mesh, { 0.072, 0.785, 1.075}, 0.008, 0.008, 0.008, pupilBlack, 8, 5, J_Head);
    }
    return mesh;
}

// ============================================================================
// Biomechanical 32-Bone Zero-Clipping Canine Motion Clips (for Motion Matching!)
// ============================================================================
JointTrack makePeriodicTrack(const Skeleton& skel, int joint, double duration, int samples,
                             const std::function<Transform(double phase, const Transform& bind)>& eval) {
    JointTrack track;
    track.joint = joint;
    track.keys.reserve(std::size_t(samples + 1));
    const Transform bind = skel.joint(std::size_t(joint)).bindLocal;
    for (int i = 0; i <= samples; ++i) {
        const double phase = double(i) / samples;
        track.keys.push_back({phase * duration, eval(phase, bind)});
    }
    return track;
}

Transform offsetRot(const Transform& bind, double pitchX, double yawY, double rollZ, Vec dPos = {}) {
    return {bind.translation + dPos, (bind.rotation * Quat::fromEuler(pitchX, yawY, rollZ)).normalized(), bind.scale};
}

// Anatomically constrained 4-segment canine leg waveforms (ZERO front/hind clipping!):
// Front leg: Scapula glides subtly, Shoulder swings [-ampBack..+ampFwd], Elbow bends BACKWARD (-X),
//            Wrist folds BACKWARD (-X) during swing and flattens during stance.
// Hind leg:  Hip swings [-ampBack..+ampFwd] (clamped so hind paw stays behind Y=+0.02!),
//            Stifle/Knee bends FORWARD (+X), Hock bends BACKWARD (-X), Paw stays level.
void evalFrontLeg(double p, double stanceFrac, double ampFwd, double ampBack, double liftAmp,
                  double& scapPitch, double& shPitch, double& elbPitch, double& pawPitch) {
    p = p - std::floor(p);
    if (p < stanceFrac) {
        const double s = p / stanceFrac;
        const double sweep = ampFwd - (ampFwd + ampBack) * s;
        const double cushion = std::sin(s * kPi);
        scapPitch = sweep * 0.24;
        shPitch   = sweep * 0.76;
        elbPitch  = -0.10 * cushion;
        pawPitch  =  0.08 * cushion;
    } else {
        const double s = (p - stanceFrac) / (1.0 - stanceFrac);
        const double smoothS = 0.5 - 0.5 * std::cos(s * kPi);
        const double sweep = -ampBack + (ampFwd + ampBack) * smoothS;
        const double lift = std::sin(s * kPi);
        const double earlyLift = std::sin(std::pow(s, 0.80) * kPi);
        scapPitch = sweep * 0.24;
        shPitch   = sweep * 0.76;
        // Moderate, natural elbow flexion (never rigid 90-deg L-bracket!)
        elbPitch  = -liftAmp * 0.62 * earlyLift;
        pawPitch  = -liftAmp * 0.42 * lift;
    }
}

void evalHindLeg(double p, double stanceFrac, double ampFwd, double ampBack, double liftAmp,
                 double& hipPitch, double& kneePitch, double& hockPitch, double& pawPitch) {
    p = p - std::floor(p);
    if (p < stanceFrac) {
        const double s = p / stanceFrac;
        const double sweep = ampFwd - (ampFwd + ampBack) * s;
        const double cushion = std::sin(s * kPi);
        hipPitch  = sweep;
        kneePitch =  0.14 * cushion;
        hockPitch = -0.16 * cushion;
        pawPitch  =  0.06 * cushion;
    } else {
        const double s = (p - stanceFrac) / (1.0 - stanceFrac);
        const double smoothS = 0.5 - 0.5 * std::cos(s * kPi);
        const double sweep = -ampBack + (ampFwd + ampBack) * smoothS;
        const double lift = std::sin(s * kPi);
        const double earlyLift = std::sin(std::pow(s, 0.80) * kPi);
        hipPitch  = sweep;
        // Coordinated digitigrade fold: knee forward (+), hock backward (-), paw tucked cleanly below hock
        kneePitch =  liftAmp * 0.56 * earlyLift;
        hockPitch = -liftAmp * 0.62 * earlyLift;
        pawPitch  =  liftAmp * 0.25 * lift;
    }
}

AnimationClip makeIdleClip(const Skeleton& skel, bool alert) {
    AnimationClip clip{alert ? "AlertIdle" : "Idle", 3.4, true, {}};
    const double crouch = alert ? 0.045 : 0.0;
    clip.tracks.push_back(makePeriodicTrack(skel, J_Pelvis, clip.duration, 24, [=](double p, const Transform& b) {
        return offsetRot(b, alert ? -0.04 : 0.0, 0.0, 0.0, {0.0, 0.0, -crouch + 0.005 * std::sin(p * kTau)});
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_Chest, clip.duration, 24, [=](double p, const Transform& b) {
        const double br = std::sin(p * kTau);
        return offsetRot(b, (alert ? -0.08 : 0.0) + 0.018 * br, 0.0, 0.0, {0.0, 0.0, 0.006 * br});
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_NeckBase, clip.duration, 24, [=](double p, const Transform& b) {
        return offsetRot(b, (alert ? 0.10 : 0.0) - 0.02 * std::sin(p * kTau), 0.0, (alert ? 0.02 : 0.05) * std::sin(p * kTau * 0.5));
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_NeckUpper, clip.duration, 24, [=](double p, const Transform& b) {
        return offsetRot(b, (alert ? 0.06 : 0.0) + 0.015 * std::cos(p * kTau), 0.0, (alert ? 0.02 : 0.06) * std::sin(p * kTau * 0.5 + 0.3));
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_Head, clip.duration, 24, [=](double p, const Transform& b) {
        return offsetRot(b, 0.015 * std::cos(p * kTau), 0.0, (alert ? 0.02 : 0.07) * std::sin(p * kTau * 0.5 + 0.5));
    }));
    for (int t = 0; t < 5; ++t) {
        const double lag = double(t) * 0.45;
        clip.tracks.push_back(makePeriodicTrack(skel, J_Tail1 + t, clip.duration, 24, [=](double p, const Transform& b) {
            const double basePitch = (t == 0 && alert) ? 0.18 : -0.02;
            const double amp = alert ? 0.04 : (0.08 + 0.025 * t);
            return offsetRot(b, basePitch + 0.02 * std::sin(p * kTau - lag), 0.0, amp * std::sin(p * kTau - lag));
        }));
    }
    return clip;
}

AnimationClip makeGaitClip(const Skeleton& skel, const char* name, double duration, double stanceFrac,
                           std::array<double, 4> phaseOff, double fFwd, double fBack, double fLift,
                           double bFwd, double bBack, double bLift,
                           double bounceZ, double spinePitch, double spineYaw, double turnBias) {
    AnimationClip clip{name, duration, true, {}};
    const int samples = 28;
    const bool isGallop = (spinePitch > 0.10);

    clip.tracks.push_back(makePeriodicTrack(skel, J_Pelvis, duration, samples, [=](double p, const Transform& b) {
        const double zOff = isGallop ? (bounceZ * std::sin(p * kTau - 0.35)) : (bounceZ * std::cos(p * 2.0 * kTau));
        const double pitch = isGallop ? (spinePitch * 0.48 * std::sin(p * kTau + 0.2)) : (0.025 * std::sin(p * 2.0 * kTau));
        const double roll = (isGallop ? 0.03 : 0.04) * std::sin(p * kTau) - turnBias * 0.12;
        return offsetRot(b, pitch, roll, 0.0, {0.0, 0.0, zOff});
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_Lumbar, duration, samples, [=](double p, const Transform& b) {
        const double pitch = isGallop ? (spinePitch * 0.45 * std::cos(p * kTau)) : (0.015 * std::sin(p * 2.0 * kTau));
        return offsetRot(b, pitch, 0.0, spineYaw * 0.7 * std::sin(p * kTau) + turnBias * 0.14);
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_Spine, duration, samples, [=](double p, const Transform& b) {
        const double pitch = isGallop ? (spinePitch * 0.48 * std::cos(p * kTau - 0.12)) : (0.015 * std::sin(p * 2.0 * kTau - 0.2));
        return offsetRot(b, pitch, 0.0, spineYaw * 0.9 * std::sin(p * kTau - 0.2) + turnBias * 0.16);
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_MidSpine, duration, samples, [=](double p, const Transform& b) {
        const double pitch = isGallop ? (spinePitch * 0.42 * std::cos(p * kTau - 0.24)) : (0.015 * std::sin(p * 2.0 * kTau - 0.4));
        return offsetRot(b, pitch, 0.0, spineYaw * 0.8 * std::sin(p * kTau - 0.35) + turnBias * 0.15);
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_Chest, duration, samples, [=](double p, const Transform& b) {
        const double pitch = isGallop ? (-spinePitch * 0.35 * std::cos(p * kTau - 0.3)) : (-0.02 * std::sin(p * 2.0 * kTau));
        return offsetRot(b, pitch, 0.0, -spineYaw * 0.6 * std::sin(p * kTau) + turnBias * 0.12);
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_NeckBase, duration, samples, [=](double p, const Transform& b) {
        const double lean = isGallop ? -0.11 : -0.03;
        return offsetRot(b, lean + 0.05 * std::sin(p * (isGallop ? kTau : 2.0 * kTau) - 0.3), 0.0, turnBias * 0.10);
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_NeckUpper, duration, samples, [=](double p, const Transform& b) {
        const double lean = isGallop ? -0.05 : -0.01;
        return offsetRot(b, lean - 0.03 * std::sin(p * (isGallop ? kTau : 2.0 * kTau) - 0.3), 0.0, turnBias * 0.08);
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_Head, duration, samples, [=](double p, const Transform& b) {
        const double level = isGallop ? 0.14 : 0.03;
        return offsetRot(b, level - 0.04 * std::sin(p * (isGallop ? kTau : 2.0 * kTau) - 0.3), 0.0, 0.0);
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_Jaw, duration, samples, [=](double p, const Transform& b) {
        const double pant = isGallop ? (-0.12 - 0.04 * std::sin(p * 2.0 * kTau)) : (-0.02 * std::sin(p * 2.0 * kTau));
        return offsetRot(b, pant, 0.0, 0.0);
    }));

    // 5-segment fluid tail counterbalance wave
    for (int t = 0; t < 5; ++t) {
        const double lag = double(t) * 0.42;
        clip.tracks.push_back(makePeriodicTrack(skel, J_Tail1 + t, duration, samples, [=](double p, const Transform& b) {
            const double lift = isGallop ? (t == 0 ? 0.18 : 0.04) : (t == 0 ? 0.05 : 0.01);
            const double pOsc = (isGallop ? 0.09 : 0.03) * std::sin(p * kTau - lag);
            const double yOsc = (0.06 + 0.02 * t) * std::sin(p * kTau - lag) - turnBias * (0.16 - 0.02 * t);
            return offsetRot(b, lift + pOsc, 0.0, yOsc);
        }));
    }

    // Front Left & Right (Scapula -> Shoulder -> Elbow -> Wrist/Paw)
    for (int side = 0; side < 2; ++side) {
        const int jScap = side == 0 ? J_ScapulaL : J_ScapulaR;
        const int jUp   = side == 0 ? J_FrontUpperL : J_FrontUpperR;
        const int jLow  = side == 0 ? J_FrontLowerL : J_FrontLowerR;
        const int jPaw  = side == 0 ? J_FrontPawL : J_FrontPawR;
        const double off = phaseOff[std::size_t(side)];
        clip.tracks.push_back(makePeriodicTrack(skel, jScap, duration, samples, [=](double p, const Transform& b) {
            double sc, sh, el, pw; evalFrontLeg(p + off, stanceFrac, fFwd, fBack, fLift, sc, sh, el, pw);
            return offsetRot(b, sc, 0.0, 0.0);
        }));
        clip.tracks.push_back(makePeriodicTrack(skel, jUp, duration, samples, [=](double p, const Transform& b) {
            double sc, sh, el, pw; evalFrontLeg(p + off, stanceFrac, fFwd, fBack, fLift, sc, sh, el, pw);
            return offsetRot(b, sh, 0.0, 0.0);
        }));
        clip.tracks.push_back(makePeriodicTrack(skel, jLow, duration, samples, [=](double p, const Transform& b) {
            double sc, sh, el, pw; evalFrontLeg(p + off, stanceFrac, fFwd, fBack, fLift, sc, sh, el, pw);
            return offsetRot(b, el, 0.0, 0.0);
        }));
        clip.tracks.push_back(makePeriodicTrack(skel, jPaw, duration, samples, [=](double p, const Transform& b) {
            double sc, sh, el, pw; evalFrontLeg(p + off, stanceFrac, fFwd, fBack, fLift, sc, sh, el, pw);
            return offsetRot(b, pw, 0.0, 0.0);
        }));
    }

    // Hind Left & Right (Hip -> Stifle -> Hock -> Paw) -- strict non-clipping envelope!
    for (int side = 0; side < 2; ++side) {
        const int jUp   = side == 0 ? J_BackUpperL : J_BackUpperR;
        const int jLow  = side == 0 ? J_BackLowerL : J_BackLowerR;
        const int jHock = side == 0 ? J_BackHockL : J_BackHockR;
        const int jPaw  = side == 0 ? J_BackPawL : J_BackPawR;
        const double off = phaseOff[std::size_t(2 + side)];
        clip.tracks.push_back(makePeriodicTrack(skel, jUp, duration, samples, [=](double p, const Transform& b) {
            double hp, kn, hk, pw; evalHindLeg(p + off, stanceFrac, bFwd, bBack, bLift, hp, kn, hk, pw);
            return offsetRot(b, hp, 0.0, 0.0);
        }));
        clip.tracks.push_back(makePeriodicTrack(skel, jLow, duration, samples, [=](double p, const Transform& b) {
            double hp, kn, hk, pw; evalHindLeg(p + off, stanceFrac, bFwd, bBack, bLift, hp, kn, hk, pw);
            return offsetRot(b, kn, 0.0, 0.0);
        }));
        clip.tracks.push_back(makePeriodicTrack(skel, jHock, duration, samples, [=](double p, const Transform& b) {
            double hp, kn, hk, pw; evalHindLeg(p + off, stanceFrac, bFwd, bBack, bLift, hp, kn, hk, pw);
            return offsetRot(b, hk, 0.0, 0.0);
        }));
        clip.tracks.push_back(makePeriodicTrack(skel, jPaw, duration, samples, [=](double p, const Transform& b) {
            double hp, kn, hk, pw; evalHindLeg(p + off, stanceFrac, bFwd, bBack, bLift, hp, kn, hk, pw);
            return offsetRot(b, pw, 0.0, 0.0);
        }));
    }
    return clip;
}

AnimationClip makeHowlClip(const Skeleton& skel) {
    AnimationClip clip{"Howl", 3.4, false, {}};
    auto env = [](double p) {
        if (p < 0.22) return 0.5 - 0.5 * std::cos(p / 0.22 * kPi);
        if (p < 0.76) return 1.0;
        return 0.5 + 0.5 * std::cos((p - 0.76) / 0.24 * kPi);
    };
    clip.tracks.push_back(makePeriodicTrack(skel, J_Pelvis, clip.duration, 24, [=](double p, const Transform& b) {
        return offsetRot(b, 0.05 * env(p), 0.0, 0.0, {0.0, 0.0, -0.03 * env(p)});
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_Chest, clip.duration, 24, [=](double p, const Transform& b) {
        return offsetRot(b, 0.14 * env(p), 0.0, 0.0);
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_NeckBase, clip.duration, 24, [=](double p, const Transform& b) {
        return offsetRot(b, 0.26 * env(p), 0.0, 0.0);
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_NeckUpper, clip.duration, 24, [=](double p, const Transform& b) {
        return offsetRot(b, 0.24 * env(p), 0.0, 0.0);
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_Head, clip.duration, 24, [=](double p, const Transform& b) {
        return offsetRot(b, 0.38 * env(p), 0.0, 0.0);
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_Jaw, clip.duration, 24, [=](double p, const Transform& b) {
        const double e = env(p);
        return offsetRot(b, -0.32 * e - 0.035 * e * std::sin(p * 14.0 * kPi), 0.0, 0.0);
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_EarL, clip.duration, 24, [=](double p, const Transform& b) {
        return offsetRot(b, -0.28 * env(p), 0.0, 0.18 * env(p));
    }));
    clip.tracks.push_back(makePeriodicTrack(skel, J_EarR, clip.duration, 24, [=](double p, const Transform& b) {
        return offsetRot(b, -0.28 * env(p), 0.0, -0.18 * env(p));
    }));
    return clip;
}

}  // namespace

WolfAsset makeWolfAsset() {
    // 0. Priority: SIGGRAPH 2018 MANN (Mode-Adaptive Neural Networks for Quadruped Motion Control)
    //    real Wolf.fbx (wolf_mann.glb) + pre-trained 8-expert neural weights (mann_weights.bin).
    const std::array<std::pair<const char*, const char*>, 3> kMannPairs{{
        {"assets/wolf_mann.glb", "assets/mann_weights.bin"},
        {"../assets/wolf_mann.glb", "../assets/mann_weights.bin"},
        {"../../assets/wolf_mann.glb", "../../assets/mann_weights.bin"},
    }};
    for (const auto& [glbPath, binPath] : kMannPairs) {
        if (!std::filesystem::exists(glbPath) || !std::filesystem::exists(binPath)) continue;
        GlbSkinnedAsset glb;
        WolfAsset asset;
        if (loadGlbSkinnedAsset(glbPath, glb, true, nullptr, true) && glb.skeleton.jointCount() > 0 && !glb.mesh.vertices.empty() &&
            asset.mann.load(binPath)) {
            asset.skeleton = std::move(glb.skeleton);
            asset.mannBinding = buildMannSkeletonBinding(asset.skeleton, asset.mann, &glb.mesh);
            if (asset.mannBinding.valid) {
                asset.usingMann = true;
                asset.meshLods[0] = std::move(glb.mesh);
                const std::filesystem::path p0(glbPath);
                const auto stem = (p0.parent_path() / p0.stem()).string();
                const auto ext = p0.extension().string();
                GlbSkinnedAsset glb1, glb2;
                if (std::filesystem::exists(stem + "_lod1" + ext) && loadGlbSkinnedAsset(stem + "_lod1" + ext, glb1, true, nullptr, true) &&
                    !glb1.mesh.vertices.empty()) {
                    asset.meshLods[1] = std::move(glb1.mesh);
                } else {
                    asset.meshLods[1] = asset.meshLods[0];
                }
                if (std::filesystem::exists(stem + "_lod2" + ext) && loadGlbSkinnedAsset(stem + "_lod2" + ext, glb2, true, nullptr, true) &&
                    !glb2.mesh.vertices.empty()) {
                    asset.meshLods[2] = std::move(glb2.mesh);
                } else {
                    asset.meshLods[2] = asset.meshLods[1];
                }
                return asset;
            }
        }
    }

    // 1. Auto-load artist-made external GLB asset (e.g. from Blender/Sketchfab) if present.
    const std::array<const char*, 6> kCandidates{
        "assets/wolf.glb",
        "assets/lion.glb",
        "../assets/wolf.glb",
        "../../assets/wolf.glb",
        "../assets/lion.glb",
        "../../assets/lion.glb",
    };
    for (const char* path : kCandidates) {
        if (!std::filesystem::exists(path)) continue;
        GlbSkinnedAsset glb;
        if (loadGlbSkinnedAsset(path, glb, true) && glb.skeleton.jointCount() > 0 && !glb.mesh.vertices.empty()) {
            WolfAsset asset;
            asset.skeleton = std::move(glb.skeleton);
            asset.meshLods[0] = std::move(glb.mesh);

            // Auto-load companion LOD1 / LOD2 GLBs if exported (e.g. lion_lod1.glb, lion_lod2.glb)
            const std::filesystem::path p0(path);
            const auto stem = (p0.parent_path() / p0.stem()).string();
            const auto ext = p0.extension().string();
            GlbSkinnedAsset glb1, glb2;
            if (std::filesystem::exists(stem + "_lod1" + ext) && loadGlbSkinnedAsset(stem + "_lod1" + ext, glb1, true) &&
                !glb1.mesh.vertices.empty()) {
                asset.meshLods[1] = std::move(glb1.mesh);
            } else {
                asset.meshLods[1] = asset.meshLods[0];
            }
            if (std::filesystem::exists(stem + "_lod2" + ext) && loadGlbSkinnedAsset(stem + "_lod2" + ext, glb2, true) &&
                !glb2.mesh.vertices.empty()) {
                asset.meshLods[2] = std::move(glb2.mesh);
            } else {
                asset.meshLods[2] = asset.meshLods[1];
            }

            auto lowerStr = [](std::string s) {
                for (char& c : s) c = char(std::tolower(static_cast<unsigned char>(c)));
                return s;
            };
            auto pickClip = [&](const std::vector<const char*>& keys) -> const AnimationClip* {
                for (const char* kw : keys) {
                    for (const auto& c : glb.clips) {
                        if (lowerStr(c.name).find(kw) != std::string::npos) return &c;
                    }
                }
                return glb.clips.empty() ? nullptr : &glb.clips.front();
            };

            const AnimationClip emptyClip{"Bind", 1.0, true, {}};
            const auto* cIdle = pickClip({"idle", "survey", "stand", "breath"});
            const auto* cWalk = pickClip({"walk", "patrol"});
            const auto* cTrot = pickClip({"trot", "walk"});
            const auto* cCanter = pickClip({"canter", "run", "gallop"});
            const auto* cRun = pickClip({"gallop", "run", "sprint"});
            const auto* cHowl = pickClip({"howl", "roar", "idle"});

            asset.idleClip      = cIdle ? *cIdle : emptyClip;
            asset.alertIdleClip = cIdle ? *cIdle : emptyClip;
            asset.walkClip      = cWalk ? *cWalk : asset.idleClip;
            asset.trotClip      = cTrot ? *cTrot : asset.walkClip;
            asset.canterClip    = cCanter ? *cCanter : asset.trotClip;
            asset.runClip       = cRun ? *cRun : asset.canterClip;
            asset.howlClip      = cHowl ? *cHowl : asset.idleClip;

            asset.motionDb.clear();
            asset.motionDb.addClip(asset.skeleton, asset.idleClip,   0.00, 0.0, 0.0, 30);
            asset.motionDb.addClip(asset.skeleton, asset.walkClip,   1.65, 0.0, 0.0, 30);
            asset.motionDb.addClip(asset.skeleton, asset.trotClip,   3.85, 0.0, 0.0, 30);
            asset.motionDb.addClip(asset.skeleton, asset.canterClip, 5.60, 0.0, 0.0, 30);
            asset.motionDb.addClip(asset.skeleton, asset.runClip,    7.40, 0.0, 0.0, 30);
            return asset;
        }
    }

    // 2. Fallback: built-in 32-bone watertight Taubin-smoothed SDF wolf.
    WolfAsset asset;
    asset.skeleton = makeWolfSkeleton();
    const auto capsules = makeWolfBoneCapsules();

    // 3 watertight Taubin-smoothed SDF skin LODs (no 3D fur cards yet -- pure solid sculpted skin + shader fur):
    asset.meshLods[0] = buildWolfLodMesh(0.016, 0, true,  capsules);
    asset.meshLods[1] = buildWolfLodMesh(0.026, 0, true,  capsules);
    asset.meshLods[2] = buildWolfLodMesh(0.044, 0, false, capsules);

    // Build rich 32-bone canine motion library & populate 30 Hz Motion Matching database!
    asset.idleClip      = makeIdleClip(asset.skeleton, false);
    asset.alertIdleClip = makeIdleClip(asset.skeleton, true);
    asset.walkClip      = makeGaitClip(asset.skeleton, "Walk",   0.92, 0.64, {0.00, 0.50, 0.25, 0.75},
                                       0.28, 0.26, 0.44,  0.24, 0.26, 0.42,  0.012, 0.03, 0.06, 0.0);
    asset.trotClip      = makeGaitClip(asset.skeleton, "Trot",   0.56, 0.52, {0.00, 0.50, 0.50, 0.00},
                                       0.40, 0.36, 0.62,  0.34, 0.38, 0.58,  0.026, 0.05, 0.05, 0.0);
    asset.canterClip    = makeGaitClip(asset.skeleton, "Canter", 0.46, 0.44, {0.00, 0.24, 0.54, 0.78},
                                       0.50, 0.44, 0.76,  0.40, 0.48, 0.72,  0.044, 0.14, 0.04, 0.0);
    asset.runClip       = makeGaitClip(asset.skeleton, "Gallop", 0.38, 0.38, {0.00, 0.16, 0.52, 0.70},
                                       0.58, 0.52, 0.88,  0.44, 0.56, 0.82,  0.062, 0.22, 0.03, 0.0);
    asset.howlClip      = makeHowlClip(asset.skeleton);

    const auto walkTurnL   = makeGaitClip(asset.skeleton, "WalkTurnL",   0.92, 0.64, {0.00, 0.50, 0.25, 0.75},
                                          0.26, 0.24, 0.44,  0.22, 0.24, 0.42,  0.012, 0.03, 0.06,  1.0);
    const auto walkTurnR   = makeGaitClip(asset.skeleton, "WalkTurnR",   0.92, 0.64, {0.00, 0.50, 0.25, 0.75},
                                          0.26, 0.24, 0.44,  0.22, 0.24, 0.42,  0.012, 0.03, 0.06, -1.0);
    const auto trotTurnL   = makeGaitClip(asset.skeleton, "TrotTurnL",   0.56, 0.52, {0.00, 0.50, 0.50, 0.00},
                                          0.38, 0.34, 0.60,  0.32, 0.36, 0.56,  0.024, 0.05, 0.05,  1.0);
    const auto trotTurnR   = makeGaitClip(asset.skeleton, "TrotTurnR",   0.56, 0.52, {0.00, 0.50, 0.50, 0.00},
                                          0.38, 0.34, 0.60,  0.32, 0.36, 0.56,  0.024, 0.05, 0.05, -1.0);
    const auto gallopTurnL = makeGaitClip(asset.skeleton, "GallopTurnL", 0.38, 0.38, {0.00, 0.16, 0.52, 0.70},
                                          0.54, 0.48, 0.84,  0.42, 0.52, 0.78,  0.058, 0.20, 0.03,  1.0);
    const auto gallopTurnR = makeGaitClip(asset.skeleton, "GallopTurnR", 0.38, 0.38, {0.00, 0.16, 0.52, 0.70},
                                          0.54, 0.48, 0.84,  0.42, 0.52, 0.78,  0.058, 0.20, 0.03, -1.0);

    asset.motionDb.clear();
    asset.motionDb.addClip(asset.skeleton, asset.idleClip,      0.00,  0.0, 0.0, 30);
    asset.motionDb.addClip(asset.skeleton, asset.alertIdleClip, 0.00,  0.0, 1.0, 30);
    asset.motionDb.addClip(asset.skeleton, asset.walkClip,      1.65,  0.0, 0.0, 30);
    asset.motionDb.addClip(asset.skeleton, walkTurnL,           1.55,  1.2, 0.0, 30);
    asset.motionDb.addClip(asset.skeleton, walkTurnR,           1.55, -1.2, 0.0, 30);
    asset.motionDb.addClip(asset.skeleton, asset.trotClip,      3.85,  0.0, 0.0, 30);
    asset.motionDb.addClip(asset.skeleton, trotTurnL,           3.50,  1.5, 0.0, 30);
    asset.motionDb.addClip(asset.skeleton, trotTurnR,           3.50, -1.5, 0.0, 30);
    asset.motionDb.addClip(asset.skeleton, asset.canterClip,    5.60,  0.0, 0.0, 30);
    asset.motionDb.addClip(asset.skeleton, asset.runClip,       7.40,  0.0, 0.0, 30);
    asset.motionDb.addClip(asset.skeleton, gallopTurnL,         6.80,  1.8, 0.0, 30);
    asset.motionDb.addClip(asset.skeleton, gallopTurnR,         6.80, -1.8, 0.0, 30);

    return asset;
}

struct WildlifeManager::MannArena {
    tbb::task_arena arena;
    int threads{};
    explicit MannArena(int n) : arena(n), threads(n) {}
};

WildlifeManager::WildlifeManager(const Planet& planet, std::uint64_t seed, int animationThreads)
    : planet_(planet),
      baseSeed_(seed),
      rngState_(seed ^ 0x576f6c665061636bull),
      asset_(makeWolfAsset()),
      animation_(animationThreads),
      mannArena_(std::make_unique<MannArena>(std::max(4, std::min(8, animationThreads > 4 ? animationThreads : 6)))) {
    constexpr int mannPaws[]{9,14,19,23};
    constexpr int proceduralPaws[]{J_FrontPawR,J_FrontPawL,J_BackPawR,J_BackPawL};
    const auto& skeleton=asset_.skeleton;
    snowJoints_.resize(skeleton.jointCount());
    for (unsigned paw=0; paw<snowPawJoints_.size(); ++paw) {
        const int joint=asset_.usingMann ? asset_.mannBinding.mannToSkel[mannPaws[paw]] : proceduralPaws[paw];
        snowPawJoints_[paw]=joint;
        if (joint<0 || std::size_t(joint)>=skeleton.jointCount()) continue;
        for (std::size_t j=0; j<skeleton.jointCount(); ++j) {
            for (int ancestor=int(j); ancestor>=0; ancestor=skeleton.joint(ancestor).parent) {
                if (ancestor!=joint) continue;
                snowJoints_[j]={paw,1};
                break;
            }
        }
        const int ankle=skeleton.joint(joint).parent;
        if (ankle>=0) snowJoints_[ankle]={paw,.55};
    }
}

WildlifeManager::~WildlifeManager() = default;

void WildlifeManager::reset() {
    wolves_.clear();
    instances_.clear();
    playerControl_ = {};
    nextWolfId_ = 1;
    nextPackId_ = 1;
    spawnCheckTimer_ = 0.0;
}

double WildlifeManager::nextRand() { return randUnit(rngState_); }

bool WildlifeManager::isGrasslandBiomeAt(Vec dir, double elevation) const {
    if (planet_.preset() != TerrainPreset::Ecology) return false;
    const auto climate = planet_.climate(dir, elevation);
    const Biome biome = climate.biome();
    if (biome == Biome::Snow)
        return climate.temperature > -19 && elevation < climate.snowline + 720;
    if (biome != Biome::Grassland && biome != Biome::Forest && biome != Biome::Gobi) return false;
    const auto bands = vegetationElevationBands(climate, elevation);
    return bands.grass > 0.35;
}

bool WildlifeManager::isGrasslandHabitat(Vec dir, double& outElevation) const {
    if (planet_.preset() != TerrainPreset::Ecology) return false;
    // Fast single-sample biome reject before computing 5-sample finite-difference slope normal.
    const double elev = planet_.elevation(dir);
    outElevation = elev;
    if (!isGrasslandBiomeAt(dir, elev)) return false;
    const auto surface = planet_.sampleSurface(dir, 1.0, true);
    outElevation = surface.elevation;
    return dot(surface.normal, dir) >= 0.76;
}

Vec WildlifeManager::randomGrasslandPoint(Vec origin, double minDist, double maxDist) {
    const Vec up = unit(origin);
    Vec east, north;
    tangentFrame(up, east, north);
    for (int attempt = 0; attempt < 24; ++attempt) {
        const double angle = nextRand() * kTau;
        const double dist = minDist + (maxDist - minDist) * std::sqrt(nextRand());
        const Vec candDir = unit(origin + (east * std::cos(angle) + north * std::sin(angle)) * dist);
        double elev = 0.0;
        if (isGrasslandHabitat(candDir, elev)) return candDir * (planetRadius + elev);
    }
    return origin;
}

void WildlifeManager::spawnPacksNear(const std::vector<Vec>& invokers) {
    // Ecological cube-sphere grassland distribution (matching Invoker 1's sparse pack density
    // across every grassland region on the planet, without a tiny global cap starving other areas).
    constexpr double kHabitatTileSize = 110.0;
    constexpr double kSpawnRadius = 96.0;
    constexpr double kPackOccupancy = 0.42;
    constexpr double kPackSpacing = 52.0;
    constexpr std::size_t kMaxTotalWolves = 64u;

    if (invokers.empty() || wolves_.size() >= kMaxTotalWolves) return;

    struct TileHash {
        std::size_t operator()(const HabitatTileKey& k) const {
            std::uint64_t h = (std::uint64_t(std::uint32_t(k.u)) << 32) | std::uint32_t(k.v);
            h ^= std::uint64_t(k.face) * 0xabc98388fb8fac03ull;
            return std::size_t(splitmix64(h));
        }
    };
    auto tileEdge = [kHabitatTileSize](int index) {
        return std::clamp(double(index) * kHabitatTileSize, -planetRadius, planetRadius);
    };
    auto tileIndexAt = [kHabitatTileSize](double coord) {
        return int(std::floor(std::clamp(coord, -planetRadius, std::nextafter(planetRadius, 0.0)) / kHabitatTileSize));
    };
    auto cubeFaceDir = [](int face, double uCoord, double vCoord) {
        Vec d{};
        const int axis = face / 2;
        d[axis] = (face & 1) ? -planetRadius : planetRadius;
        d[(axis + 1) % 3] = uCoord;
        d[(axis + 2) % 3] = vCoord;
        return unit(d);
    };

    std::unordered_set<HabitatTileKey, TileHash> occupiedTiles;
    occupiedTiles.reserve(wolves_.size());
    for (const auto& w : wolves_) occupiedTiles.insert(w.tileKey);

    struct CandidatePack {
        HabitatTileKey key{};
        Vec packDir{};
        std::uint64_t seed{};
        double approxDist{};
    };
    std::unordered_map<HabitatTileKey, CandidatePack, TileHash> candidates;

    const double maxSourceRadius = planetRadius + planet_.elevationRange().upper + kSpawnRadius + 120.0;
    const double seamMargin = (kSpawnRadius + 2.0 * kHabitatTileSize) * 2.0 / planetRadius;
    const double uvExtent = 2.0 * (kSpawnRadius + kHabitatTileSize);

    for (const Vec& src : invokers) {
        if (length(src) > maxSourceRadius) continue;
        const Vec dir = unit(src);
        const Vec absDir{std::abs(dir.x), std::abs(dir.y), std::abs(dir.z)};
        const double major = std::max({absDir.x, absDir.y, absDir.z});
        for (int axis = 0; axis < 3; ++axis) {
            const double proj = absDir[axis];
            if (proj < 1e-6 || major - proj > seamMargin) continue;
            const int face = axis * 2 + (dir[axis] < 0.0 ? 1 : 0);
            const double u = dir[(axis + 1) % 3] * planetRadius / proj;
            const double v = dir[(axis + 2) % 3] * planetRadius / proj;
            const int uMin = tileIndexAt(u - uvExtent), uMax = tileIndexAt(u + uvExtent);
            const int vMin = tileIndexAt(v - uvExtent), vMax = tileIndexAt(v + uvExtent);
            for (int ty = vMin; ty <= vMax; ++ty) {
                for (int tx = uMin; tx <= uMax; ++tx) {
                    const HabitatTileKey key{face, tx, ty};
                    if (occupiedTiles.find(key) != occupiedTiles.end()) continue;

                    std::uint64_t h = baseSeed_ ^ 0x576f6c6654696c65ull ^
                                      ((std::uint64_t(std::uint32_t(tx)) << 32) | std::uint32_t(ty)) ^
                                      (std::uint64_t(face) * 0xabc98388fb8fac03ull);
                    splitmix64(h);
                    // Sparse ecological scattering across grassland tiles (~58% occupied).
                    if (randUnit(h) >= kPackOccupancy) continue;

                    const double u0 = tileEdge(tx), u1 = tileEdge(tx + 1);
                    const double v0 = tileEdge(ty), v1 = tileEdge(ty + 1);
                    const double uPos = u0 + (u1 - u0) * (0.15 + 0.70 * randUnit(h));
                    const double vPos = v0 + (v1 - v0) * (0.15 + 0.70 * randUnit(h));
                    const Vec packDir = cubeFaceDir(face, uPos, vPos);
                    const double approxDist = length(packDir - dir) * planetRadius;
                    if (approxDist > kSpawnRadius + 45.0) continue;

                    auto it = candidates.find(key);
                    if (it == candidates.end()) {
                        candidates.emplace(key, CandidatePack{key, packDir, h, approxDist});
                    } else if (approxDist < it->second.approxDist) {
                        it->second.approxDist = approxDist;
                    }
                }
            }
        }
    }

    if (candidates.empty()) return;
    std::vector<CandidatePack> ordered;
    ordered.reserve(candidates.size());
    for (const auto& [k, cand] : candidates) ordered.push_back(cand);
    std::sort(ordered.begin(), ordered.end(), [](const CandidatePack& a, const CandidatePack& b) {
        return a.approxDist < b.approxDist;
    });

    auto findJointFuzzy = [&](const std::vector<const char*>& keys) -> int {
        for (const char* kw : keys) {
            for (std::size_t ji = 0; ji < asset_.skeleton.jointCount(); ++ji) {
                std::string n = asset_.skeleton.joint(ji).name;
                for (char& c : n) c = char(std::tolower(static_cast<unsigned char>(c)));
                if (n.find(kw) != std::string::npos) return int(ji);
            }
        }
        return -1;
    };
    const int jPelvis   = findJointFuzzy({"pelvis", "hips", "root"});
    const int jLumbar   = findJointFuzzy({"lumbar"});
    const int jSpine    = findJointFuzzy({"spine"});
    const int jMidSpine = findJointFuzzy({"midspine", "spine1", "spine.001"});
    const int jChest    = findJointFuzzy({"chest", "spine2", "spine.002"});
    const int jNeck     = findJointFuzzy({"neckbase", "neck"});
    const int jNeckUp   = findJointFuzzy({"neckupper", "neck1", "neck.001"});
    const int jHead     = findJointFuzzy({"head"});
    const int jEarL     = findJointFuzzy({"earl", "ear.l", "ear_l"});
    const int jEarR     = findJointFuzzy({"earr", "ear.r", "ear_r"});
    const int jTail1    = findJointFuzzy({"tail1", "tail", "tail.001"});
    const int jTail2    = findJointFuzzy({"tail2", "tail.002"});
    const int jTail3    = findJointFuzzy({"tail3", "tail.003"});
    const int jTail4    = findJointFuzzy({"tail4", "tail.004"});
    const int jTail5    = findJointFuzzy({"tail5", "tail.005"});

    for (auto& cand : ordered) {
        if (wolves_.size() >= kMaxTotalWolves) break;
        double elev = 0.0;
        if (!isGrasslandHabitat(cand.packDir, elev)) continue;
        const Vec packCenter = cand.packDir * (planetRadius + elev);

        double minSrcDist = 1e30;
        for (const Vec& src : invokers) minSrcDist = std::min(minSrcDist, length(packCenter - src));
        if (minSrcDist > kSpawnRadius) continue;

        bool tooCloseToOtherPack = false;
        for (const auto& w : wolves_) {
            if (length(w.homePos - packCenter) < kPackSpacing || length(w.position - packCenter) < kPackSpacing * 0.75) {
                tooCloseToOtherPack = true;
                break;
            }
        }
        if (tooCloseToOtherPack) continue;

        std::uint64_t tileRng = cand.seed;
        const std::uint64_t packId = nextPackId_++;
        const int packSize = std::min<int>(2 + int(randUnit(tileRng) * 3.0), int(kMaxTotalWolves - wolves_.size()));
        const Vec packUp = unit(packCenter);
        Vec pEast, pNorth;
        tangentFrame(packUp, pEast, pNorth);
        const Vec initialWaypoint = randomGrasslandPoint(packCenter, 14.0, 44.0);

        for (int m = 0; m < packSize; ++m) {
            const double a = (kTau * double(m)) / std::max(1, packSize) + randUnit(tileRng) * 0.6;
            const double r = (m == 0) ? 0.0 : (2.8 + randUnit(tileRng) * 4.5);
            Vec spawnDir = unit(packCenter + (pEast * std::cos(a) + pNorth * std::sin(a)) * r);
            double memberElev = elev;
            if (!isGrasslandHabitat(spawnDir, memberElev)) {
                spawnDir = cand.packDir;
                memberElev = elev;
            }
            const Vec spawnPos = spawnDir * (planetRadius + memberElev);
            const Vec sUp = unit(spawnPos);
            const Vec sNormal = planet_.sampleSurface(spawnDir, 0.0, true).normal;
            Vec sEast, sNorth;
            tangentFrame(sUp, sEast, sNorth);
            const double heading = randUnit(tileRng) * kTau;

            WolfAgent agent;
            agent.id = nextWolfId_++;
            agent.packId = packId;
            agent.tileKey = cand.key;
            agent.isAlpha = (m == 0);
            agent.dormant = false;
            agent.position = spawnPos;
            agent.homePos = packCenter;
            agent.up = sUp;
            agent.groundNormal = (dot(sNormal, sUp) > 0.80) ? sNormal : sUp;
            agent.forward = unit(sEast * std::cos(heading) + sNorth * std::sin(heading));
            agent.waypoint = initialWaypoint;
            // wolf_mann.glb raw shoulder height is ~0.40 m (medium dog); 1.95x yields true adult grey wolf
            // dimensions (~0.75-0.88 m shoulder height, ~1.05-1.25 m ear height, ~1.85-2.15 m nose-to-tail).
            const double baseScale = asset_.usingMann ? 1.95 : 1.0;
            agent.scale = baseScale * (agent.isAlpha ? (1.05 + randUnit(tileRng) * 0.07) : (0.92 + randUnit(tileRng) * 0.12));
            if (asset_.usingMann) {
                agent.mann.initialize(asset_.mann, &asset_.mannBinding);
                agent.mann.idleClock = randUnit(tileRng) * 120.0;
                agent.mann.idleSeed = randUnit(tileRng) * kTau;
            }
            agent.stateTimer = 2.0 + randUnit(tileRng) * 6.0;
            agent.howlCooldown = 12.0 + randUnit(tileRng) * 25.0;
            agent.behavior = agent.isAlpha ? WolfBehavior::Patrol : WolfBehavior::FollowAlpha;
            wolves_.push_back(agent);

            AnimatedInstance inst;
            inst.id = agent.id;
            inst.motionId = (1ull << 62) | agent.id;
            inst.skeleton = &asset_.skeleton;
            inst.mesh = &asset_.meshLods[0];
            inst.motionMatcher.enabled = true;
            inst.motionMatcher.database = &asset_.motionDb;
            inst.motionMatcher.searchInterval = 0.09;
            inst.motionMatcher.searchCooldown = randUnit(tileRng) * 0.09;
            inst.inertializer.halfLife = 0.14;
            inst.locomotion.syncPhase = randUnit(tileRng);
            inst.procedural.pelvisJoint    = jPelvis;
            inst.procedural.lumbarJoint    = jLumbar;
            inst.procedural.spineJoint     = jSpine;
            inst.procedural.midSpineJoint  = jMidSpine;
            inst.procedural.chestJoint     = jChest;
            inst.procedural.neckJoint      = jNeck;
            inst.procedural.neckUpperJoint = jNeckUp;
            inst.procedural.headJoint      = jHead;
            inst.procedural.earLJoint      = jEarL;
            inst.procedural.earRJoint      = jEarR;
            inst.procedural.tailBaseJoint  = jTail1;
            inst.procedural.tailMidJoint   = jTail2;
            inst.procedural.tailMid2Joint  = jTail3;
            inst.procedural.tailTipJoint   = jTail4;
            inst.procedural.tailTip2Joint  = jTail5;
            instances_.push_back(std::move(inst));
        }
        occupiedTiles.insert(cand.key);
    }
}

void WildlifeManager::despawnFar(const std::vector<Vec>& invokers) {
    constexpr double kDespawnDist = 210.0;
    if (invokers.empty() && !playerControl_.active) {
        wolves_.clear();
        instances_.clear();
        return;
    }
    std::size_t write = 0;
    for (std::size_t i = 0; i < wolves_.size(); ++i) {
        const bool keepControlled = playerControl_.active && wolves_[i].id == playerControl_.wolfId;
        double minDist = 1e30;
        for (const Vec& inv : invokers) minDist = std::min(minDist, length(wolves_[i].position - inv));
        if (keepControlled || minDist <= kDespawnDist) {
            if (write != i) {
                wolves_[write] = wolves_[i];
                instances_[write] = std::move(instances_[i]);
            }
            ++write;
        }
    }
    wolves_.resize(write);
    instances_.resize(write);
}

void WildlifeManager::stepBehavior(double dt, const std::vector<Vec>& spawnSources,
                                   const std::vector<Vec>& threatSources) {
    constexpr double kSleepDist = 120.0;
    constexpr double kWakeDist = 110.0;
    constexpr double kAlertDist = 24.0;
    constexpr double kFleeDist = 9.5;
    constexpr double kSafeDist = 36.0;
    constexpr double kWalkSpeed = 1.65;
    constexpr double kTrotSpeed = 3.85;
    constexpr double kRunSpeed = 7.40;

    for (std::size_t i = 0; i < wolves_.size(); ++i) {
        auto& w = wolves_[i];
        auto& inst = instances_[i];
        const bool controlled = playerControl_.active && w.id == playerControl_.wolfId;

        // Closest observer/Invoker drives LOD and active vs dormant hibernation range.
        double closestViewDist = 1e30;
        for (const Vec& src : spawnSources) {
            closestViewDist = std::min(closestViewDist, length(src - w.position));
        }

        // Progressive LOD selection (LOD0 < 18m, LOD1 18..48m, LOD2 > 48m); controlled wolf stays LOD0.
        w.lod = controlled ? 0 : (closestViewDist < 18.0 ? 0 : (closestViewDist < 48.0 ? 1 : 2));
        inst.mesh = &asset_.meshLods[std::size_t(w.lod)];

        // Hibernate beyond kSleepDist from all active Invokers/camera (hysteresis wake at kWakeDist):
        // automatically stops acting/moving until an Invoker returns, or despawns beyond kDespawnDist.
        if (controlled) {
            w.dormant = false;
        } else if (w.dormant) {
            if (closestViewDist < kWakeDist) w.dormant = false;
        } else if (closestViewDist > kSleepDist) {
            w.dormant = true;
        }
        if (w.dormant) {
            w.speed = 0.0;
            w.prevSpeed = 0.0;
            w.yawRate = 0.0;
            w.desiredSpeed = 0.0;
            w.desiredTurnCmd = 0.0;
            w.desiredStyles = {1.0, 0.0, 0.0, 0.0, 0.0, 0.0};
            w.up = unit(w.position);
            w.forward = unit(w.forward - w.up * dot(w.forward, w.up), w.forward);
            inst.worldOrigin = w.position;
            inst.worldUp = w.up;
            inst.worldForward = w.forward;
            inst.worldRight = unit(cross(w.forward, w.up));
            inst.worldScale = w.scale;
            inst.motionMatcher.playRate = 0.0;
            continue;
        }

        w.stateTimer -= dt;
        w.howlCooldown = std::max(0.0, w.howlCooldown - dt);

        // Closest THREAT (real Invokers only, NEVER free camera!) drives Alert/Flee/LookAt.
        double closestInvDist = 1e30;
        Vec closestInv{};
        for (const Vec& inv : threatSources) {
            const double d = length(inv - w.position);
            if (d < closestInvDist) {
                closestInvDist = d;
                closestInv = inv;
            }
        }

        const Vec up = unit(w.position);
        w.up = up;
        Vec desiredDir = w.forward;
        double desiredSpeed = 0.0;

        if (controlled) {
            if (playerControl_.desiredSpeed > 0.05 && length(playerControl_.desiredWorldDir) > 1e-4) {
                Vec proj = playerControl_.desiredWorldDir - up * dot(playerControl_.desiredWorldDir, up);
                if (length(proj) > 1e-4) desiredDir = unit(proj);
                desiredSpeed = std::clamp(playerControl_.desiredSpeed, 0.0, 8.2);
                w.behavior = desiredSpeed > 5.0 ? WolfBehavior::Flee
                           : (desiredSpeed > 2.4 ? WolfBehavior::Trot : WolfBehavior::Patrol);
            } else if (playerControl_.wantHowl) {
                w.behavior = WolfBehavior::Howl;
                desiredSpeed = 0.0;
            } else {
                w.behavior = WolfBehavior::Idle;
                desiredSpeed = 0.0;
            }
        } else {
            const WolfAgent* alpha = nullptr;
            for (const auto& other : wolves_) {
                if (other.packId == w.packId && other.isAlpha) {
                    alpha = &other;
                    break;
                }
            }
            if (!alpha) w.isAlpha = true;

            if (closestInvDist < kFleeDist) {
                w.behavior = WolfBehavior::Flee;
                w.stateTimer = std::max(w.stateTimer, 3.0);
            } else if (closestInvDist < kAlertDist && w.behavior != WolfBehavior::Flee) {
                w.behavior = WolfBehavior::Alert;
                w.stateTimer = std::max(w.stateTimer, 1.8);
            } else if (w.behavior == WolfBehavior::Flee && closestInvDist > kSafeDist) {
                w.behavior = w.isAlpha ? WolfBehavior::Patrol : WolfBehavior::FollowAlpha;
                w.stateTimer = 4.0 + nextRand() * 5.0;
            } else if (w.behavior == WolfBehavior::Alert && closestInvDist > kAlertDist + 6.0) {
                w.behavior = w.isAlpha ? WolfBehavior::Patrol : WolfBehavior::FollowAlpha;
                w.stateTimer = 3.0 + nextRand() * 5.0;
            }

            if (w.stateTimer <= 0.0 && w.behavior != WolfBehavior::Flee && w.behavior != WolfBehavior::Alert) {
                if (w.isAlpha) {
                    const double r = nextRand();
                    if (w.howlCooldown <= 0.0 && r < 0.15) {
                        w.behavior = WolfBehavior::Howl;
                        w.stateTimer = asset_.howlClip.duration;
                        w.howlCooldown = 24.0 + nextRand() * 28.0;
                    } else if (r < 0.38) {
                        w.behavior = WolfBehavior::Idle;
                        w.stateTimer = 2.5 + nextRand() * 4.5;
                    } else if (r < 0.78) {
                        w.behavior = WolfBehavior::Patrol;
                        w.waypoint = randomGrasslandPoint(w.homePos, 14.0, 44.0);
                        w.stateTimer = 8.0 + nextRand() * 10.0;
                    } else {
                        w.behavior = WolfBehavior::Trot;
                        w.waypoint = randomGrasslandPoint(w.homePos, 20.0, 56.0);
                        w.stateTimer = 6.0 + nextRand() * 7.0;
                    }
                } else {
                    const double distAlpha = alpha ? length(alpha->position - w.position) : 0.0;
                    if (alpha && alpha->behavior == WolfBehavior::Howl && w.howlCooldown <= 0.0 && nextRand() < 0.55) {
                        w.behavior = WolfBehavior::Howl;
                        w.stateTimer = asset_.howlClip.duration;
                        w.howlCooldown = 22.0 + nextRand() * 26.0;
                    } else if (distAlpha > 10.0) {
                        w.behavior = WolfBehavior::FollowAlpha;
                        w.stateTimer = 3.0 + nextRand() * 4.0;
                    } else if (nextRand() < 0.35) {
                        w.behavior = WolfBehavior::Idle;
                        w.stateTimer = 2.0 + nextRand() * 3.5;
                    } else {
                        w.behavior = WolfBehavior::FollowAlpha;
                        w.stateTimer = 4.0 + nextRand() * 5.0;
                    }
                }
            }

            switch (w.behavior) {
                case WolfBehavior::Idle:
                case WolfBehavior::Howl:
                    desiredSpeed = 0.0;
                    break;
                case WolfBehavior::Alert: {
                    desiredSpeed = 0.0;
                    Vec toThreat = closestInv - w.position;
                    toThreat = toThreat - up * dot(toThreat, up);
                    if (length(toThreat) > 0.2) desiredDir = unit(toThreat);
                    break;
                }
                case WolfBehavior::Flee: {
                    Vec away = w.position - closestInv;
                    away = away - up * dot(away, up);
                    if (length(away) > 0.2) desiredDir = unit(away);
                    desiredSpeed = kRunSpeed;
                    break;
                }
                case WolfBehavior::Patrol:
                case WolfBehavior::Trot: {
                    Vec toWp = w.waypoint - w.position;
                    toWp = toWp - up * dot(toWp, up);
                    if (length(toWp) < 3.5) {
                        w.behavior = WolfBehavior::Idle;
                        w.stateTimer = 2.0 + nextRand() * 4.0;
                        desiredSpeed = 0.0;
                    } else {
                        desiredDir = unit(toWp);
                        desiredSpeed = (w.behavior == WolfBehavior::Trot) ? kTrotSpeed : kWalkSpeed;
                    }
                    break;
                }
                case WolfBehavior::FollowAlpha: {
                    if (alpha) {
                        const Vec alphaRight = unit(cross(alpha->forward, up), {1, 0, 0});
                        const double slotAngle = double(w.id % 5) * 1.25;
                        const Vec offset = alphaRight * (std::cos(slotAngle) * 4.2) - alpha->forward * (3.0 + std::sin(slotAngle) * 2.2);
                        Vec toSlot = (alpha->position + offset) - w.position;
                        toSlot = toSlot - up * dot(toSlot, up);
                        const double d = length(toSlot);
                        if (d > 1.8) {
                            desiredDir = unit(toSlot);
                            desiredSpeed = d > 14.0 ? kRunSpeed * 0.92 : (d > 6.5 ? kTrotSpeed : kWalkSpeed * 1.15);
                        }
                    }
                    break;
                }
            }

            // Pack separation
            Vec sep{};
            for (std::size_t j = 0; j < wolves_.size(); ++j) {
                if (j == i) continue;
                Vec diff = w.position - wolves_[j].position;
                diff = diff - up * dot(diff, up);
                const double d = length(diff);
                if (d > 1e-4 && d < 2.6) sep = sep + diff * ((2.6 - d) / (2.6 * d));
            }
            if (length(sep) > 1e-4 && desiredSpeed > 0.1) {
                desiredDir = unit(desiredDir + sep * 0.65);
            }
        }

        // Smooth heading turn with damped angular velocity & 180 deg hairpin chirality lock
        Vec curFwd = unit(w.forward - up * dot(w.forward, up), {0, 1, 0});
        desiredDir = unit(desiredDir - up * dot(desiredDir, up), curFwd);
        const Vec curRight = unit(cross(curFwd, up));
        double signedTurn = std::atan2(dot(desiredDir, curRight), std::clamp(dot(desiredDir, curFwd), -1.0, 1.0));
        if (std::abs(signedTurn) > 2.75) {
            signedTurn = w.turnSignHint * std::abs(signedTurn);
        } else if (std::abs(signedTurn) > 0.12) {
            w.turnSignHint = (signedTurn >= 0.0) ? 1.0 : -1.0;
        }
        const double maxTurnRate = controlled ? 3.6
            : ((w.behavior == WolfBehavior::Flee) ? 3.0 : (w.behavior == WolfBehavior::Alert ? 2.6 : 1.9));
        const double targetYawRate = std::clamp(signedTurn * (controlled ? 3.4 : 2.8), -maxTurnRate, maxTurnRate);
        w.yawRate += (targetYawRate - w.yawRate) * (1.0 - std::exp(-(controlled ? 10.0 : 7.0) * dt));

        const double stepAngle = w.yawRate * dt;
        const Vec newFwd = asset_.usingMann
            ? curFwd // MANN drives heading via its own root-motion yaw (prevents double-turning & ice-spinning!)
            : unit(curFwd * std::cos(stepAngle) + curRight * std::sin(stepAngle));
        w.forward = newFwd;
        const Vec right = unit(cross(newFwd, up));

        const double turnSlowdown = (w.behavior == WolfBehavior::Alert || controlled) ? 1.0
            : (asset_.usingMann ? std::clamp(1.0 - std::abs(signedTurn) * 0.10, 0.78, 1.0)
                                : std::clamp(1.0 - std::abs(signedTurn) * 0.28, 0.38, 1.0));
        const double targetSpeed = desiredSpeed * turnSlowdown;
        const double accel = (targetSpeed > w.speed) ? (controlled ? 9.5 : 5.6) : (controlled ? 9.5 : 7.5);
        w.prevSpeed = w.speed;
        w.speed += (targetSpeed - w.speed) * (1.0 - std::exp(-accel * dt));
        if (w.speed < 0.02 && targetSpeed < 0.02) w.speed = 0.0;
        const double forwardAccel = (dt > 1e-5) ? std::clamp((w.speed - w.prevSpeed) / dt, -8.0, 8.0) : 0.0;

        // Natural cadence multiplier: MANN enters true in-phase bounding gallop natively around >= 2.5 m/s;
        // ease cadence slightly through extreme hairpin apexes for weighty braking, then explode out at 1.12x.
        const double apexEase = std::clamp((std::abs(signedTurn) - 0.85) / 1.25, 0.0, 1.0);
        const double targetCadence = controlled
            ? ((playerControl_.sprint && desiredSpeed > 4.0) ? (1.12 - 0.07 * apexEase) : 1.0)
            : 1.0;
        w.sprintCadence += (targetCadence - w.sprintCadence) * (1.0 - std::exp(-7.0 * dt));

        // Store MANN high-level steering commands across all 4 native quadruped gaits:
        //   0.0 = Idle | ~0.85 = Walk/Pace | ~1.75 = Diagonal Trot | 2.6..3.25 = True Bounding Gallop!
        //   desiredTurnCmd in [-1..+1] represents full [-180..+180 deg] signed heading delta (+right / -left).
        double mannSpeed = std::clamp(w.speed / std::max(w.scale, 0.5), 0.0, 3.25);
        if (controlled && playerControl_.sprint && desiredSpeed > 4.0) {
            mannSpeed = std::clamp(w.speed / std::max(w.scale, 0.5), 0.0, 3.25);
        } else if (controlled && !playerControl_.sprint) {
            // Keep non-sprint player movement cleanly in Walk/Trot (<= 1.85 native) so Shift unmistakably
            // triggers the transition from Diagonal Trot into True Bounding Gallop!
            mannSpeed = std::min(mannSpeed, 1.85);
        }
        const double mannTurn = std::clamp(signedTurn / kPi, -1.0, 1.0);
        if (w.behavior == WolfBehavior::Alert && std::abs(signedTurn) > 0.55) {
            mannSpeed = std::max(mannSpeed, 0.55);
        }
        w.desiredSpeed = mannSpeed;
        if (w.desiredSpeed > 0.18) {
            w.desiredTurnCmd = mannTurn;
            w.desiredStyles = {0.0, 1.0, 0.0, 0.0, 0.0, 0.0}; // Move (Walk/Pace/Trot/Canter/Gallop)
        } else {
            w.desiredTurnCmd = 0.0; // Keep planted Idle body steady; LookAt handles head tracking smoothly
            w.desiredStyles = {1.0, 0.0, 0.0, 0.0, 0.0, 0.0}; // Natural four-legged Idle
        }

        // Advance along planet surface (when using MANN, root motion is driven directly by MANN!)
        const Vec prevPos = w.position;
        if (!asset_.usingMann && w.speed > 1e-4 && dt > 0.0) {
            const Vec nextPos = planet_.surface(unit(w.position + newFwd * (w.speed * dt)));
            double elev = 0.0;
            if (controlled || isGrasslandHabitat(unit(nextPos), elev)) {
                w.position = nextPos;
            } else {
                w.waypoint = randomGrasslandPoint(w.position, 16.0, 44.0);
                w.speed *= 0.35;
            }
        }
        const Vec moved = w.position - prevPos;
        const double actualHorizDist = length(moved - up * dot(moved, up));
        const double actualSpeed = (dt > 1e-6) ? (actualHorizDist / dt) : 0.0;

        // Terrain slope alignment + acceleration/braking pitch (procedural fallback only; MANN builds its own pose)
        if (!asset_.usingMann) {
            const Vec frontSurf = planet_.surface(unit(w.position + newFwd * (0.44 * w.scale)));
            const Vec backSurf  = planet_.surface(unit(w.position - newFwd * (0.44 * w.scale)));
            const double terrainPitch = std::clamp(std::atan2(dot(frontSurf - backSurf, up), 0.88 * w.scale), -0.42, 0.42);
            const double inertiaPitch = std::clamp(-forwardAccel * 0.016, -0.12, 0.12);
            w.bodyPitch += ((terrainPitch + inertiaPitch) - w.bodyPitch) * (1.0 - std::exp(-9.0 * dt));
        }

        // Update stride-locked phase & Motion Matching desired trajectory feature
        const double estStride = (actualSpeed < 2.7 ? 1.52 : (actualSpeed < 5.2 ? 2.15 : 2.80)) * w.scale;
        if (actualHorizDist > 1e-6) {
            inst.locomotion.syncPhase += actualHorizDist / estStride;
            inst.locomotion.syncPhase -= std::floor(inst.locomotion.syncPhase);
        }

        const double targetAlert = (w.behavior == WolfBehavior::Alert) ? 1.0 : 0.0;
        w.alertCrouch += (targetAlert - w.alertCrouch) * (1.0 - std::exp(-6.5 * dt));

        // Populate Motion Matching desired trajectory at +0.15s, +0.35s, +0.60s
        auto& mf = inst.motionMatcher.desired;
        mf.speed = actualSpeed;
        mf.yawRate = -w.yawRate; // +yawRate = left turn
        mf.alertWeight = w.alertCrouch;
        mf.gaitPhaseSin = std::sin(inst.locomotion.syncPhase * kTau);
        mf.gaitPhaseCos = std::cos(inst.locomotion.syncPhase * kTau);
        constexpr std::array<double, 3> kHorizons{0.15, 0.35, 0.60};
        for (std::size_t h = 0; h < 3; ++h) {
            const double t = kHorizons[h];
            const double dyaw = mf.yawRate * t;
            mf.futureYaw[h] = dyaw;
            if (std::abs(mf.yawRate) > 1e-4) {
                const double r = actualSpeed / mf.yawRate;
                mf.futurePos[h] = {r * (1.0 - std::cos(dyaw)), r * std::sin(dyaw), 0.0};
            } else {
                mf.futurePos[h] = {0.0, actualSpeed * t, 0.0};
            }
        }
        // Match playback rate cleanly to ground speed vs matched clip nominal speed (prevents foot sliding!)
        if (inst.motionMatcher.currentFrame >= 0 &&
            std::size_t(inst.motionMatcher.currentFrame) < asset_.motionDb.frameCount()) {
            const double clipSpeed = asset_.motionDb.frame(std::size_t(inst.motionMatcher.currentFrame)).feature.speed;
            inst.motionMatcher.playRate = clipSpeed > 0.35
                ? std::clamp(actualSpeed / (clipSpeed * w.scale), 0.55, 1.45)
                : 1.0;
        }

        // Smooth Howl override
        const double targetHowl = (w.behavior == WolfBehavior::Howl) ? 1.0 : 0.0;
        if (targetHowl > 0.5 && w.howlWeight < 0.05) inst.overrideTime = 0.0;
        w.howlWeight += (targetHowl - w.howlWeight) * (1.0 - std::exp(-6.5 * dt));
        inst.overrideClip = (w.howlWeight > 0.005) ? &asset_.howlClip : nullptr;
        inst.overrideWeight = w.howlWeight;

        // 2nd-order Spring-Damper Secondary Physics (pelvis suspension, 5-bone tail whip, ear bounce)
        const double gaitImpulse = (actualSpeed > 0.4)
            ? (-0.18 * actualSpeed * std::sin(inst.locomotion.syncPhase * 2.0 * kTau))
            : 0.0;
        w.pelvisVelZ += (-90.0 * w.pelvisOffsetZ - 14.0 * w.pelvisVelZ + gaitImpulse) * dt;
        w.pelvisOffsetZ = std::clamp(w.pelvisOffsetZ + w.pelvisVelZ * dt, -0.045, 0.045);

        const double tailTargetYaw = std::clamp(-w.yawRate * 0.22, -0.50, 0.50);
        const double tailTargetPitch = (w.behavior == WolfBehavior::Alert ? 0.24 : (w.behavior == WolfBehavior::Flee ? -0.08 : 0.03))
                                     - w.pelvisVelZ * 0.30;
        w.tailYawVel   += (34.0 * (tailTargetYaw - w.tailYaw) - 6.5 * w.tailYawVel) * dt;
        w.tailYaw       = std::clamp(w.tailYaw + w.tailYawVel * dt, -0.70, 0.70);
        w.tailPitchVel += (40.0 * (tailTargetPitch - w.tailPitch) - 7.5 * w.tailPitchVel) * dt;
        w.tailPitch     = std::clamp(w.tailPitch + w.tailPitchVel * dt, -0.55, 0.55);

        const double earTarget = std::clamp(-w.pelvisVelZ * 0.28, -0.20, 0.20);
        w.earBounceVel += (80.0 * (earTarget - w.earBounce) - 10.0 * w.earBounceVel) * dt;
        w.earBounce     = std::clamp(w.earBounce + w.earBounceVel * dt, -0.26, 0.26);

        // Multi-bone LookAt targeting toward nearest Invoker/player (or into turn when player-controlled)
        double desiredLookWeight = 0.0;
        double desiredLookYaw = 0.0;
        double desiredLookPitch = 0.0;
        if (controlled && w.behavior != WolfBehavior::Howl) {
            if (w.speed > 0.25 && std::abs(signedTurn) > 0.04) {
                desiredLookWeight = asset_.usingMann ? 0.45 : 0.65;
                desiredLookYaw = std::clamp(-signedTurn * 0.45, -0.55, 0.55);
                desiredLookPitch = 0.04;
            }
        } else if (closestInvDist < 36.0 && w.behavior != WolfBehavior::Howl) {
            const double eyeHeight = asset_.usingMann ? (0.45 * w.scale) : (0.95 * w.scale);
            const double eyeFwd = asset_.usingMann ? (0.38 * w.scale) : (0.65 * w.scale);
            const Vec eyeOrigin = w.position + up * eyeHeight + newFwd * eyeFwd;
            const Vec toTarget = (closestInv + up * 1.1) - eyeOrigin;
            const double fwdComp = dot(toTarget, newFwd);
            const double rightComp = dot(toTarget, right);
            const double upComp = dot(toTarget, up);
            const double horizDist = std::max(0.1, std::sqrt(fwdComp * fwdComp + rightComp * rightComp));
            const double rawYaw = std::atan2(-rightComp, fwdComp);
            const double rawPitch = std::atan2(upComp, horizDist);

            const double yawFade = asset_.usingMann ? (1.0 - smoothstep(1.20, 1.85, std::abs(rawYaw))) : 1.0;
            const double distFade = asset_.usingMann ? smoothstep(0.65, 1.50, horizDist) : 1.0;
            if ((w.behavior == WolfBehavior::Alert || (closestInvDist < 26.0 && std::abs(rawYaw) < 1.9)) &&
                yawFade * distFade > 1e-3) {
                desiredLookWeight = ((w.behavior == WolfBehavior::Alert) ? 1.0
                                  : (w.behavior == WolfBehavior::Flee ? 0.35 : 0.72)) * yawFade * distFade;
                desiredLookYaw = std::clamp(rawYaw, asset_.usingMann ? -0.82 : -1.30, asset_.usingMann ? 0.82 : 1.30);
                desiredLookPitch = std::clamp(rawPitch, asset_.usingMann ? -0.32 : -0.45, asset_.usingMann ? 0.38 : 0.75);
            }
        }
        const double lookAlpha = 1.0 - std::exp(-8.5 * dt);
        w.lookAtWeight += (desiredLookWeight - w.lookAtWeight) * lookAlpha;
        w.lookAtYaw += (desiredLookYaw - w.lookAtYaw) * lookAlpha;
        w.lookAtPitch += (desiredLookPitch - w.lookAtPitch) * lookAlpha;

        inst.procedural.lookAtWeight = w.lookAtWeight;
        inst.procedural.lookAtYaw = w.lookAtYaw;
        inst.procedural.lookAtPitch = w.lookAtPitch;
        inst.procedural.alertCrouch = w.alertCrouch;
        inst.procedural.turnCurvature = std::clamp(-w.yawRate * 0.22, -0.46, 0.46);
        inst.procedural.turnBank = std::clamp(std::atan2(actualSpeed * w.yawRate, 9.81) * 0.42, -0.22, 0.22);
        inst.procedural.bodyPitch = w.bodyPitch;
        inst.procedural.pelvisOffsetZ = w.pelvisOffsetZ;
        inst.procedural.tailSwingYaw = w.tailYaw;
        inst.procedural.tailSwingPitch = w.tailPitch;
        inst.procedural.earBounce = w.earBounce;

        const Vec renderUp = (asset_.usingMann && dot(w.groundNormal, up) > 0.5) ? w.groundNormal : up;
        const Vec renderFwd = unit(newFwd - renderUp * dot(newFwd, renderUp), newFwd);
        const Vec renderRight = unit(cross(renderFwd, renderUp));
        inst.worldOrigin = w.position;
        inst.worldRight = renderRight;
        inst.worldForward = renderFwd;
        inst.worldUp = renderUp;
        inst.worldScale = w.scale;
    }
}

WildlifeStats WildlifeManager::update(const std::vector<Vec>& spawnSources, const std::vector<Vec>& threatSources,
                                      double dt, std::vector<Vertex>& outVertices) {
    WildlifeStats stats{};
    if (planet_.preset() != TerrainPreset::Ecology) return stats;

    const double clampedDt = std::clamp(dt, 0.0, 0.05);
    spawnCheckTimer_ -= clampedDt;
    if (spawnCheckTimer_ <= 0.0) {
        despawnFar(spawnSources);
        spawnPacksNear(spawnSources);
        spawnCheckTimer_ = 0.50;
    }

    if (wolves_.empty()) return stats;
    stepBehavior(clampedDt, spawnSources, threatSources);
    stats.animation = animation_.update(instances_, clampedDt, outVertices);
    stats.activeWolves = wolves_.size();

    std::unordered_set<std::uint64_t> packs;
    for (const auto& w : wolves_) {
        packs.insert(w.packId);
        if (w.dormant) ++stats.dormantWolves;
        if (w.lod >= 0 && w.lod < 3) ++stats.lodCounts[std::size_t(w.lod)];
    }
    stats.activePacks = packs.size();
    return stats;
}

std::array<std::vector<GpuSkinnedVertex>, 3> WildlifeManager::gpuLodMeshes() const {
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

WildlifeStats WildlifeManager::updateGpu(const std::vector<Vec>& spawnSources, const std::vector<Vec>& threatSources,
                                         double dt, std::vector<GpuSkinnedInstance>& outInstances,
                                         std::vector<GpuSkinMatrix>& outBones, SnowTracks* snow, Vec snowFocus) {
    outInstances.clear();
    outBones.clear();
    WildlifeStats stats{};
    if (planet_.preset() != TerrainPreset::Ecology) return stats;

    const double clampedDt = std::clamp(dt, 0.0, 0.05);
    spawnCheckTimer_ -= clampedDt;
    if (spawnCheckTimer_ <= 0.0) {
        despawnFar(spawnSources);
        spawnPacksNear(spawnSources);
        spawnCheckTimer_ = 0.50;
    }

    if (wolves_.empty()) return stats;
    stepBehavior(clampedDt, spawnSources, threatSources);

    const std::size_t jCount = asset_.skeleton.jointCount();
    if (asset_.usingMann) {
        // Batched AVX2+FMA SIGGRAPH 2018 Mode-Adaptive Neural Network in a persistent TBB arena:
        // streams each expert weight matrix ONCE from RAM across all awake wolves simultaneously!
#if VOXEL_PROFILING
        const auto t0 = std::chrono::steady_clock::now();
#endif
        std::size_t awakeCount = 0;
        batchWolfIdx_.clear();
        batchCtx_.clear();
        for (std::size_t i = 0; i < wolves_.size(); ++i) {
            auto& w = wolves_[i];
            auto& inst = instances_[i];
            if (w.dormant) {
                if (inst.palette.skinMatrices.size() != jCount) {
                    w.mann.buildSkinningPalette(asset_.skeleton, asset_.mannBinding,
                                                0.0, 0.0, 0.0, inst.palette);
                }
                continue;
            }
            ++awakeCount;
            const std::size_t slot = batchWolfIdx_.size();
            batchXIn_.resize((slot + 1) * std::size_t(MannNetwork::kXDim));
            MannAgentState::StepContext ctx{};
            const double scaledDt = clampedDt * std::clamp(w.sprintCadence, 1.0, 2.3);
            if (w.mann.beginStep(asset_.mann, scaledDt, w.desiredSpeed, w.desiredTurnCmd,
                                 w.desiredStyles, &asset_.mannBinding,
                                 batchXIn_.data() + slot * std::size_t(MannNetwork::kXDim), ctx)) {
                batchWolfIdx_.push_back(i);
                batchCtx_.push_back(ctx);
            }
        }

        const std::size_t batchCount = batchWolfIdx_.size();
        mannArena_->arena.execute([&] {
            if (batchCount > 0) {
                batchYOut_.resize(batchCount * std::size_t(MannNetwork::kYDim));
                batchGating_.resize(batchCount * std::size_t(MannNetwork::kNumExperts));
                std::vector<float> batchGallopBias(batchCount);
                for (std::size_t b = 0; b < batchCount; ++b) batchGallopBias[b] = batchCtx_[b].gallopLogitBias;
                asset_.mann.predictBatch(batchCount, batchXIn_.data(), batchYOut_.data(), batchGating_.data(),
                                         batchGallopBias.data());

                tbb::parallel_for(tbb::blocked_range<std::size_t>(0, batchCount, 1), [&](const auto& range) {
                    constexpr double kStepDt = 1.0 / double(MannAgentState::kFramerate);
                    for (std::size_t b = range.begin(); b != range.end(); ++b) {
                        const std::size_t i = batchWolfIdx_[b];
                        auto& w = wolves_[i];
                        auto& inst = instances_[i];
                        const bool controlled = playerControl_.active && w.id == playerControl_.wolfId;
                        const Vec frameStartPos = w.position;

                        auto applyCurrentMannStep = [&]() {
                            w.mann.buildSkinningPalette(asset_.skeleton, asset_.mannBinding,
                                                        w.lookAtYaw, w.lookAtPitch, w.lookAtWeight, inst.palette);
                            w.mann.lockRootDeltaToContacts(asset_.mannBinding, inst.palette);

                            // Apply contact-locked MANN root motion onto the planet surface (1 single elevation eval!)
                            const Vec up = unit(w.position);
                            const double prevElev = length(w.position) - planetRadius;
                            Vec fwd = unit(w.forward - up * dot(w.forward, up), {0, 1, 0});
                            Vec right = unit(cross(fwd, up));
                            const double dyaw = w.mann.lastYawDeltaRad;
                            if (std::abs(dyaw) > 1e-6) {
                                fwd = unit(fwd * std::cos(dyaw) + right * std::sin(dyaw));
                                right = unit(cross(fwd, up));
                            }
                            const Vec disp = (right * w.mann.lastRootDeltaLocal.x + fwd * w.mann.lastRootDeltaLocal.y) * w.scale;
                            const double stepLen = length(disp);
                            if (stepLen > 1e-6) {
                                const Vec nextDir = unit(w.position + disp);
                                const double nextElev = planet_.elevation(nextDir);
                                const double slopeTan = std::abs(nextElev - prevElev) / std::max(stepLen, 0.02);
                                if (slopeTan < (controlled ? 1.15 : 0.85) && (controlled || isGrasslandBiomeAt(nextDir, nextElev))) {
                                    w.position = nextDir * (planetRadius + nextElev);
                                } else if (!controlled) {
                                    // Steer away from steep cliffs or biome edges instead of treading in place.
                                    w.waypoint = w.homePos;
                                    w.speed *= 0.25;
                                }
                            }
                            w.up = unit(w.position);
                            w.forward = unit(fwd - w.up * dot(fwd, w.up), fwd);
                        };

                        std::copy_n(batchGating_.data() + b * std::size_t(MannNetwork::kNumExperts),
                                    std::size_t(MannNetwork::kNumExperts), w.mann.lastGating.data());
                        w.mann.finishStep(batchYOut_.data() + b * std::size_t(MannNetwork::kYDim), batchCtx_[b]);
                        applyCurrentMannStep();

                        // Drain up to 2 extra MANN substeps when sprinting (cadence > 1.0x) so both leg
                        // pumping cadence and contact-locked ground velocity scale together with zero foot slip.
                        if (clampedDt > 0.0) {
                            for (int extra = 0; extra < 2 && w.mann.timeAccum + 0.0005 >= kStepDt; ++extra) {
                                w.mann.step(asset_.mann, 0.0, w.desiredSpeed, w.desiredTurnCmd,
                                            w.desiredStyles, &asset_.mannBinding);
                                applyCurrentMannStep();
                            }
                            const Vec moved = w.position - frameStartPos;
                            const double instSpd = length(moved - w.up * dot(moved, w.up)) / std::max(clampedDt, 1e-4);
                            w.actualWorldSpeed += (instSpd - w.actualWorldSpeed) * (1.0 - std::exp(-10.0 * clampedDt));
                        }

                        // Smoothly align render orientation to local terrain slope normal so front and hind paws
                        // both stay flush on hillsides as well as flat Gobi/grassland plains (clamped to <= 30 deg).
                        const auto gSurf = planet_.sampleSurface(w.up, 0.0, true);
                        Vec targetN = gSurf.normal;
                        const double cosTilt = std::clamp(dot(targetN, w.up), -1.0, 1.0);
                        if (cosTilt < 0.866) {
                            Vec tang = unit(targetN - w.up * cosTilt, {1, 0, 0});
                            targetN = unit(w.up * 0.866 + tang * 0.500, w.up);
                        }
                        if (dot(w.groundNormal, w.up) < 0.5) w.groundNormal = targetN;
                        else if (clampedDt > 0.0) {
                            w.groundNormal = unit(w.groundNormal + (targetN - w.groundNormal) * (1.0 - std::exp(-10.0 * clampedDt)), w.up);
                        }
                        const Vec renderUp = w.groundNormal;
                        const Vec renderFwd = unit(w.forward - renderUp * dot(w.forward, renderUp), w.forward);
                        const Vec renderRight = unit(cross(renderFwd, renderUp));
                        inst.worldOrigin = w.position;
                        inst.worldRight = renderRight;
                        inst.worldForward = renderFwd;
                        inst.worldUp = renderUp;
                        inst.worldScale = w.scale;
                    }
                });
            }
            // Ensure any awake wolf that didn't step this tick still has a valid palette (e.g. dt==0 or >60Hz)
            // and receives silky-smooth native-refresh Idle breathing/head-scanning/tail-sway updates.
            for (std::size_t i = 0; i < wolves_.size(); ++i) {
                auto& w = wolves_[i];
                auto& inst = instances_[i];
                if (w.dormant) continue;
                const bool needInit = inst.palette.skinMatrices.size() != jCount;
                const bool needIdleRefresh = clampedDt > 0.0 && w.mann.idleBlend > 0.01;
                if (needInit || needIdleRefresh) {
                    w.mann.buildSkinningPalette(asset_.skeleton, asset_.mannBinding,
                                                w.lookAtYaw, w.lookAtPitch, w.lookAtWeight, inst.palette);
                }
            }
        });
        stats.animation.activeInstances = awakeCount;
        stats.animation.totalJoints = awakeCount * jCount;
        stats.animation.workerThreads = mannArena_->threads;
#if VOXEL_PROFILING
        stats.animation.updateMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
#endif
    } else {
        // CPU evaluates ONLY the compact bone matrices in parallel (< 0.15 ms total, ZERO CPU vertex skinning!).
        stats.animation = animation_.updatePalettes(instances_, clampedDt);
    }
    stats.activeWolves = wolves_.size();

    auto splitVec = [](Vec v, float hi[4], float lo[4], float wHi, float wLo) {
        hi[0] = float(v.x); lo[0] = float(v.x - double(hi[0]));
        hi[1] = float(v.y); lo[1] = float(v.y - double(hi[1]));
        hi[2] = float(v.z); lo[2] = float(v.z - double(hi[2]));
        hi[3] = wHi;        lo[3] = wLo;
    };
    auto copyDir = [](Vec v, float dst[4]) {
        dst[0] = float(v.x); dst[1] = float(v.y); dst[2] = float(v.z); dst[3] = 0.0f;
    };

    outInstances.reserve(wolves_.size());
    outBones.reserve(wolves_.size() * jCount * 2);

    std::unordered_set<std::uint64_t> packs;
    for (std::size_t i = 0; i < wolves_.size(); ++i) {
        auto& w = wolves_[i];
        const auto& inst = instances_[i];
        packs.insert(w.packId);
        if (w.dormant) ++stats.dormantWolves;
        if (w.lod >= 0 && w.lod < 3) ++stats.lodCounts[std::size_t(w.lod)];

        const auto& skins = inst.palette.skinMatrices;
        if (skins.size() != jCount) continue;

        const bool nearSnow=snow && !w.dormant && length(w.position-snowFocus)<32 &&
                            SnowTracks::contactSnowpack(planet_,w.position).thickness>0;
        if (nearSnow && clampedDt>0) updateSnowPaws(*snow,w,inst,clampedDt);
        if (!nearSnow && w.snowActive) w.snowPaws={};
        w.snowActive=nearSnow;
        double bodySink=0;
        Vec localDown{};
        if (nearSnow) {
            for (const auto& paw:w.snowPaws) bodySink+=paw.sink*.075;
            bodySink=std::min(bodySink,.055*inst.worldScale);
            const Vec up=unit(inst.worldOrigin);
            localDown={-dot(up,inst.worldRight),-dot(up,inst.worldForward),-dot(up,inst.worldUp)};
        }
        const std::uint32_t curOffset = std::uint32_t(outBones.size());
        for (std::size_t j = 0; j < jCount; ++j) {
            GpuSkinMatrix gm{};
            for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) gm.m[r * 4 + c] = float(skins[j].m[r][c]);
            if (nearSnow) {
                const auto joint=snowJoints_[j];
                const double sink=bodySink+(w.snowPaws[joint.paw].sink-bodySink)*joint.weight;
                for (int row=0; row<3; ++row) gm.m[row*4+3]+=float(localDown[row]*sink/inst.worldScale);
            }
            outBones.push_back(gm);
        }

        const bool hasPrev = !w.dormant && w.hasPrevFrame && w.prevBones.size() == jCount;
        const std::uint32_t prevOffset = hasPrev ? std::uint32_t(outBones.size()) : curOffset;
        if (hasPrev) {
            outBones.insert(outBones.end(), w.prevBones.begin(), w.prevBones.end());
        }

        GpuSkinnedInstance gi{};
        splitVec(inst.worldOrigin, gi.originHi, gi.originLo, float(inst.worldScale), 0.0f);
        copyDir(inst.worldRight, gi.right);
        copyDir(inst.worldForward, gi.forward);
        copyDir(inst.worldUp, gi.up);
        splitVec(hasPrev ? w.prevOrigin : inst.worldOrigin, gi.prevOriginHi, gi.prevOriginLo,
                 float(hasPrev ? w.prevScale : inst.worldScale), hasPrev ? 1.0f : 0.0f);
        copyDir(hasPrev ? w.prevRight : inst.worldRight, gi.prevRight);
        copyDir(hasPrev ? w.prevForward : inst.worldForward, gi.prevForward);
        copyDir(hasPrev ? w.prevUp : inst.worldUp, gi.prevUp);
        gi.lod = std::uint32_t(std::clamp(w.lod, 0, 2));
        gi.boneOffset = curOffset;
        gi.prevBoneOffset = prevOffset;
        outInstances.push_back(gi);

        // Cache current frame for next frame's exact GPU TAA motion vectors.
        if ((dt > 0.0 && !w.dormant) || !w.hasPrevFrame) {
            w.hasPrevFrame = true;
            w.prevOrigin = inst.worldOrigin;
            w.prevRight = inst.worldRight;
            w.prevForward = inst.worldForward;
            w.prevUp = inst.worldUp;
            w.prevScale = inst.worldScale;
            w.prevBones.assign(outBones.begin() + std::ptrdiff_t(curOffset),
                               outBones.begin() + std::ptrdiff_t(curOffset + jCount));
        }
    }
    stats.activePacks = packs.size();
    return stats;
}

std::vector<WolfInfo> WildlifeManager::wolfInfos() const {
    std::vector<WolfInfo> out;
    out.reserve(wolves_.size());
    for (const auto& w : wolves_) {
        out.push_back(WolfInfo{
            w.id,
            w.packId,
            w.isAlpha,
            w.dormant,
            w.position,
            w.hasPrevFrame ? w.prevOrigin : w.position,
            w.forward,
            w.up,
            w.speed,
            asset_.usingMann ? w.actualWorldSpeed : w.speed,
            w.scale,
            w.desiredSpeed >= 2.45,
            w.behavior
        });
    }
    return out;
}

void WildlifeManager::updateSnowPaws(SnowTracks& snow, WolfAgent& wolf, const AnimatedInstance& pose, double dt) const {
    const auto& matrices=pose.palette.modelMatrices;
    for (std::size_t paw=0; paw<snowPawJoints_.size(); ++paw) {
        const int joint=snowPawJoints_[paw];
        if (joint<0 || std::size_t(joint)>=matrices.size()) continue;
        Vec sole=matrices[joint].transformPoint({});
        sole.z-=asset_.usingMann ? asset_.mannBinding.pawSoleClearance[paw] : .042;
        const Vec foot=pose.worldOrigin+(pose.worldRight*sole.x+pose.worldForward*sole.y+
                                         pose.worldUp*sole.z)*pose.worldScale;
        const Vec up=unit(foot);
        const Vec ground=planet_.surface(up);
        snow.stepPaw(wolf.snowPaws[paw],ground,up,pose.worldForward,dot(foot-ground,up),pose.worldScale,
                     SnowTracks::contactSnowpack(planet_,ground),dt);
    }
}

std::optional<WolfInfo> WildlifeManager::findWolf(std::uint64_t id) const {
    if (id == 0) return {};
    for (const auto& w : wolves_) {
        if (w.id == id) {
            return WolfInfo{
                w.id,
                w.packId,
                w.isAlpha,
                w.dormant,
                w.position,
                w.hasPrevFrame ? w.prevOrigin : w.position,
                w.forward,
                w.up,
                w.speed,
                asset_.usingMann ? w.actualWorldSpeed : w.speed,
                w.scale,
                w.desiredSpeed >= 2.45,
                w.behavior
            };
        }
    }
    return {};
}

std::optional<std::uint64_t> WildlifeManager::pickWolf(Vec rayOrigin, Vec rayDir, double maxDistance) const {
    const double dirLen = length(rayDir);
    if (dirLen < 1e-9 || wolves_.empty()) return {};
    const Vec dir = rayDir * (1.0 / dirLen);

    double bestT = maxDistance;
    std::optional<std::uint64_t> bestId;
    const double hFactor = asset_.usingMann ? 0.30 : 0.65;
    const double rFactor = asset_.usingMann ? 0.44 : 0.54;
    constexpr std::array<double, 4> kAlongOffsets{-0.42, -0.10, 0.22, 0.50};

    for (const auto& w : wolves_) {
        const Vec up = unit(w.up, unit(w.position));
        const Vec fwd = unit(w.forward - up * dot(w.forward, up), w.forward);
        const double radius = std::max(0.55, rFactor * w.scale);
        const double r2 = radius * radius;
        const Vec base = w.position + up * (hFactor * w.scale);
        for (const double along : kAlongOffsets) {
            const Vec center = base + fwd * (along * w.scale);
            const Vec oc = center - rayOrigin;
            const double proj = dot(oc, dir);
            if (proj < -radius || proj > bestT + radius) continue;
            const double d2 = dot(oc, oc) - proj * proj;
            if (d2 > r2) continue;
            const double hitT = std::max(0.0, proj - std::sqrt(std::max(0.0, r2 - d2)));
            if (hitT < bestT) {
                bestT = hitT;
                bestId = w.id;
            }
        }
    }
    return bestId;
}

std::optional<std::uint64_t> WildlifeManager::nearestWolf(Vec point, double maxDistance) const {
    double bestDist = maxDistance;
    std::optional<std::uint64_t> bestId;
    for (const auto& w : wolves_) {
        const double d = length(w.position - point);
        if (d < bestDist) {
            bestDist = d;
            bestId = w.id;
        }
    }
    return bestId;
}

}  // namespace voxel
