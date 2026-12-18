#include "voxel_animation.hpp"
#include "voxel_glb.hpp"
#include "voxel_wildlife.hpp"
#include "voxel_birds.hpp"
#include "snow_tracks.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <map>
#include <stdexcept>
#include <vector>

using namespace voxel;

namespace {
void check(bool condition, const char* error) {
    if (!condition) throw std::runtime_error(error);
}

void runBirdFlockTests() {
    // 1. Verify high-precision 3-LOD watertight anatomical bird mesh & 14-bone articulated wing skeleton
    const BirdAsset birdAsset = makeBirdAsset();
    check(birdAsset.skeleton.finalized() && birdAsset.skeleton.jointCount() == BirdAsset::kJointCount,
          "bird skeleton has 14 finalized anatomical joints");
    const std::size_t bTri0 = birdAsset.meshLods[0].vertices.size() / 3;
    const std::size_t bTri1 = birdAsset.meshLods[1].vertices.size() / 3;
    const std::size_t bTri2 = birdAsset.meshLods[2].vertices.size() / 3;
    check(birdAsset.meshLods[0].vertices.size() % 3 == 0 && bTri0 >= 3000, "bird LOD0 has >= 3000 detailed triangles");
    check(birdAsset.meshLods[1].vertices.size() % 3 == 0 && bTri1 >= 800 && bTri1 < bTri0, "bird LOD1 mesh valid");
    check(birdAsset.meshLods[2].vertices.size() % 3 == 0 && bTri2 >= 200 && bTri2 < bTri1, "bird LOD2 mesh valid");

    for (int lod = 0; lod < 3; ++lod) {
        const auto& verts = birdAsset.meshLods[std::size_t(lod)].vertices;
        auto qkey = [](Vec p) {
            return std::array<std::int64_t, 3>{std::llround(p.x * 100000.0), std::llround(p.y * 100000.0), std::llround(p.z * 100000.0)};
        };
        using Key = std::array<std::int64_t, 3>;
        std::map<std::pair<Key, Key>, int> edgeCounts;
        for (std::size_t i = 0; i < verts.size(); i += 3) {
            const Key k[3]{qkey(verts[i].position), qkey(verts[i + 1].position), qkey(verts[i + 2].position)};
            for (int e = 0; e < 3; ++e) {
                Key a = k[e], b = k[(e + 1) % 3];
                if (b < a) std::swap(a, b);
                ++edgeCounts[{a, b}];
            }
        }
        std::size_t openEdges = 0;
        for (const auto& [edge, cnt] : edgeCounts) if (cnt < 2) ++openEdges;
        check(openEdges == 0, "bird LOD mesh is 100% watertight with 0 open boundary edges (no cracks)");
        for (const auto& v : verts) {
            const float sumW = v.weights[0] + v.weights[1] + v.weights[2] + v.weights[3];
            check(std::abs(sumW - 1.0f) < 1e-4f, "bird skinned vertex weights sum to 1");
            check(std::isfinite(v.normal.x) && std::isfinite(v.normal.y) && std::isfinite(v.normal.z) &&
                  length(v.normal) > 0.9, "bird vertex normals are finite unit smooth normals");
            for (int b = 0; b < 4; ++b) {
                check(v.joints[b] < BirdAsset::kJointCount, "bird joint index in bounds");
            }
        }
    }

    // 2. Verify ecological GPU-skinned flock distribution, flight animation, dormancy, and despawn
    Planet ecologyPlanet(42, TerrainPreset::Ecology);
    const Vec grassDir = ecologyPlanet.ecologySite(Biome::Grassland);
    const Vec grassSite = ecologyPlanet.surface(grassDir);
    const Vec forestDir = ecologyPlanet.ecologySite(Biome::Forest);
    const Vec forestSite = ecologyPlanet.surface(forestDir);
    const Vec desertDir = ecologyPlanet.ecologySite(Biome::Desert);
    const Vec desertSite = ecologyPlanet.surface(desertDir);
    const auto& alpineR = ecologyPlanet.alpineRegion();
    const Vec gorgeDir = alpineR.direction(alpineR.canyonCenter(-7900.0) + 180.0, -7900.0);
    const Vec gorgeSite = ecologyPlanet.surface(gorgeDir);

    BirdFlockManager birds(ecologyPlanet, 42);
    std::vector<GpuSkinnedInstance> inst0, inst1;
    std::vector<GpuSkinMatrix> bones0, bones1;
    BirdFlockStats st0{};
    for (int f = 0; f < 5; ++f) {
        inst0.clear(); bones0.clear();
        st0 = birds.updateGpu({grassSite}, grassSite, 1.0 / 60.0, inst0, bones0);
    }
    check(st0.activeFlocks >= 1 && st0.activeBirds >= 10 && st0.dormantBirds == 0,
          "bird flocks spawn over Grassland");
    check(inst0.size() == st0.activeBirds && !bones0.empty(), "bird GPU skinning emits valid instances and bones");
    for (const auto& gi : inst0) {
        check(gi.species == BirdFlockManager::kSkinnedSpeciesId, "bird instances carry bird species ID");
        check(gi.lod <= 2u && gi.boneOffset + BirdAsset::kJointCount <= bones0.size(), "bird GPU bone offsets valid");
    }

    // Advance 30 frames and verify birds actively fly & flap wings
    BirdFlockStats st1{};
    for (int f = 0; f < 30; ++f) {
        inst1.clear(); bones1.clear();
        st1 = birds.updateGpu({grassSite}, grassSite, 1.0 / 60.0, inst1, bones1);
    }
    check(st1.activeBirds == st0.activeBirds && inst1.size() == inst0.size(),
          "bird flock count stays stable while orbiting");
    double maxDelta = 0.0;
    for (std::size_t i = 0; i < inst0.size(); ++i) {
        const Vec p0{double(inst0[i].originHi[0]) + double(inst0[i].originLo[0]),
                     double(inst0[i].originHi[1]) + double(inst0[i].originLo[1]),
                     double(inst0[i].originHi[2]) + double(inst0[i].originLo[2])};
        const Vec p1{double(inst1[i].originHi[0]) + double(inst1[i].originLo[0]),
                     double(inst1[i].originHi[1]) + double(inst1[i].originLo[1]),
                     double(inst1[i].originHi[2]) + double(inst1[i].originLo[2])};
        maxDelta = std::max(maxDelta, length(p1 - p0));
    }
    check(maxDelta > 0.5, "birds visibly fly and animate over 0.5 s");

    // Observer retreats into dormancy band (400 m above ground: > 340 m sleep, < 480 m despawn)
    const Vec hover400 = grassSite + unit(grassSite) * 400.0;
    std::vector<GpuSkinnedInstance> frozenA, frozenB;
    std::vector<GpuSkinMatrix> fBonesA, fBonesB;
    BirdFlockStats stSleepA = birds.updateGpu({hover400}, hover400, 1.0 / 60.0, frozenA, fBonesA);
    check(stSleepA.activeBirds == st0.activeBirds && stSleepA.dormantBirds == stSleepA.activeBirds,
          "birds beyond 340 m automatically enter dormant state");
    BirdFlockStats stSleepB{};
    for (int f = 0; f < 30; ++f) {
        frozenB.clear(); fBonesB.clear();
        stSleepB = birds.updateGpu({hover400}, hover400, 1.0 / 60.0, frozenB, fBonesB);
    }
    check(stSleepB.dormantBirds == st0.activeBirds && frozenA.size() == frozenB.size(),
          "dormant birds stay resident within despawn range");
    for (std::size_t i = 0; i < frozenA.size(); ++i) {
        for (int c = 0; c < 3; ++c) {
            check(frozenA[i].originHi[c] == frozenB[i].originHi[c] &&
                  frozenA[i].originLo[c] == frozenB[i].originLo[c],
                  "dormant bird positions remain completely frozen");
        }
    }

    // Observer moves to Desert (> 480 m away & non-bird habitat): all flocks despawn
    std::vector<GpuSkinnedInstance> desertInsts;
    std::vector<GpuSkinMatrix> desertBones;
    BirdFlockStats stDesert{};
    for (int f = 0; f < 50; ++f) {
        desertInsts.clear(); desertBones.clear();
        stDesert = birds.updateGpu({desertSite}, desertSite, 1.0 / 60.0, desertInsts, desertBones);
    }
    check(stDesert.activeBirds == 0 && stDesert.activeFlocks == 0 && desertInsts.empty(),
          "birds despawn beyond 480 m and do not spawn in Desert");

    // Verify Biome::Forest (Ctrl+2) and Alpine Gorge (Ctrl+6) also spawn soaring flocks
    BirdFlockManager forestBirds(ecologyPlanet, 42);
    std::vector<GpuSkinnedInstance> tmpInst;
    std::vector<GpuSkinMatrix> tmpBones;
    const BirdFlockStats stForest = forestBirds.updateGpu({forestSite}, forestSite, 1.0 / 60.0, tmpInst, tmpBones);
    BirdFlockManager gorgeBirds(ecologyPlanet, 42);
    tmpInst.clear(); tmpBones.clear();
    const BirdFlockStats stGorge = gorgeBirds.updateGpu({gorgeSite}, gorgeSite, 1.0 / 60.0, tmpInst, tmpBones);
    check(stForest.activeFlocks >= 1 && stForest.activeBirds >= 10, "bird flocks spawn in Biome::Forest");
    check(stGorge.activeFlocks >= 1 && stGorge.activeBirds >= 10, "bird flocks spawn in Ctrl+6 alpine gorge");
    std::cout << "BirdFlockManager verified: " << bTri0 << " LOD0 / " << bTri1 << " LOD1 / " << bTri2
              << " LOD2 watertight tris, Grassland=" << st0.activeBirds << " (" << st0.activeFlocks
              << " flocks), Forest=" << stForest.activeBirds << " (" << stForest.activeFlocks
              << " flocks), Gorge=" << stGorge.activeBirds << " (" << stGorge.activeFlocks << " flocks).\n";
}
}  // namespace

int main(int argc, char** argv) {
    try {
        runBirdFlockTests();
        // 1. Verify anatomical wildlife skeleton (SIGGRAPH 2018 MANN 66-joint Wolf, Blender Lion, or built-in wolf).
        const WolfAsset wolf = makeWolfAsset();
        check(wolf.skeleton.finalized() && wolf.skeleton.jointCount() >= 24, "wildlife skeleton has >= 24 finalized joints");
        if (wolf.usingMann) {
            check(wolf.mann.loaded() && wolf.mannBinding.valid, "SIGGRAPH 2018 MANN network & 27-bone binding loaded");
            // Verify GLB non-joint ancestor transform (Wolf_Skeleton Rx(-90)) + +Y-forward orientation
            const int jBecken = wolf.skeleton.findJoint("Becken");
            const int jKopf = wolf.skeleton.findJoint("Kopf");
            const int jKopf002 = wolf.skeleton.findJoint("Kopf.002");
            const int jSchwanz2 = wolf.skeleton.findJoint("Schwanz.002");
            const int jSchwanzEnd = wolf.skeleton.findJoint("Schwanz.003_end");
            const int jPawR = wolf.skeleton.findJoint("Vorderpfote_R");
            const int jPawL = wolf.skeleton.findJoint("Vorderpfote_L");
            check(jBecken >= 0 && jKopf >= 0 && jSchwanz2 >= 0 && jPawR >= 0 && jPawL >= 0, "MANN wolf core joints exist");
            auto bindPos = [&](int j) { return wolf.mannBinding.bindModels[std::size_t(j)].transformPoint({0, 0, 0}); };
            const Vec bBecken = bindPos(jBecken), bKopf = bindPos(jKopf), bSchwanz2 = bindPos(jSchwanz2);
            const Vec bPawR = bindPos(jPawR), bPawL = bindPos(jPawL);
            check(bKopf.y > bBecken.y + 0.35 && bKopf.z > 0.35, "MANN wolf bind head faces +Y forward and +Z up");
            check(bSchwanz2.y < bBecken.y - 0.10 && bSchwanz2.z > 0.20 && bSchwanz2.z < 0.50,
                  "MANN wolf bind tail is behind pelvis at natural hip height");
            check(bPawR.x > 0.03 && bPawL.x < -0.03 && bPawR.z < 0.05 && bPawL.z < 0.05,
                  "MANN wolf bind paws have +X right, -X left, and rest near ground Z=0");
            MannAgentState agent;
            agent.initialize(wolf.mann);
            for (int k = 0; k < 20; ++k) {
                agent.step(wolf.mann, 1.0 / 60.0, 2.2, 0.15, {0.0, 1.0, 0.0, 0.0, 0.0, 0.0});
            }
            float gSum = 0.0f;
            for (float gw : agent.lastGating) {
                check(std::isfinite(gw) && gw >= 0.0f, "MANN gating weight finite & non-negative");
                gSum += gw;
            }
            check(std::abs(gSum - 1.0f) < 1e-4f, "MANN gating weights sum to 1");
            check(std::isfinite(agent.lastRootDeltaLocal.y) && agent.lastRootDeltaLocal.y > 0.0,
                  "MANN predicts positive forward root motion when Move style is active");
            SkinningPalette mannPal;
            agent.buildSkinningPalette(wolf.skeleton, wolf.mannBinding, 0.4, 0.1, 1.0, mannPal);
            check(mannPal.skinMatrices.size() == wolf.skeleton.jointCount(), "MANN skinning palette matches skeleton");
            auto posedPos = [&](const SkinningPalette& pal, int j) {
                return pal.modelMatrices[std::size_t(j)].transformPoint({0, 0, 0});
            };
            if (jKopf002 >= 0) {
                const double neckGap = length(posedPos(mannPal, jKopf) - posedPos(mannPal, jKopf002));
                check(neckGap < 0.25, "MANN head stays attached to neck (Kopf.002)");
            }
            if (jSchwanzEnd >= 0) {
                const Vec tailEnd = posedPos(mannPal, jSchwanzEnd);
                const Vec pelvis = posedPos(mannPal, jBecken);
                check(tailEnd.y < pelvis.y && tailEnd.z > 0.0 && tailEnd.z < 0.85,
                      "MANN tail tip stays behind pelvis at natural height");
            }
            // Rigid FK invariant: every child bone keeps its exact bind-pose length (zero dislocation/stretching)
            for (std::size_t ji = 0; ji < wolf.skeleton.jointCount(); ++ji) {
                const int par = wolf.skeleton.joint(ji).parent;
                if (par < 0) continue;
                const double bindLen = length(wolf.mannBinding.bindModels[ji].transformPoint({0, 0, 0}) -
                                              wolf.mannBinding.bindModels[std::size_t(par)].transformPoint({0, 0, 0}));
                const double curLen = length(posedPos(mannPal, int(ji)) - posedPos(mannPal, par));
                check(std::abs(curLen - bindLen) < 1e-4, "MANN rigid FK preserves exact bone length");
            }

            // GPU safety: the skinned VS reads t44 through an unchecked root SRV, so every
            // joint index must address the instance palette, and the skinned mesh must stay
            // finite and animal-sized (giant triangles would flood the rasterizer).
            const std::size_t jointCount = wolf.skeleton.jointCount();
            for (const auto& lod : wolf.meshLods) {
                check(!lod.vertices.empty() && lod.vertices.size() % 3 == 0, "MANN LOD is a non-empty triangle list");
                for (const auto& v : lod.vertices)
                    for (int b = 0; b < 4; ++b)
                        check(v.weights[std::size_t(b)] <= 1e-6f || v.joints[std::size_t(b)] < jointCount,
                              "MANN LOD joint index addresses the skeleton palette");
            }
            auto skinnedExtent = [&](const SkinningPalette& pal) {
                Vec lo{1e30, 1e30, 1e30}, hi{-1e30, -1e30, -1e30};
                for (const auto& v : wolf.meshLods[0].vertices) {
                    Vec p{};
                    for (int b = 0; b < 4; ++b) {
                        const float w = v.weights[std::size_t(b)];
                        if (w > 1e-6f) p = p + pal.skinMatrices[v.joints[std::size_t(b)]].transformPoint(v.position) * double(w);
                    }
                    check(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z), "MANN skinned vertex is finite");
                    lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
                    hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
                }
                return std::max({hi.x - lo.x, hi.y - lo.y, hi.z - lo.z});
            };
            double maxExtent = 0.0;
            MannAgentState roam;
            roam.initialize(wolf.mann);
            for (int k = 0; k < 900; ++k) {
                const int phase = (k / 150) % 3;
                const double speed = phase == 0 ? 0.0 : (phase == 1 ? 1.4 : 4.2);
                const double turn = std::sin(k * 0.02);
                const std::array<double, MannNetwork::kNumStyles> styles =
                    phase == 0 ? std::array<double, MannNetwork::kNumStyles>{1, 0, 0, 0, 0, 0}
                               : std::array<double, MannNetwork::kNumStyles>{0, 1, 0, 0, 0, 0};
                roam.step(wolf.mann, 1.0 / 60.0, speed, turn, styles);
                check(std::isfinite(roam.lastRootDeltaLocal.x) && std::isfinite(roam.lastRootDeltaLocal.y) &&
                      std::abs(roam.lastRootDeltaLocal.x) + std::abs(roam.lastRootDeltaLocal.y) < 1.0,
                      "MANN root motion per frame is finite and bounded");
                if (k % 30 == 0) {
                    SkinningPalette pal;
                    roam.buildSkinningPalette(wolf.skeleton, wolf.mannBinding, 0.3, 0.05, 1.0, pal);
                    maxExtent = std::max(maxExtent, skinnedExtent(pal));
                }
            }
            std::cout << "MANN skinned LOD0 max extent over 900 frames: " << maxExtent << " m\n";
            {
                // Exact vertical sole & paw-joint audit (Bind vs Idle vs Walk)
                double bindMinZ = 1e30;
                for (const auto& v : wolf.meshLods[0].vertices) bindMinZ = std::min(bindMinZ, v.position.z);
                MannAgentState idleAudit;
                idleAudit.initialize(wolf.mann, &wolf.mannBinding);
                const std::array<double, 6> idleSty{1, 0, 0, 0, 0, 0};
                for (int k = 0; k < 120; ++k) idleAudit.step(wolf.mann, 1.0 / 60.0, 0.0, 0.0, idleSty, &wolf.mannBinding);
                SkinningPalette idlePal;
                idleAudit.buildSkinningPalette(wolf.skeleton, wolf.mannBinding, 0, 0, 0, idlePal);
                double idleMinVertZ = 1e30, idleFrontMinZ = 1e30, idleHindMinZ = 1e30;
                for (const auto& v : wolf.meshLods[0].vertices) {
                    Vec p{};
                    for (int b = 0; b < 4; ++b) {
                        const float w = v.weights[std::size_t(b)];
                        if (w > 1e-6f) p = p + idlePal.skinMatrices[v.joints[std::size_t(b)]].transformPoint(v.position) * double(w);
                    }
                    idleMinVertZ = std::min(idleMinVertZ, p.z);
                    if (p.y > 0.0) idleFrontMinZ = std::min(idleFrontMinZ, p.z);
                    else idleHindMinZ = std::min(idleHindMinZ, p.z);
                }
                constexpr std::array<int, 4> kPM{9, 14, 19, 23};
                std::cout << "  [GroundAudit] bindMinVertZ=" << bindMinZ
                          << " | bindPawZ=(" << wolf.mannBinding.bindPosVoxel[9].z << ","
                          << wolf.mannBinding.bindPosVoxel[14].z << ","
                          << wolf.mannBinding.bindPosVoxel[19].z << ","
                          << wolf.mannBinding.bindPosVoxel[23].z << ")"
                          << " | idlePawZ=(" << posedPos(idlePal, wolf.mannBinding.mannToSkel[kPM[0]]).z << ","
                          << posedPos(idlePal, wolf.mannBinding.mannToSkel[kPM[1]]).z << ","
                          << posedPos(idlePal, wolf.mannBinding.mannToSkel[kPM[2]]).z << ","
                          << posedPos(idlePal, wolf.mannBinding.mannToSkel[kPM[3]]).z << ")"
                          << " | idleMinVertZ=" << idleMinVertZ << " (front=" << idleFrontMinZ
                          << ", hind=" << idleHindMinZ << ", world@2.0x=" << (idleMinVertZ * 2.0 * 100.0) << " cm)\n";
                check(std::abs(idleMinVertZ) < 0.006 && std::abs(idleFrontMinZ) < 0.008 && std::abs(idleHindMinZ) < 0.008,
                      "Standing MANN wolf paw pads rest flush on Z=0 with zero hover");
                // Also verify Walk stance paw soles touch ground cleanly (no floating during locomotion either!)
                MannAgentState walkAudit;
                walkAudit.initialize(wolf.mann, &wolf.mannBinding);
                const std::array<double, 6> mvSty{0, 1, 0, 0, 0, 0};
                for (int k = 0; k < 150; ++k) walkAudit.step(wolf.mann, 1.0 / 60.0, 1.1, 0.0, mvSty, &wolf.mannBinding);
                double walkMinVertZ = 1e30, walkMaxMinZ = -1e30, walkSumMinZ = 0.0;
                for (int k = 0; k < 60; ++k) {
                    walkAudit.step(wolf.mann, 1.0 / 60.0, 1.1, 0.0, mvSty, &wolf.mannBinding);
                    SkinningPalette wp;
                    walkAudit.buildSkinningPalette(wolf.skeleton, wolf.mannBinding, 0, 0, 0, wp);
                    double frameMinZ = 1e30;
                    for (const auto& v : wolf.meshLods[0].vertices) {
                        Vec p{};
                        for (int b = 0; b < 4; ++b) {
                            const float w = v.weights[std::size_t(b)];
                            if (w > 1e-6f) p = p + wp.skinMatrices[v.joints[std::size_t(b)]].transformPoint(v.position) * double(w);
                        }
                        frameMinZ = std::min(frameMinZ, p.z);
                    }
                    walkMinVertZ = std::min(walkMinVertZ, frameMinZ);
                    walkMaxMinZ = std::max(walkMaxMinZ, frameMinZ);
                    walkSumMinZ += frameMinZ;
                }
                std::cout << "  [GroundAudit] Walk1.1 minVertZ avg=" << (walkSumMinZ / 60.0)
                          << " range=[" << walkMinVertZ << ", " << walkMaxMinZ
                          << "] (world@2.0x avg=" << ((walkSumMinZ / 60.0) * 200.0)
                          << " cm, max=" << (walkMaxMinZ * 200.0) << " cm)\n";
                check(walkMinVertZ > -0.008 && walkMaxMinZ < 0.008,
                      "Walking MANN wolf stance paws stay grounded flush on Z=0 with zero hover");
            }
            check(maxExtent > 0.2 && maxExtent < 4.0, "MANN skinned wolf stays animal-sized");

            // Stress-test realistic & adversarial steering transitions to ensure MANN never collapses,
            // rears up, explodes trajectory velocity, or twists neck/head out of anatomical bounds.
            const int jBrust = wolf.skeleton.findJoint("Brust");
            check(jBrust >= 0, "MANN wolf Brust joint exists");
            // Verify straight-line locomotion & Idle have zero persistent sideways spine/head twist.
            {
                auto verifyStraight = [&](const char* label, double spd, const std::array<double, 6>& sty) {
                    MannAgentState st;
                    st.initialize(wolf.mann, &wolf.mannBinding);
                    for (int k = 0; k < 180; ++k) st.step(wolf.mann, 1.0 / 60.0, spd, 0.0, sty, &wolf.mannBinding);
                    double avgPelvisX = 0, avgChestX = 0, avgHeadX = 0, avgPelvisYaw = 0, avgChestYaw = 0, avgHeadYaw = 0;
                    constexpr int N = 120;
                    for (int k = 0; k < N; ++k) {
                        st.step(wolf.mann, 1.0 / 60.0, spd, 0.0, sty, &wolf.mannBinding);
                        SkinningPalette pal;
                        st.buildSkinningPalette(wolf.skeleton, wolf.mannBinding, 0, 0, 0, pal);
                        const int s0 = wolf.mannBinding.mannToSkel[0];
                        const int s3 = wolf.mannBinding.mannToSkel[3];
                        const int s5 = wolf.mannBinding.mannToSkel[5];
                        avgPelvisX += posedPos(pal, s0).x;
                        avgChestX  += posedPos(pal, s3).x;
                        avgHeadX   += posedPos(pal, s5).x;
                        const Vec f0 = pal.modelMatrices[s0].transformDirection({0, 1, 0});
                        const Vec f3 = pal.modelMatrices[s3].transformDirection({0, 1, 0});
                        const Vec f5 = pal.modelMatrices[s5].transformDirection({0, 1, 0});
                        avgPelvisYaw += std::atan2(f0.x, f0.y) * (180.0 / 3.14159265);
                        avgChestYaw  += std::atan2(f3.x, f3.y) * (180.0 / 3.14159265);
                        avgHeadYaw   += std::atan2(f5.x, f5.y) * (180.0 / 3.14159265);
                    }
                    avgPelvisX /= N; avgChestX /= N; avgHeadX /= N;
                    avgPelvisYaw /= N; avgChestYaw /= N; avgHeadYaw /= N;
                    std::cout << "  Straight [" << label << "]: avgX(pelvis=" << avgPelvisX << ", chest=" << avgChestX
                              << ", head=" << avgHeadX << ") avgYawDeg(pelvis=" << avgPelvisYaw
                              << ", chest=" << avgChestYaw << ", head=" << avgHeadYaw << ")\n";
                    check(std::abs(avgChestX) < 0.02 && std::abs(avgHeadX) < 0.025,
                          "MANN wolf body and head stay centered during straight motion/idle");
                    check(std::abs(avgPelvisYaw) < 8.0 && std::abs(avgChestYaw) < 8.0 && std::abs(avgHeadYaw) < 10.0,
                          "MANN wolf pelvis, chest and head stay aligned forward during straight motion/idle");
                };
                verifyStraight("Walk1.1", 1.1, {0,1,0,0,0,0});
                verifyStraight("Trot1.8", 1.8, {0,1,0,0,0,0});
                verifyStraight("Gallop2.5", 2.5, {0,1,0,0,0,0});
                verifyStraight("Idle", 0.0, {1,0,0,0,0,0});
                {
                    // Verify Idle wolf is genuinely alive (never frozen): head scanning, chest breathing,
                    // tail sway, and ear flicks produce measurable natural motion over 4 seconds.
                    MannAgentState st;
                    st.initialize(wolf.mann, &wolf.mannBinding);
                    const std::array<double, 6> idleSty{1, 0, 0, 0, 0, 0};
                    for (int k = 0; k < 60; ++k) st.step(wolf.mann, 1.0 / 60.0, 0.0, 0.0, idleSty, &wolf.mannBinding);
                    const int sChest = wolf.mannBinding.mannToSkel[3];
                    const int sHead = wolf.mannBinding.mannToSkel[5];
                    const int sTail = wolf.mannBinding.mannToSkel[26];
                    double minHeadYaw = 1e9, maxHeadYaw = -1e9, minTailX = 1e9, maxTailX = -1e9;
                    double minChestZ = 1e9, maxChestZ = -1e9;
                    for (int k = 0; k < 240; ++k) {
                        st.step(wolf.mann, 1.0 / 60.0, 0.0, 0.0, idleSty, &wolf.mannBinding);
                        SkinningPalette pal;
                        st.buildSkinningPalette(wolf.skeleton, wolf.mannBinding, 0, 0, 0, pal);
                        const Vec fh = pal.modelMatrices[std::size_t(sHead)].transformDirection({0, 1, 0});
                        const double hy = std::atan2(fh.x, fh.y) * (180.0 / 3.14159265);
                        minHeadYaw = std::min(minHeadYaw, hy);
                        maxHeadYaw = std::max(maxHeadYaw, hy);
                        const Vec pt = posedPos(pal, sTail);
                        minTailX = std::min(minTailX, pt.x);
                        maxTailX = std::max(maxTailX, pt.x);
                        const Vec pc = posedPos(pal, sChest);
                        minChestZ = std::min(minChestZ, pc.z);
                        maxChestZ = std::max(maxChestZ, pc.z);
                    }
                    std::cout << "  Idle liveness (4s): headYawSpan=" << (maxHeadYaw - minHeadYaw)
                              << " deg | tailXSpan=" << (maxTailX - minTailX) * 100.0
                              << " cm | chestBreathSpan=" << (maxChestZ - minChestZ) * 100.0 << " cm\n";
                    check((maxHeadYaw - minHeadYaw) > 6.0 && (maxTailX - minTailX) > 0.025 &&
                          (maxChestZ - minChestZ) > 0.005,
                          "Idle wolf exhibits visible living head scan, tail sway, and breathing motion");
                }

                auto probeFootSlide = [&](const char* label, double spd) {
                    MannAgentState st;
                    st.initialize(wolf.mann, &wolf.mannBinding);
                    const std::array<double, 6> mv{0, 1, 0, 0, 0, 0};
                    for (int k = 0; k < 180; ++k) st.step(wolf.mann, 1.0 / 60.0, spd, 0.0, mv, &wolf.mannBinding);
                    constexpr std::array<int, 4> kPaws{9, 14, 19, 23}; // FR, FL, HR, HL
                    double rootY = 0.0, rootDist = 0.0;
                    double fkStanceSlip = 0.0, mannStanceSlip = 0.0;
                    double fkStanceSigned = 0.0, mannStanceSigned = 0.0;
                    double fkMinY = 1e9, fkMaxY = -1e9, mannMinY = 1e9, mannMaxY = -1e9;
                    int fkStanceN = 0, mannStanceN = 0;
                    constexpr int N = 180;
                    double fkMinZ = 1e9, fkMaxZ = -1e9, mannMinZ = 1e9, mannMaxZ = -1e9;
                    struct Sample { std::array<Vec, 4> fk, mann; double rootY; };
                    std::vector<Sample> samples;
                    samples.reserve(N);
                    for (int k = 0; k < N; ++k) {
                        st.step(wolf.mann, 1.0 / 60.0, spd, 0.0, mv, &wolf.mannBinding);
                        SkinningPalette pal;
                        st.buildSkinningPalette(wolf.skeleton, wolf.mannBinding, 0, 0, 0, pal);
                        st.lockRootDeltaToContacts(wolf.mannBinding, pal);
                        rootY += st.lastRootDeltaLocal.y;
                        rootDist += st.lastRootDeltaLocal.y;
                        const auto& rootPt = st.traj[MannAgentState::kRootIndex - 1];
                        const Vec rf = unit({rootPt.dir.x, 0, rootPt.dir.z}, {0, 0, 1});
                        const Vec rr = {rf.z, 0, -rf.x};
                        Sample s{}; s.rootY = rootY;
                        for (int p = 0; p < 4; ++p) {
                            const int mi = kPaws[std::size_t(p)];
                            const int si = wolf.mannBinding.mannToSkel[std::size_t(mi)];
                            const Vec fkL = posedPos(pal, si);
                            s.fk[std::size_t(p)] = {fkL.x, rootY + fkL.y, fkL.z};
                            const Vec dU = st.bonePos[std::size_t(mi)] - rootPt.pos;
                            const Vec mL = {dot(dU, rr), dot(dU, rf), dU.y};
                            s.mann[std::size_t(p)] = {mL.x, rootY + mL.y, mL.z};
                            if (p == 0) {
                                fkMinY = std::min(fkMinY, fkL.y); fkMaxY = std::max(fkMaxY, fkL.y);
                                mannMinY = std::min(mannMinY, mL.y); mannMaxY = std::max(mannMaxY, mL.y);
                                fkMinZ = std::min(fkMinZ, fkL.z); fkMaxZ = std::max(fkMaxZ, fkL.z);
                                mannMinZ = std::min(mannMinZ, mL.z); mannMaxZ = std::max(mannMaxZ, mL.z);
                            }
                        }
                        samples.push_back(s);
                    }
                    // True stance phase: paw Z within bottom 1.5 cm of its own ground minimum AND moving backward locally (dy_local < 0)
                    for (int p = 0; p < 4; ++p) {
                        double pFkMinZ = 1e9, pMannMinZ = 1e9;
                        for (const auto& s : samples) {
                            pFkMinZ = std::min(pFkMinZ, s.fk[std::size_t(p)].z);
                            pMannMinZ = std::min(pMannMinZ, s.mann[std::size_t(p)].z);
                        }
                        for (std::size_t k = 1; k < samples.size(); ++k) {
                            const auto& a = samples[k - 1]; const auto& b = samples[k];
                            const double dyLocalFk = (b.fk[std::size_t(p)].y - b.rootY) - (a.fk[std::size_t(p)].y - a.rootY);
                            if (a.fk[std::size_t(p)].z < pFkMinZ + 0.015 && b.fk[std::size_t(p)].z < pFkMinZ + 0.015 &&
                                dyLocalFk <= 0.0) {
                                const double dy = (b.fk[std::size_t(p)].y - a.fk[std::size_t(p)].y) * 60.0;
                                fkStanceSlip += std::abs(dy); fkStanceSigned += dy; ++fkStanceN;
                            }
                            const double dyLocalMann = (b.mann[std::size_t(p)].y - b.rootY) - (a.mann[std::size_t(p)].y - a.rootY);
                            if (a.mann[std::size_t(p)].z < pMannMinZ + 0.015 && b.mann[std::size_t(p)].z < pMannMinZ + 0.015 &&
                                dyLocalMann <= 0.0) {
                                const double dy = (b.mann[std::size_t(p)].y - a.mann[std::size_t(p)].y) * 60.0;
                                mannStanceSlip += std::abs(dy); mannStanceSigned += dy; ++mannStanceN;
                            }
                        }
                    }
                    const double avgRootSpd = rootDist / (double(N) / 60.0);
                    const double avgFkSlip = fkStanceN ? fkStanceSlip / fkStanceN : 0.0;
                    const double avgFkSign = fkStanceN ? fkStanceSigned / fkStanceN : 0.0;
                    (void)mannStanceSlip; (void)mannStanceSigned; (void)mannStanceN;
                    // Compute Front-Left vs Front-Right paw Y correlation:
                    //   Trot (diagonal alternating) => corr(FL, FR) < -0.4
                    //   Canter/Gallop (bounding in-phase) => corr(FL, FR) > +0.1
                    auto corrPawY = [&](int a, int b) {
                        double ma = 0, mb = 0;
                        for (const auto& s : samples) { ma += s.fk[a].y - s.rootY; mb += s.fk[b].y - s.rootY; }
                        ma /= samples.size(); mb /= samples.size();
                        double num = 0, da = 0, db = 0;
                        for (const auto& s : samples) {
                            const double xa = (s.fk[a].y - s.rootY) - ma;
                            const double xb = (s.fk[b].y - s.rootY) - mb;
                            num += xa * xb; da += xa * xa; db += xb * xb;
                        }
                        return (da > 1e-9 && db > 1e-9) ? (num / std::sqrt(da * db)) : 0.0;
                    };
                    const double corrFront = corrPawY(0, 1);
                    const double corrHind = corrPawY(2, 3);
                    const double corrDiag = corrPawY(0, 3);
                    std::cout << "  FootSlide [" << label << "]: rootSpd=" << avgRootSpd
                              << " m/s | FK_slip=" << avgFkSlip << " (signed=" << avgFkSign << ", n=" << fkStanceN
                              << ") FR_swingY=" << (fkMaxY - fkMinY) << " Z=[" << fkMinZ << "," << fkMaxZ << "]"
                              << " | corr(FR,FL)=" << corrFront << " corr(HR,HL)=" << corrHind
                              << " corr(FR,HL)=" << corrDiag << " traj60Spd=" << st.traj[MannAgentState::kRootIndex].speed << "\n";
                    check(avgRootSpd > 0.5 && avgFkSlip < 0.22 && std::abs(avgFkSign) < 0.16,
                          "Contact-locked wolf locomotion keeps stance-phase foot slip low");
                    if (spd >= 2.5) {
                        check(corrFront > 0.35 && corrHind > 0.35 && fkMaxZ > 0.12 && avgRootSpd > 2.7,
                              "High-speed MANN wolf enters true in-phase bounding gallop with airborne paw lift");
                    } else if (spd >= 1.7 && spd <= 1.9) {
                        check(corrFront < -0.5 && corrDiag > 0.5,
                              "Mid-speed MANN wolf uses true diagonal trot");
                    }
                };
                probeFootSlide("Walk0.8", 0.8);
                probeFootSlide("Walk1.1", 1.1);
                probeFootSlide("Trot1.8", 1.8);
                probeFootSlide("Gallop2.5", 2.5);
                probeFootSlide("Gallop3.1", 3.1);
                {
                    // Verify seamless mid-run transition: Diagonal Trot (1.8) -> Bounding Gallop (3.1) -> Diagonal Trot (1.8)
                    MannAgentState st;
                    st.initialize(wolf.mann, &wolf.mannBinding);
                    const std::array<double, 6> mv{0, 1, 0, 0, 0, 0};
                    for (int k = 0; k < 180; ++k) st.step(wolf.mann, 1.0 / 60.0, 1.8, 0.0, mv, &wolf.mannBinding);
                    for (int k = 0; k < 90; ++k) st.step(wolf.mann, 1.0 / 60.0, 3.1, 0.0, mv, &wolf.mannBinding);
                    std::vector<double> frY, flY;
                    double galDist = 0.0, maxPawZ = 0.0;
                    const int jFR = wolf.mannBinding.mannToSkel[9];
                    const int jFL = wolf.mannBinding.mannToSkel[14];
                    for (int k = 0; k < 120; ++k) {
                        st.step(wolf.mann, 1.0 / 60.0, 3.1, 0.0, mv, &wolf.mannBinding);
                        SkinningPalette pal;
                        st.buildSkinningPalette(wolf.skeleton, wolf.mannBinding, 0, 0, 0, pal);
                        st.lockRootDeltaToContacts(wolf.mannBinding, pal);
                        galDist += st.lastRootDeltaLocal.y;
                        const Vec pFR = posedPos(pal, jFR), pFL = posedPos(pal, jFL);
                        frY.push_back(pFR.y); flY.push_back(pFL.y);
                        maxPawZ = std::max(maxPawZ, std::max(pFR.z, pFL.z));
                    }
                    double mA = 0, mB = 0;
                    for (std::size_t i = 0; i < frY.size(); ++i) { mA += frY[i]; mB += flY[i]; }
                    mA /= frY.size(); mB /= flY.size();
                    double num = 0, dA = 0, dB = 0;
                    for (std::size_t i = 0; i < frY.size(); ++i) {
                        const double xa = frY[i] - mA, xb = flY[i] - mB;
                        num += xa * xb; dA += xa * xa; dB += xb * xb;
                    }
                    const double galCorr = (dA > 1e-9 && dB > 1e-9) ? (num / std::sqrt(dA * dB)) : 0.0;
                    const double galSpd = galDist / 2.0;
                    std::cout << "  Trot->Gallop(3.1) verified: rootSpd=" << galSpd << " m/s | corr(FR,FL)="
                              << galCorr << " | maxFrontPawZ=" << maxPawZ << "\n";
                    check(galSpd > 2.8 && galCorr > 0.35 && maxPawZ > 0.12,
                          "Mid-run Shift transition breaks out of Trot into true in-phase bounding gallop");
                }
                {
                    // Measure Gallop -> 90 deg sharp cut and Gallop -> 180 deg hairpin reversal dynamics!
                    auto probeSharpTurn = [&](const char* label, double targetTurnDeg) {
                        MannAgentState st;
                        st.initialize(wolf.mann, &wolf.mannBinding);
                        const std::array<double, 6> mv{0, 1, 0, 0, 0, 0};
                        for (int k = 0; k < 180; ++k) st.step(wolf.mann, 1.0 / 60.0, 3.1, 0.0, mv, &wolf.mannBinding);
                        double yaw = 0.0; // radians, +right
                        Vec worldPos{};
                        const double targetYaw = targetTurnDeg * (3.14159265358979323846 / 180.0);
                        double timeToAlign = -1.0;
                        double peakYawRateDeg = 0.0;
                        double maxForwardOvershoot = 0.0;
                        double minTurnSpeed = 1e9;
                        double maxBodyRollDeg = 0.0;
                        double maxSpineYawDeg = 0.0;
                        double maxHeadLeadDeg = 0.0;
                        double minPelvisZ = 1e9, maxPelvisZ = -1e9, maxPawZ = 0.0;
                        constexpr std::array<int, 4> kPaws{9, 14, 19, 23};
                        std::array<Vec, 4> prevWorldPaw{};
                        bool hasPrevW = false;
                        double turnSlipSum = 0.0;
                        int turnSlipN = 0;
                        double postDist = 0.0;
                        int postFrames = 0;
                        double turnSignLock = (targetTurnDeg >= 0.0) ? 1.0 : -1.0;
                        for (int k = 0; k < 210; ++k) {
                            double rem = targetYaw - yaw;
                            while (rem > 3.14159265358979323846) rem -= 2.0 * 3.14159265358979323846;
                            while (rem < -3.14159265358979323846) rem += 2.0 * 3.14159265358979323846;
                            if (std::abs(rem) > 2.85) rem = turnSignLock * std::abs(rem);
                            const double turnCmd = std::clamp(rem / 3.14159265358979323846, -1.0, 1.0);
                            st.step(wolf.mann, 1.0 / 60.0, 3.1, turnCmd, mv, &wolf.mannBinding);
                            SkinningPalette pal;
                            st.buildSkinningPalette(wolf.skeleton, wolf.mannBinding, 0, 0, 0, pal);
                            st.lockRootDeltaToContacts(wolf.mannBinding, pal);

                            yaw += st.lastYawDeltaRad;
                            const double cy = std::cos(yaw), sy = std::sin(yaw);
                            const Vec fwdW{sy, cy, 0.0};
                            const Vec rightW{cy, -sy, 0.0};
                            const Vec dW = rightW * st.lastRootDeltaLocal.x + fwdW * st.lastRootDeltaLocal.y;
                            worldPos = worldPos + dW;
                            const double instSpd = length(dW) * 60.0;
                            const double yawRateDeg = std::abs(st.lastYawDeltaRad) * 60.0 * (180.0 / 3.14159265358979323846);
                            peakYawRateDeg = std::max(peakYawRateDeg, yawRateDeg);
                            maxForwardOvershoot = std::max(maxForwardOvershoot, worldPos.y);
                            if (k < 60) minTurnSpeed = std::min(minTurnSpeed, instSpd);
                            if (timeToAlign < 0.0 && std::abs(rem) < (15.0 * 3.14159265358979323846 / 180.0)) {
                                timeToAlign = double(k) / 60.0;
                            }
                            if (k >= 120) {
                                postDist += length(dW);
                                ++postFrames;
                            }
                            // Measure exact delta torso roll, spine bend, head lead from skinMatrices (= model * invBind)
                            const Mat4& sPel = pal.skinMatrices[std::size_t(jBecken)];
                            const Mat4& sCh  = pal.skinMatrices[std::size_t(jBrust)];
                            const Mat4& sHd  = pal.skinMatrices[std::size_t(jKopf)];
                            const Vec pelUp = unit(sPel.transformDirection({0, 0, 1}), {0, 0, 1});
                            const double rollDeg = std::atan2(pelUp.x, std::max(0.01, pelUp.z)) * (180.0 / 3.14159265358979323846);
                            const Vec chFwd = unit(sCh.transformDirection({0, 1, 0}), {0, 1, 0});
                            const Vec hdFwd = unit(sHd.transformDirection({0, 1, 0}), {0, 1, 0});
                            const double spineDeg = std::atan2(chFwd.x, std::max(0.01, chFwd.y)) * (180.0 / 3.14159265358979323846);
                            const double headDeg  = std::atan2(hdFwd.x, std::max(0.01, hdFwd.y)) * (180.0 / 3.14159265358979323846);
                            maxBodyRollDeg = std::max(maxBodyRollDeg, std::abs(rollDeg));
                            maxSpineYawDeg = std::max(maxSpineYawDeg, std::abs(spineDeg));
                            maxHeadLeadDeg = std::max(maxHeadLeadDeg, std::abs(headDeg));
                            const Vec pBecken = posedPos(pal, jBecken);
                            minPelvisZ = std::min(minPelvisZ, pBecken.z);
                            maxPelvisZ = std::max(maxPelvisZ, pBecken.z);
                            maxPawZ = std::max(maxPawZ, std::max(posedPos(pal, jPawR).z, posedPos(pal, jPawL).z));
                            for (int p = 0; p < 4; ++p) {
                                const int si = wolf.mannBinding.mannToSkel[std::size_t(kPaws[std::size_t(p)])];
                                const Vec pl = posedPos(pal, si);
                                const Vec pw = worldPos + rightW * pl.x + fwdW * pl.y + Vec{0, 0, pl.z};
                                if (hasPrevW && pl.z < 0.025 && prevWorldPaw[std::size_t(p)].z < 0.025) {
                                    const double slip = std::hypot(pw.x - prevWorldPaw[std::size_t(p)].x,
                                                                   pw.y - prevWorldPaw[std::size_t(p)].y) * 60.0;
                                    turnSlipSum += slip;
                                    ++turnSlipN;
                                }
                                prevWorldPaw[std::size_t(p)] = pw;
                            }
                            hasPrevW = true;
                        }
                        const double avgTurnSlip = turnSlipN ? (turnSlipSum / double(turnSlipN)) : 0.0;
                        const double postSpd = postFrames ? (postDist / (double(postFrames) / 60.0)) : 0.0;
                        std::cout << "  SharpTurn [" << label << "]: alignT=" << timeToAlign
                                  << "s | peakYaw=" << peakYawRateDeg << " deg/s | overshoot=" << maxForwardOvershoot
                                  << "m | minSpd=" << minTurnSpeed << " -> exitSpd=" << postSpd
                                  << " m/s | roll=" << maxBodyRollDeg << " deg | spine=" << maxSpineYawDeg
                                  << " deg | head=" << maxHeadLeadDeg << " deg | slip=" << avgTurnSlip
                                  << " | pelZ=[" << minPelvisZ << "," << maxPelvisZ << "] maxPawZ=" << maxPawZ << "\n";
                        check(timeToAlign > 0.0 && timeToAlign <= (targetTurnDeg > 120.0 ? 1.15 : 0.85),
                              "MANN sharp turn completes rapidly like SIGGRAPH 2018 demo");
                        check(peakYawRateDeg > (targetTurnDeg > 120.0 ? 210.0 : 140.0),
                              "MANN sharp turn achieves agile quadruped pivot rate");
                        check(maxForwardOvershoot < (targetTurnDeg > 120.0 ? 0.65 : 1.05),
                              "MANN sharp turn brakes tightly into apex without wide drifting arc");
                        check(postSpd > 2.8, "MANN wolf explosively re-accelerates back to gallop after sharp turn");
                        check(maxBodyRollDeg > 12.0 && maxSpineYawDeg > 18.0 && maxHeadLeadDeg > 40.0,
                              "MANN sharp turn exhibits authentic body banking, spine C-curve, and head anticipation");
                        check(avgTurnSlip < 0.25 && minPelvisZ > 0.25 && maxPelvisZ < 0.56 && maxPawZ < 0.185,
                              "MANN sharp turn preserves planted paws and anatomical quadruped posture");
                    };
                    probeSharpTurn("Gallop->90Cut", 90.0);
                    probeSharpTurn("Gallop->180Hairpin", 180.0);
                }
            }
            auto verifyScenario = [&](const char* label, auto cmdFn, int frames) {
                MannAgentState st;
                st.initialize(wolf.mann, &wolf.mannBinding);
                double maxChestMinusPelvisZ = -1e9, minChestMinusPelvisZ = 1e9;
                double minPelvisZ = 1e9, maxPelvisZ = -1e9;
                double maxFrontPawZ = -1e9, minHeadYMinusChestY = 1e9, minHeadAlongChest = 1e9;
                double maxTrajVel = 0.0;
                for (int k = 0; k < frames; ++k) {
                    double spd = 0.0, turn = 0.0, lookYaw = 0.0, lookPitch = 0.0, lookW = 0.0;
                    std::array<double, MannNetwork::kNumStyles> sty{1, 0, 0, 0, 0, 0};
                    cmdFn(k, spd, turn, sty, lookYaw, lookPitch, lookW);
                    st.step(wolf.mann, 1.0 / 60.0, spd, turn, sty, &wolf.mannBinding);
                    for (int t = 60; t < MannAgentState::kPoints; ++t) {
                        maxTrajVel = std::max(maxTrajVel, length(st.traj[std::size_t(t)].vel));
                    }
                    SkinningPalette pal;
                    st.buildSkinningPalette(wolf.skeleton, wolf.mannBinding, lookYaw, lookPitch, lookW, pal);
                    const Vec pBecken = posedPos(pal, jBecken);
                    const Vec pBrust = posedPos(pal, jBrust);
                    const Vec pKopf = posedPos(pal, jKopf);
                    const Vec pFR = posedPos(pal, jPawR);
                    const Vec pFL = posedPos(pal, jPawL);
                    const Vec chestFwd = unit(pal.skinMatrices[std::size_t(jBrust)].transformDirection({0, 1, 0}), {0, 1, 0});
                    const Vec chestFwd2D = unit({chestFwd.x, chestFwd.y, 0.0}, {0, 1, 0});
                    const double dz = pBrust.z - pBecken.z;
                    maxChestMinusPelvisZ = std::max(maxChestMinusPelvisZ, dz);
                    minChestMinusPelvisZ = std::min(minChestMinusPelvisZ, dz);
                    minPelvisZ = std::min(minPelvisZ, pBecken.z);
                    maxPelvisZ = std::max(maxPelvisZ, pBecken.z);
                    maxFrontPawZ = std::max(maxFrontPawZ, std::max(pFR.z, pFL.z));
                    minHeadYMinusChestY = std::min(minHeadYMinusChestY, pKopf.y - pBrust.y);
                    minHeadAlongChest = std::min(minHeadAlongChest, (pKopf.x - pBrust.x) * chestFwd2D.x + (pKopf.y - pBrust.y) * chestFwd2D.y);
                }
                std::cout << "  MANN scenario [" << label << "]: pelvisZ=[" << minPelvisZ << ", " << maxPelvisZ
                          << "] chest-pelvis dZ=[" << minChestMinusPelvisZ << ", " << maxChestMinusPelvisZ
                          << "] maxFrontPawZ=" << maxFrontPawZ << " min(headY-chestY)=" << minHeadYMinusChestY
                          << " minHeadChestFwd=" << minHeadAlongChest << " maxTrajVel=" << maxTrajVel << "\n";
                check(minPelvisZ > 0.25 && maxPelvisZ < 0.56, "MANN pelvis stays at natural quadruped standing/running height");
                check(minChestMinusPelvisZ > -0.08 && maxChestMinusPelvisZ < 0.11, "MANN spine stays level without rearing or collapsing");
                check(maxFrontPawZ < 0.18, "MANN front paws stay within natural stride lift");
                check(minHeadAlongChest > 0.06 && minHeadYMinusChestY > 0.0, "MANN head stays naturally in front of chest under LookAt and hairpin turns");
                check(maxTrajVel < 5.0, "MANN future trajectory velocity remains bounded");
            };
            verifyScenario("Idle", [](int, double& s, double& t, auto& st, double&, double&, double&) {
                s = 0.0; t = 0.0; st = {1,0,0,0,0,0};
            }, 240);
            verifyScenario("StraightGallopToSuddenStop", [](int k, double& s, double& t, auto& st, double&, double&, double&) {
                if (k < 240) { s = 2.5; t = 0.0; st = {0,1,0,0,0,0}; }
                else { s = 0.0; t = 0.0; st = {1,0,0,0,0,0}; }
            }, 480);
            verifyScenario("FleeSharpTurn", [](int, double& s, double& t, auto& st, double& ly, double& lp, double& lw) {
                s = 2.5; t = 1.0; st = {0,1,0,0,0,0}; ly = 1.2; lp = 0.4; lw = 0.35;
            }, 300);
            verifyScenario("AlertTurnToFleeToIdle", [](int k, double& s, double& t, auto& st, double& ly, double& lp, double& lw) {
                if (k < 120) { s = 0.55; t = 1.0; st = {0,1,0,0,0,0}; ly = 1.3; lp = 0.6; lw = 1.0; }
                else if (k < 240) { s = 0.0; t = 0.0; st = {1,0,0,0,0,0}; ly = 1.3; lp = 0.75; lw = 1.0; }
                else if (k < 420) { s = 2.5; t = -1.0; st = {0,1,0,0,0,0}; ly = -1.3; lp = 0.3; lw = 0.35; }
                else { s = 0.0; t = 0.0; st = {1,0,0,0,0,0}; ly = 0.0; lp = 0.0; lw = 0.0; }
            }, 600);
            verifyScenario("RapidAlternatingTurns", [](int k, double& s, double& t, auto& st, double&, double&, double&) {
                s = 2.2; t = ((k / 20) % 2 == 0) ? 1.0 : -1.0; st = {0,1,0,0,0,0};
            }, 400);
            verifyScenario("IdleSharpLookAt", [](int, double& s, double& t, auto& st, double& ly, double& lp, double& lw) {
                s = 0.0; t = 1.0; st = {1,0,0,0,0,0}; ly = 1.3; lp = 0.75; lw = 1.0;
            }, 240);
            verifyScenario("RandomChaos1800", [](int k, double& s, double& t, auto& st, double& ly, double& lp, double& lw) {
                const int blk = (k / 75) % 6;
                if (blk == 0) { s = 0.0; t = 0.0; st = {1,0,0,0,0,0}; }
                else if (blk == 1) { s = 2.5; t = 0.9; st = {0,1,0,0,0,0}; }
                else if (blk == 2) { s = 1.2; t = -0.8; st = {0,1,0,0,0,0}; }
                else if (blk == 3) { s = 0.0; t = 0.0; st = {1,0,0,0,0,0}; }
                else if (blk == 4) { s = 2.5; t = 0.0; st = {0,1,0,0,0,0}; }
                else { s = 0.6; t = 1.0; st = {0,1,0,0,0,0}; }
                ly = std::sin(k * 0.07) * 1.2; lp = std::cos(k * 0.05) * 0.5; lw = 0.8;
            }, 1800);

            // End-to-end WildlifeManager GPU update stress test:
            //   1) Ecological grassland spawning density around Invoker 1
            //   2) Independent spawning in distant grassland patches (multi-region)
            //   3) Automatic hibernation (stop acting/moving) beyond 120 m
            //   4) Automatic despawn/destruction beyond 210 m
            {
                const Planet ecologyPlanet(42, TerrainPreset::Ecology);
                const Vec site = ecologyPlanet.surface(ecologyPlanet.ecologySite(Biome::Grassland));
                const Vec desertSite = ecologyPlanet.surface(ecologyPlanet.ecologySite(Biome::Desert));
                const Vec up = unit(site);
                const Vec east = unit(cross(std::abs(up.z) < 0.9 ? Vec{0, 0, 1} : Vec{1, 0, 0}, up));
                const Vec north = unit(cross(up, east));
                WildlifeManager wildlife(ecologyPlanet, 42, 4);
                std::vector<GpuSkinnedInstance> gpuInst;
                std::vector<GpuSkinMatrix> gpuBones;

                // 1) Spawn around Invoker 1 in grassland and run active close-range chase
                WildlifeStats baseSt{};
                for (int frame = 0; frame < 180; ++frame) {
                    const double ang = frame * 0.025;
                    const Vec inv = ecologyPlanet.surface(unit(site + (east * std::cos(ang) + north * std::sin(ang)) * 12.0));
                    baseSt = wildlife.updateGpu({inv}, {inv}, 1.0 / 60.0, gpuInst, gpuBones);
                    if (frame > 5) {
                        check(baseSt.activeWolves >= 3 && gpuInst.size() == baseSt.activeWolves,
                              "MANN wildlife spawns ecologically in grassland");
                        for (const auto& gm : gpuBones) {
                            for (float v : gm.m) check(std::isfinite(v), "MANN GPU skin matrix is finite");
                        }
                    }
                }
                std::cout << "  Ecological grassland near Invoker 1: " << baseSt.activeWolves << " wolves ("
                          << baseSt.activePacks << " packs, " << baseSt.dormantWolves << " dormant)\n";

                // 2) Second observer in another grassland region 450 m away also spawns wolves
                Vec secondSite = ecologyPlanet.surface(unit(site + east * 450.0));
                for (int a = 0; a < 12; ++a) {
                    const double th = a * 0.5236;
                    const Vec candDir = unit(site + (east * std::cos(th) + north * std::sin(th)) * 450.0);
                    const auto surf = ecologyPlanet.sampleSurface(candDir, 1.0, false);
                    if (ecologyPlanet.climate(candDir, surf.elevation).biome() == Biome::Grassland) {
                        secondSite = ecologyPlanet.surface(candDir);
                        break;
                    }
                }
                WildlifeStats twoRegionSt{};
                for (int f = 0; f < 45; ++f) {
                    twoRegionSt = wildlife.updateGpu({site, secondSite}, {site, secondSite}, 1.0 / 60.0, gpuInst, gpuBones);
                }
                std::cout << "  Two grassland regions: " << twoRegionSt.activeWolves << " wolves ("
                          << twoRegionSt.activePacks << " packs)\n";
                check(twoRegionSt.activeWolves > baseSt.activeWolves,
                      "ecological distribution spawns wolves across multiple grassland regions");

                // 3) Move single observer to 165 m above the grassland (in (120 m, 210 m) hibernation band):
                //    wolves stay resident but automatically stop acting (dormant) and freeze position!
                WildlifeManager sleepTest(ecologyPlanet, 42, 4);
                WildlifeStats awakeSt{};
                for (int f = 0; f < 20; ++f) {
                    awakeSt = sleepTest.updateGpu({site}, {site}, 1.0 / 60.0, gpuInst, gpuBones);
                }
                check(awakeSt.activeWolves >= 3 && awakeSt.dormantWolves == 0,
                      "nearby wolves are active before observer retreats");

                const Vec hover165 = site + up * 165.0; // > 120 m (sleep) and < 210 m (keep resident)
                WildlifeStats sleepSt = sleepTest.updateGpu({hover165}, {hover165}, 1.0 / 60.0, gpuInst, gpuBones);
                check(sleepSt.activeWolves == awakeSt.activeWolves && sleepSt.dormantWolves == sleepSt.activeWolves,
                      "wolves beyond 120 m automatically enter dormant state and stop acting");
                const auto frozenInst = gpuInst;
                for (int f = 0; f < 60; ++f) {
                    sleepSt = sleepTest.updateGpu({hover165}, {hover165}, 1.0 / 60.0, gpuInst, gpuBones);
                }
                check(sleepSt.dormantWolves == awakeSt.activeWolves && gpuInst.size() == frozenInst.size(),
                      "dormant wolves remain resident within despawn range");
                for (std::size_t wi = 0; wi < frozenInst.size(); ++wi) {
                    for (int c = 0; c < 3; ++c) {
                        check(gpuInst[wi].originHi[c] == frozenInst[wi].originHi[c] &&
                              gpuInst[wi].originLo[c] == frozenInst[wi].originLo[c],
                              "dormant wolf position stays completely frozen");
                    }
                }
                std::cout << "  Dormant check @165 m: " << sleepSt.dormantWolves << "/" << sleepSt.activeWolves
                          << " wolves frozen (anim " << sleepSt.animation.activeInstances << " active)\n";

                // 4) Move observer beyond 210 m (or to desert): wolves automatically despawn
                WildlifeStats farSt{};
                for (int f = 0; f < 45; ++f) {
                    farSt = sleepTest.updateGpu({desertSite}, {desertSite}, 1.0 / 60.0, gpuInst, gpuBones);
                }
                check(farSt.activeWolves == 0 && gpuInst.empty(),
                      "wolves automatically despawn beyond 210 m range");

                // 5) Verify Biome::Forest (Ctrl+2) and Alpine Gorge (Ctrl+6) also spawn wolves ecologically
                const Vec forestDir = ecologyPlanet.ecologySite(Biome::Forest);
                const Vec forestSite = ecologyPlanet.surface(forestDir);
                const auto fSurf = ecologyPlanet.sampleSurface(forestDir, 1.0, true);
                const auto fClim = ecologyPlanet.climate(forestDir, fSurf.elevation);
                const auto fBand = vegetationElevationBands(fClim, fSurf.elevation);
                std::cout << "  Ctrl+2 Forest site: elev=" << fSurf.elevation << " slope=" << dot(fSurf.normal, forestDir)
                          << " biome=" << int(fClim.biome()) << " grassBand=" << fBand.grass << "\n";

                const auto& alpineR = ecologyPlanet.alpineRegion();
                const Vec gorgeDir = alpineR.direction(alpineR.canyonCenter(-7900.0) + 180.0, -7900.0);
                const Vec gorgeSite = ecologyPlanet.surface(gorgeDir);
                const auto gSurf = ecologyPlanet.sampleSurface(gorgeDir, 1.0, true);
                const auto gClim = ecologyPlanet.climate(gorgeDir, gSurf.elevation);
                const auto gBand = vegetationElevationBands(gClim, gSurf.elevation);
                std::cout << "  Ctrl+6 Gorge site:  elev=" << gSurf.elevation << " slope=" << dot(gSurf.normal, gorgeDir)
                          << " biome=" << int(gClim.biome()) << " grassBand=" << gBand.grass << "\n";

                WildlifeManager forestTest(ecologyPlanet, 42, 4);
                WildlifeStats forestSt{};
                for (int f = 0; f < 10; ++f) {
                    forestSt = forestTest.updateGpu({forestSite}, {forestSite}, 1.0 / 60.0, gpuInst, gpuBones);
                }
                std::cout << "  Ecological forest (Ctrl+2): " << forestSt.activeWolves << " wolves ("
                          << forestSt.activePacks << " packs)\n";

                WildlifeManager gorgeTest(ecologyPlanet, 42, 4);
                WildlifeStats gorgeSt{};
                for (int f = 0; f < 10; ++f) {
                    gorgeSt = gorgeTest.updateGpu({gorgeSite}, {gorgeSite}, 1.0 / 60.0, gpuInst, gpuBones);
                }
                std::cout << "  Ecological alpine gorge (Ctrl+6): " << gorgeSt.activeWolves << " wolves ("
                          << gorgeSt.activePacks << " packs)\n";
                check(forestSt.activeWolves >= 2, "wolves spawn ecologically in Biome::Forest");
                check(gorgeSt.activeWolves >= 2, "wolves spawn ecologically in Ctrl+6 alpine gorge valley");

                const Vec gobiDir = ecologyPlanet.ecologySite(Biome::Gobi);
                const Vec gobiSite = ecologyPlanet.surface(gobiDir);
                const auto gbSurf = ecologyPlanet.sampleSurface(gobiDir, 1.0, true);
                const auto gbClim = ecologyPlanet.climate(gobiDir, gbSurf.elevation);
                const auto gbBand = vegetationElevationBands(gbClim, gbSurf.elevation);
                std::cout << "  Ctrl+5 Gobi site:   elev=" << gbSurf.elevation << " slope=" << dot(gbSurf.normal, gobiDir)
                          << " biome=" << int(gbClim.biome()) << " grassBand=" << gbBand.grass << "\n";
                WildlifeManager gobiTest(ecologyPlanet, 42, 4);
                WildlifeStats gobiSt{};
                for (int f = 0; f < 10; ++f) {
                    gobiSt = gobiTest.updateGpu({gobiSite}, {gobiSite}, 1.0 / 60.0, gpuInst, gpuBones);
                }
                std::cout << "  Ecological Gobi (Ctrl+5): " << gobiSt.activeWolves << " wolves ("
                          << gobiSt.activePacks << " packs)\n";
                check(gobiSt.activeWolves >= 2, "wolves spawn ecologically in Biome::Gobi");

                const Vec snowDir=ecologyPlanet.ecologySite(Biome::Snow);
                const Vec snowSite=ecologyPlanet.surface(snowDir);
                WildlifeManager winterWolves(ecologyPlanet,42,4);
                SnowTracks winterTracks;
                winterTracks.reset(snowSite);
                winterWolves.updateGpu({snowSite},{snowSite},1.0/60,gpuInst,gpuBones);
                const auto snowWolf=winterWolves.nearestWolf(snowSite);
                check(snowWolf.has_value(),"wolves spawn in the Ctrl+3 snow basin");
                const auto winterWolf=winterWolves.findWolf(*snowWolf);
                winterWolves.setPlayerControl({*snowWolf,true,winterWolf->forward,2.5,false,false});
                unsigned liftSeed=0;
                for (int frame=1; frame<=120; ++frame) {
                    winterTracks.expire(double(frame)/60);
                    const auto controlledWolf=winterWolves.findWolf(*snowWolf);
                    check(controlledWolf.has_value(),"the controlled snow wolf remains active");
                    winterWolves.updateGpu({snowSite},{snowSite},1.0/60,gpuInst,gpuBones,&winterTracks,controlledWolf->position);
                    if (!winterTracks.lifts().empty()) liftSeed=winterTracks.lifts().back().seed;
                }
                std::cout << "  Ctrl+3 snow contacts: " << winterTracks.stamps().size() << ", lift bursts: " << liftSeed << '\n';
                check(winterTracks.stamps().size()>=4,"planted wolf paws stamp the snow on the current terrain");
                check(liftSeed>0,"a moving wolf lifts snow powder from a planted paw");
                winterTracks.expire(SnowTracks::recoverySeconds+3);
                check(winterTracks.stamps().empty() && winterTracks.lifts().empty(),"snow contacts and powder expire");
                SnowTracks::Paw standingPaw;
                const auto snowForward=frameAt(snowDir)[0];
                constexpr SnowpackSample shallowSnow{.39,.50};
                winterTracks.reset(snowSite);
                winterTracks.stepPaw(standingPaw,snowSite,snowDir,snowForward,.012,1,shallowSnow,1.0/60);
                winterTracks.expire(SnowTracks::recoverySeconds-.5);
                winterTracks.stepPaw(standingPaw,snowSite,snowDir,snowForward,.012,1,shallowSnow,1.0/60);
                winterTracks.expire(SnowTracks::recoverySeconds+.5);
                check(winterTracks.stamps().size()==1 && winterTracks.lifts().empty(),
                      "a stationary paw keeps its depression without spawning powder");
                winterTracks.stepPaw(standingPaw,snowSite+snowForward*3,snowDir,snowForward,.2,1,shallowSnow,1.0/60);
                check(winterTracks.lifts().empty(),"a teleported paw does not kick up powder");
                std::array<SnowTracks::Invoker,2> invokersInSnow{};
                winterTracks.reset(snowSite);
                for (int frame=0; frame<=40; ++frame) {
                    winterTracks.expire(double(frame)/60);
                    for (std::size_t i=0; i<invokersInSnow.size(); ++i) {
                        const Vec position=snowSite+snowForward*(frame*.042)+cross(snowDir,snowForward)*double(i);
                        winterTracks.stepInvoker(invokersInSnow[i],position,snowForward,shallowSnow,1.0/60);
                    }
                }
                check(invokersInSnow[0].sink>.15 && invokersInSnow[1].sink>.15 &&
                      winterTracks.stamps().size()>=14 && !winterTracks.lifts().empty(),
                      "both default invokers settle and move through the snow");
                const auto powderCount=winterTracks.lifts().size();
                winterTracks.stepInvoker(invokersInSnow[0],snowSite+snowForward*20,snowForward,shallowSnow,1.0/60);
                check(winterTracks.lifts().size()==powderCount && invokersInSnow[0].sink<.05,
                      "a teleported invoker starts a new contact without a long trail or a powder burst");

                // Verify ray picking, direct player control, and Shift-sprint speed boost on live MANN wolves.
                const auto infos = gorgeTest.wolfInfos();
                check(!infos.empty(), "wolfInfos exposes active MANN wolves");
                const auto& tw = infos.front();
                const Vec upW = unit(tw.up, unit(tw.position));
                const Vec sideW = unit(cross(tw.forward, upW), {1, 0, 0});
                const Vec bodyCenter = tw.position + upW * (0.30 * tw.scale);
                const Vec rayOrigin = bodyCenter + sideW * 12.0 + upW * 1.5;
                const auto hitId = gorgeTest.pickWolf(rayOrigin, unit(bodyCenter - rayOrigin), 100.0);
                const auto missId = gorgeTest.pickWolf(rayOrigin, unit(bodyCenter + upW * 12.0 - rayOrigin), 100.0);
                check(hitId.has_value() && *hitId == tw.id, "pickWolf accurately hits targeted MANN wolf");
                check(!missId.has_value(), "pickWolf misses off-axis ray");

                const Vec trotDir = unit(tw.forward - upW * dot(tw.forward, upW));
                gorgeTest.setPlayerControl({tw.id, true, trotDir, 3.4, false, false});
                for (int f = 0; f < 45; ++f) {
                    gorgeTest.updateGpu({forestSite}, {forestSite}, 1.0 / 60.0, gpuInst, gpuBones);
                }
                const auto midTrot = gorgeTest.findWolf(tw.id);
                check(midTrot.has_value(), "controlled wolf remains valid during trot warmup");
                const Vec trotStart = midTrot->position;
                for (int f = 0; f < 90; ++f) {
                    gorgeTest.updateGpu({forestSite}, {forestSite}, 1.0 / 60.0, gpuInst, gpuBones);
                }
                const auto afterTrot = gorgeTest.findWolf(tw.id);
                check(afterTrot.has_value() && !afterTrot->dormant, "controlled MANN wolf stays awake and never despawns");
                const Vec trotMoved = afterTrot->position - trotStart;
                const double trotDist = length(trotMoved - upW * dot(trotMoved, upW));

                const Vec sprintStart = afterTrot->position;
                const Vec sprintDir = unit(afterTrot->forward - upW * dot(afterTrot->forward, upW));
                gorgeTest.setPlayerControl({tw.id, true, sprintDir, 7.2, false, true});
                for (int f = 0; f < 90; ++f) {
                    gorgeTest.updateGpu({forestSite}, {forestSite}, 1.0 / 60.0, gpuInst, gpuBones);
                }
                const auto afterSprint = gorgeTest.findWolf(tw.id);
                check(afterSprint.has_value() && afterSprint->sprinting, "Shift sprint activates MANN wolf sprint state");
                const Vec sprintMoved = afterSprint->position - sprintStart;
                const double sprintDist = length(sprintMoved - upW * dot(sprintMoved, upW));
                std::cout << "  MANN Player Wolf Control (1.5s @ 60Hz): W trot=" << trotDist << " m ("
                          << (trotDist / 1.5) << " m/s) vs Shift+W sprint=" << sprintDist << " m ("
                          << (sprintDist / 1.5) << " m/s, hudSpeed=" << afterSprint->actualSpeed << " m/s)\n";
                check(trotDist > 2.5 && sprintDist > trotDist * 2.1 && sprintDist > 7.5,
                      "Shift sprint visibly accelerates MANN wolf to >2.1x normal trot speed");

                // Verify live player-controlled 180 deg hairpin reversal from full Shift gallop!
                const Vec revDir = unit(sprintDir * -1.0);
                gorgeTest.setPlayerControl({tw.id, true, revDir, 7.2, false, true});
                double revAlignT = -1.0;
                for (int f = 0; f < 90; ++f) {
                    gorgeTest.updateGpu({forestSite}, {forestSite}, 1.0 / 60.0, gpuInst, gpuBones);
                    const auto cur = gorgeTest.findWolf(tw.id);
                    if (cur && revAlignT < 0.0) {
                        const Vec curF = unit(cur->forward - upW * dot(cur->forward, upW));
                        if (dot(curF, revDir) > 0.90) revAlignT = double(f + 1) / 60.0;
                    }
                }
                const auto afterRev = gorgeTest.findWolf(tw.id);
                check(afterRev.has_value() && revAlignT > 0.0 && revAlignT < 1.20,
                      "Player-controlled MANN wolf executes crisp 180 deg hairpin reversal from Shift gallop");
                std::cout << "  MANN Player 180 deg Hairpin Reversal: aligned within 25 deg in " << revAlignT
                          << " s (exit hudSpeed=" << afterRev->actualSpeed << " m/s)\n";
                gorgeTest.setPlayerControl({});
            }

            std::cout << "SIGGRAPH 2018 MANN verified: " << wolf.skeleton.jointCount() << " joints, "
                      << (wolf.meshLods[0].vertices.size() / 3) << " LOD0 / "
                      << (wolf.meshLods[1].vertices.size() / 3) << " LOD1 / "
                      << (wolf.meshLods[2].vertices.size() / 3) << " LOD2 tris, forward step="
                      << agent.lastRootDeltaLocal.y << " m/frame.\n";
            return 0;
        }
        check(wolf.motionDb.frameCount() >= 100, "Motion Matching database has >= 100 sampled frames");
        const std::size_t tri0 = wolf.meshLods[0].vertices.size() / 3;
        const std::size_t tri1 = wolf.meshLods[1].vertices.size() / 3;
        const std::size_t tri2 = wolf.meshLods[2].vertices.size() / 3;
        check(wolf.meshLods[0].vertices.size() % 3 == 0 && tri0 >= 4000, "LOD0 wildlife mesh has >= 4000 tris");
        check(wolf.meshLods[1].vertices.size() % 3 == 0 && tri1 <= tri0 && tri1 >= 1000, "LOD1 wildlife mesh valid");
        check(wolf.meshLods[2].vertices.size() % 3 == 0 && tri2 <= tri1 && tri2 >= 300, "LOD2 wildlife mesh valid");

        // When using the built-in SDF LOD2 (32 joints, no separate eyes/mane), verify 0 open boundary edges.
        if (wolf.skeleton.jointCount() == 32 && tri2 < tri0) {
            const auto& v2 = wolf.meshLods[2].vertices;
            auto qkey = [](Vec p) {
                return std::array<std::int64_t, 3>{std::llround(p.x * 10000.0), std::llround(p.y * 10000.0), std::llround(p.z * 10000.0)};
            };
            using Key = std::array<std::int64_t, 3>;
            std::map<std::pair<Key, Key>, int> edgeCounts;
            for (std::size_t i = 0; i < v2.size(); i += 3) {
                const Key k[3]{qkey(v2[i].position), qkey(v2[i + 1].position), qkey(v2[i + 2].position)};
                for (int e = 0; e < 3; ++e) {
                    Key a = k[e], b = k[(e + 1) % 3];
                    if (b < a) std::swap(a, b);
                    ++edgeCounts[{a, b}];
                }
            }
            std::size_t openEdges = 0;
            for (const auto& [edge, cnt] : edgeCounts) if (cnt < 2) ++openEdges;
            check(openEdges == 0, "built-in SDF skin mesh is 100% watertight with 0 open boundary edges");
        }

        std::size_t multiBoneVerts = 0;
        for (int lod = 0; lod < 3; ++lod) {
            for (const auto& v : wolf.meshLods[std::size_t(lod)].vertices) {
                const float sumW = v.weights[0] + v.weights[1] + v.weights[2] + v.weights[3];
                check(std::abs(sumW - 1.0f) < 1e-4f, "skinned vertex weights sum to 1");
                int activeBones = 0;
                for (int b = 0; b < 4; ++b) {
                    check(v.joints[b] < wolf.skeleton.jointCount(), "joint index in bounds");
                    if (v.weights[b] > 0.05f) ++activeBones;
                }
                if (lod == 0 && activeBones >= 2) ++multiBoneVerts;
            }
        }
        check(multiBoneVerts > wolf.meshLods[0].vertices.size() / 2, "smooth multi-bone skinning weights applied");

        Pose bindPose;
        bindPose.local.resize(wolf.skeleton.jointCount());
        for (std::size_t i = 0; i < wolf.skeleton.jointCount(); ++i) bindPose.local[i] = wolf.skeleton.joint(i).bindLocal;
        SkinningPalette bindPalette;
        computeSkinningPalette(wolf.skeleton, bindPose, bindPalette);
        for (const auto& mat : bindPalette.skinMatrices) {
            for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) {
                const double expected = (r == c) ? 1.0 : 0.0;
                check(std::abs(mat.m[r][c] - expected) < 1e-9, "bind pose produces identity skinning matrix");
            }
        }

        // 2. Verify Motion Matching + LookAt + 2-Bone Leg IK + 4-thread TBB determinism.
        const int flU = wolf.skeleton.findJoint("FrontUpperL");
        const int flL = wolf.skeleton.findJoint("FrontLowerL");
        const int flP = wolf.skeleton.findJoint("FrontPawL");
        const Vec shoulderBind = bindPalette.modelMatrices[std::size_t(flU)].transformPoint({0, 0, 0});
        const Vec elbowBind = bindPalette.modelMatrices[std::size_t(flL)].transformPoint({0, 0, 0});
        const Vec pawBind = bindPalette.modelMatrices[std::size_t(flP)].transformPoint({0, 0, 0});
        const double limbReach = length(elbowBind - shoulderBind) + length(pawBind - elbowBind);
        const Vec ikTarget = shoulderBind + Vec{0.0, 0.06, -limbReach * 0.78};

        std::vector<AnimatedInstance> singleInstances(8);
        for (std::size_t i = 0; i < singleInstances.size(); ++i) {
            auto& inst = singleInstances[i];
            inst.id = i + 1;
            inst.motionId = (1ull << 62) | inst.id;
            inst.skeleton = &wolf.skeleton;
            inst.mesh = &wolf.meshLods[i < 4 ? 0 : 1];
            inst.motionMatcher.enabled = true;
            inst.motionMatcher.database = &wolf.motionDb;
            inst.motionMatcher.desired.speed = 3.8;
            inst.motionMatcher.desired.yawRate = 0.4;
            inst.motionMatcher.desired.futurePos = {{{0, 0.57, 0}, {0, 1.33, 0}, {0, 2.28, 0}}};
            inst.inertializer.halfLife = 0.14;
            inst.procedural.pelvisJoint = wolf.skeleton.findJoint("Pelvis");
            inst.procedural.lumbarJoint = wolf.skeleton.findJoint("Lumbar");
            inst.procedural.spineJoint = wolf.skeleton.findJoint("Spine");
            inst.procedural.midSpineJoint = wolf.skeleton.findJoint("MidSpine");
            inst.procedural.chestJoint = wolf.skeleton.findJoint("Chest");
            inst.procedural.neckJoint = wolf.skeleton.findJoint("NeckBase");
            inst.procedural.neckUpperJoint = wolf.skeleton.findJoint("NeckUpper");
            inst.procedural.headJoint = wolf.skeleton.findJoint("Head");
            inst.procedural.lookAtWeight = 1.0;
            inst.procedural.lookAtYaw = 0.65;
            inst.procedural.lookAtPitch = 0.25;
            inst.procedural.turnCurvature = 0.30;
            inst.procedural.turnBank = -0.10;
            inst.procedural.pelvisOffsetZ = -0.02;
            inst.procedural.bodyPitch = 0.08;
            inst.procedural.limbIK[0] = {true, flU, flL, flP, ikTarget, {0, -1, 0}, 1.0, -0.2};
            inst.worldOrigin = {double(i) * 5.0, 10.0, planetRadius};
            inst.worldRight = {1, 0, 0};
            inst.worldForward = {0, 1, 0};
            inst.worldUp = {0, 0, 1};
            inst.worldScale = 1.0;
        }
        auto multiInstances = singleInstances;
        AnimationSystem singleThread(1), multiThread(4);
        std::vector<Vertex> vertsSingle, vertsMulti;
        const auto sStats = singleThread.update(singleInstances, 0.05, vertsSingle);
        const auto mStats = multiThread.update(multiInstances, 0.05, vertsMulti);
        check(sStats.totalVertices == mStats.totalVertices && vertsSingle.size() == vertsMulti.size() && !vertsSingle.empty(),
              "multi-threaded BlendSpace+IK skinning vertex count matches");
        for (std::size_t i = 0; i < vertsSingle.size(); ++i) {
            check(length(vertsSingle[i].position - vertsMulti[i].position) < 1e-11 &&
                  length(vertsSingle[i].normal - vertsMulti[i].normal) < 1e-11 &&
                  vertsSingle[i].color == vertsMulti[i].color &&
                  vertsSingle[i].motionId == vertsMulti[i].motionId,
                  "multi-threaded BlendSpace+LookAt+IK skinning matches single-threaded output");
        }

        // Verify LookAt actually rotates the Head joint significantly compared to neutral (lookAtWeight=0).
        const int headIdx = wolf.skeleton.findJoint("Head");
        check(headIdx >= 0, "head joint exists");
        auto neutralInst = multiInstances;
        neutralInst[0].procedural.lookAtWeight = 0.0;
        std::vector<Vertex> neutralVerts;
        multiThread.update(neutralInst, 0.0, neutralVerts);
        const Vec headFwdLookAt = multiInstances[0].palette.modelMatrices[std::size_t(headIdx)].transformDirection({0, 1, 0});
        const Vec headFwdNeutral = neutralInst[0].palette.modelMatrices[std::size_t(headIdx)].transformDirection({0, 1, 0});
        check(length(headFwdLookAt - headFwdNeutral) > 0.25, "LookAt measurably rotates head toward target");
        const Vec solvedPaw = multiInstances[0].palette.modelMatrices[std::size_t(flP)].transformPoint({0, 0, 0});
        check(length(solvedPaw - ikTarget) < 0.015, "2-Bone Limb IK reaches target paw position");

        // 3. Verify WildlifeManager dynamic spawning, LOD selection, IK locomotion, and despawning.
        const Planet ecologyPlanet(42, TerrainPreset::Ecology);
        const Vec grasslandSite = ecologyPlanet.surface(ecologyPlanet.ecologySite(Biome::Grassland));
        const Vec desertSite = ecologyPlanet.surface(ecologyPlanet.ecologySite(Biome::Desert));
        WildlifeManager wildlife(ecologyPlanet, 42, 4);
        std::vector<Vertex> frameVerts;
        WildlifeStats wStats{};
        for (int step = 0; step < 30; ++step) {
            frameVerts.clear();
            wStats = wildlife.update({grasslandSite}, 0.1, frameVerts);
        }
        check(wStats.activeWolves >= 3 && wStats.activePacks >= 1, "wolf packs spawn dynamically in grassland");
        check(!frameVerts.empty(), "spawned wolves produce skinned vertices");

        const Vec firstPos = frameVerts[0].position;
        frameVerts.clear();
        wildlife.update({grasslandSite}, 0.25, frameVerts);
        check(length(frameVerts[0].position - firstPos) > 1e-4, "wolves animate and move over time");

        // 3b. Verify ray picking, direct player control, and non-despawn protection for a controlled wolf.
        const auto infos = wildlife.wolfInfos();
        check(!infos.empty(), "wolfInfos exposes active wolves");
        const auto& targetWolf = infos.front();
        const Vec upW = unit(targetWolf.up, unit(targetWolf.position));
        const Vec sideW = unit(cross(targetWolf.forward, upW), {1, 0, 0});
        const Vec bodyCenter = targetWolf.position + upW * (0.35 * targetWolf.scale);
        const Vec rayOrigin = bodyCenter + sideW * 12.0 + upW * 1.5;
        const Vec hitDir = unit(bodyCenter - rayOrigin);
        const Vec missDir = unit(bodyCenter + upW * 12.0 - rayOrigin);
        const auto pickedHit = wildlife.pickWolf(rayOrigin, hitDir, 100.0);
        const auto pickedMiss = wildlife.pickWolf(rayOrigin, missDir, 100.0);
        check(pickedHit.has_value() && *pickedHit == targetWolf.id, "pickWolf accurately hits targeted wolf");
        check(!pickedMiss.has_value(), "pickWolf misses off-axis ray");

        const Vec startControlledPos = targetWolf.position;
        const Vec steerDir = unit(targetWolf.forward * 0.7 + sideW * 0.7);
        wildlife.setPlayerControl({targetWolf.id, true, steerDir, 3.1, false, false});
        std::vector<GpuSkinnedInstance> gpuInst;
        std::vector<GpuSkinMatrix> gpuBones;
        for (int step = 0; step < 90; ++step) {
            wildlife.updateGpu({desertSite}, {desertSite}, 1.0 / 60.0, gpuInst, gpuBones);
        }
        const auto afterTrot = wildlife.findWolf(targetWolf.id);
        check(afterTrot.has_value() && !afterTrot->dormant, "player-controlled wolf stays awake and never despawns");
        const Vec movedTrot = afterTrot->position - startControlledPos;
        const double trotDist = length(movedTrot - upW * dot(movedTrot, upW));
        check(trotDist > 1.8 && dot(unit(movedTrot - upW * dot(movedTrot, upW)), steerDir) > 0.55,
              "player-controlled wolf steers and runs along commanded direction");

        // Verify Shift sprint accelerates into a measurably faster bounding gallop (~2.3-3x trot speed).
        const Vec sprintStartPos = afterTrot->position;
        const Vec sprintDir = unit(afterTrot->forward - upW * dot(afterTrot->forward, upW));
        wildlife.setPlayerControl({targetWolf.id, true, sprintDir, 7.2, false, true});
        for (int step = 0; step < 90; ++step) {
            wildlife.updateGpu({desertSite}, {desertSite}, 1.0 / 60.0, gpuInst, gpuBones);
        }
        const auto afterSprint = wildlife.findWolf(targetWolf.id);
        check(afterSprint.has_value() && afterSprint->sprinting, "Shift sprint activates wolf sprint state");
        const Vec movedSprint = afterSprint->position - sprintStartPos;
        const double sprintDist = length(movedSprint - upW * dot(movedSprint, upW));
        std::cout << "  Player wolf control (1.5s @ 60Hz): trotDist=" << trotDist << " m ("
                  << (trotDist / 1.5) << " m/s) vs Shift sprintDist=" << sprintDist << " m ("
                  << (sprintDist / 1.5) << " m/s, actualSpeed=" << afterSprint->actualSpeed << " m/s)\n";
        check(sprintDist > trotDist * 2.1 && sprintDist > 8.0,
              "Shift sprint visibly accelerates controlled wolf to >2.1x trot speed");
        wildlife.setPlayerControl({});

        for (int step = 0; step < 15; ++step) {
            frameVerts.clear();
            wStats = wildlife.update({desertSite}, 0.2, frameVerts);
        }
        check(wStats.activeWolves == 0 && frameVerts.empty(), "wolves despawn when invokers leave grassland");

        // 4. Optional end-to-end GLB loader verification (e.g. exported from Blender 5.3).
        if (argc > 1 && argv[1] && argv[1][0] != '\0') {
            GlbSkinnedAsset glb;
            std::string err;
            check(loadGlbSkinnedAsset(argv[1], glb, true, &err), ("GLB load failed: " + err).c_str());
            check(glb.skeleton.finalized() && glb.skeleton.jointCount() >= 3, "GLB skeleton finalized with >= 3 joints");
            check(!glb.mesh.vertices.empty() && glb.mesh.vertices.size() % 3 == 0, "GLB skinned mesh has valid triangles");
            check(!glb.clips.empty(), "GLB contains >= 1 skeletal animation clip");
            std::vector<AnimatedInstance> glbInst(1);
            glbInst[0].id = 99;
            glbInst[0].skeleton = &glb.skeleton;
            glbInst[0].mesh = &glb.mesh;
            glbInst[0].play(&glb.clips[0], 0.0);
            std::vector<Vertex> glbOut;
            multiThread.update(glbInst, 0.1, glbOut);
            check(glbOut.size() == glb.mesh.vertices.size(), "GLB TBB skinning vertex count matches");
            std::cout << "GLB Loader verified (" << argv[1] << "): " << glb.skeleton.jointCount()
                      << " joints, " << (glb.mesh.vertices.size() / 3) << " tris, "
                      << glb.clips.size() << " clips.\n";
        }

        std::cout << "Animation & Wildlife: 32-joint watertight SDF wolf (LOD0=" << tri0
                  << " / LOD1=" << tri1 << " / LOD2=" << tri2 << " tris, " << wolf.motionDb.frameCount()
                  << " MotionMatching frames), 4-thread TBB Inertialized+LookAt+IK ("
                  << mStats.updateMs << " ms for 8 wolves), and physical grassland pack AI passed.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
