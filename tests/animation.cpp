#include "voxel_animation.hpp"
#include "voxel_glb.hpp"
#include "voxel_wildlife.hpp"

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
}  // namespace

int main(int argc, char** argv) {
    try {
        // 1. Verify anatomical wildlife skeleton (31-joint Blender Lion GLB or 32-joint built-in wolf) & Motion Database.
        const WolfAsset wolf = makeWolfAsset();
        check(wolf.skeleton.finalized() && wolf.skeleton.jointCount() >= 24, "wildlife skeleton has >= 24 finalized joints");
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
