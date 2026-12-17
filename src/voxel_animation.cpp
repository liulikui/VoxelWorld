#include "voxel_animation.hpp"

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <thread>

namespace voxel {
namespace {

double wrapTime(double time, double duration, bool loop) {
    if (duration <= 1e-9) return 0.0;
    if (loop) {
        double wrapped = std::fmod(time, duration);
        if (wrapped < 0.0) wrapped += duration;
        return wrapped;
    }
    return std::clamp(time, 0.0, duration);
}

void rotateJoint(Pose& pose, int joint, double pitchX, double yawY, double rollZ, Vec dTrans = {}) {
    if (joint < 0 || std::size_t(joint) >= pose.local.size()) return;
    auto& t = pose.local[std::size_t(joint)];
    t.translation = t.translation + dTrans;
    t.rotation = (t.rotation * Quat::fromEuler(pitchX, yawY, rollZ)).normalized();
}

Quat quatConjugate(const Quat& q) { return {-q.x, -q.y, -q.z, q.w}; }

// Maps unit quaternion to axis-angle rotation vector (shortest arc).
Vec quatToRotVec(Quat q) {
    q = q.normalized();
    if (q.w < 0.0) q = {-q.x, -q.y, -q.z, -q.w};
    const Vec v{q.x, q.y, q.z};
    const double s = length(v);
    if (s < 1e-8) return v * 2.0;
    const double angle = 2.0 * std::atan2(s, std::clamp(q.w, -1.0, 1.0));
    return v * (angle / s);
}

Quat rotVecToQuat(Vec rv) {
    const double angle = length(rv);
    if (angle < 1e-8) return Quat{rv.x * 0.5, rv.y * 0.5, rv.z * 0.5, 1.0}.normalized();
    return Quat::fromAxisAngle(rv / angle, angle);
}

// Critically-damped 2nd-order spring decay (exact closed form, unconditional stability).
void decaySpringVec(Vec& x, Vec& v, double halfLife, double dt) {
    if (dt <= 1e-8) return;
    const double y = (4.0 * 0.69314718056) / std::max(halfLife, 1e-4);
    const double ey = std::exp(-y * dt);
    const Vec j1 = v + x * y;
    x = (x + j1 * dt) * ey;
    v = (v - j1 * (y * dt)) * ey;
}

void triggerInertializer(InertializerState& iz, const Pose& fromPose, const Pose& toPose, double dt) {
    const std::size_t n = toPose.local.size();
    iz.posOffset.resize(n);
    iz.posVel.resize(n);
    iz.rotOffset.resize(n);
    iz.rotVel.resize(n);
    const double invDt = dt > 1e-4 ? (1.0 / dt) : 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const Vec dPos = fromPose.local[i].translation - toPose.local[i].translation;
        const Quat dRot = (fromPose.local[i].rotation * quatConjugate(toPose.local[i].rotation)).normalized();
        iz.posOffset[i] = dPos;
        iz.rotOffset[i] = quatToRotVec(dRot);
        // Preserve outgoing velocity smoothly without injecting spikes
        if (iz.initialized && i < iz.lastPose.local.size() && invDt > 0.0) {
            const Vec prevVel = (fromPose.local[i].translation - iz.lastPose.local[i].translation) * invDt;
            iz.posVel[i] = prevVel * 0.35;
            const Vec prevAngVel = quatToRotVec(fromPose.local[i].rotation * quatConjugate(iz.lastPose.local[i].rotation)) * invDt;
            iz.rotVel[i] = prevAngVel * 0.35;
        } else {
            iz.posVel[i] = {};
            iz.rotVel[i] = {};
        }
    }
    iz.initialized = true;
}

void stepInertializer(InertializerState& iz, Pose& pose, double dt) {
    const std::size_t n = pose.local.size();
    if (!iz.initialized || iz.posOffset.size() != n) {
        iz.posOffset.assign(n, {});
        iz.posVel.assign(n, {});
        iz.rotOffset.assign(n, {});
        iz.rotVel.assign(n, {});
        iz.lastPose = pose;
        iz.initialized = true;
        return;
    }
    for (std::size_t i = 0; i < n; ++i) {
        decaySpringVec(iz.posOffset[i], iz.posVel[i], iz.halfLife, dt);
        decaySpringVec(iz.rotOffset[i], iz.rotVel[i], iz.halfLife, dt);
        pose.local[i].translation = pose.local[i].translation + iz.posOffset[i];
        pose.local[i].rotation = (rotVecToQuat(iz.rotOffset[i]) * pose.local[i].rotation).normalized();
    }
    iz.lastPose = pose;
}

void advanceInstance(AnimatedInstance& inst, double dt, Pose& poseA, Pose& poseB, Pose& poseC) {
    if (!inst.skeleton || !inst.skeleton->finalized()) return;
    const auto& skel = *inst.skeleton;

    if (inst.motionMatcher.enabled && inst.motionMatcher.database && inst.motionMatcher.database->frameCount() > 0) {
        auto& mm = inst.motionMatcher;
        const auto& db = *mm.database;
        mm.searchCooldown -= dt;

        // Advance current frame along clip at playRate
        if (mm.currentFrame < 0 || std::size_t(mm.currentFrame) >= db.frameCount()) {
            mm.currentFrame = db.queryBestFrame(mm.desired, -1, 0.0);
            mm.frameTimeAcc = 0.0;
        } else if (dt > 0.0) {
            mm.frameTimeAcc += dt * std::max(0.25, mm.playRate);
            const double frameDt = db.frame(std::size_t(mm.currentFrame)).dt;
            while (mm.frameTimeAcc >= frameDt) {
                mm.frameTimeAcc -= frameDt;
                const int nxt = db.frame(std::size_t(mm.currentFrame)).nextFrame;
                if (nxt >= 0) mm.currentFrame = nxt;
                else break;
            }
        }

        // Periodic Motion Matching search for best trajectory + gait phase match
        if (mm.searchCooldown <= 0.0) {
            mm.searchCooldown = mm.searchInterval;
            const int best = db.queryBestFrame(mm.desired, mm.currentFrame, 0.08);
            if (best != mm.currentFrame && best >= 0) {
                const Pose& prevPose = inst.inertializer.initialized
                    ? inst.inertializer.lastPose
                    : db.frame(std::size_t(mm.currentFrame)).pose;
                triggerInertializer(inst.inertializer, prevPose, db.frame(std::size_t(best)).pose, std::max(dt, 1.0 / 60.0));
                mm.currentFrame = best;
                mm.frameTimeAcc = 0.0;
            }
        }

        // Interpolate smoothly between currentFrame and nextFrame in the database
        const auto& f0 = db.frame(std::size_t(mm.currentFrame));
        const int nextIdx = f0.nextFrame >= 0 ? f0.nextFrame : mm.currentFrame;
        const double alpha = std::clamp(mm.frameTimeAcc / std::max(f0.dt, 1e-4), 0.0, 1.0);
        blendPoses(f0.pose, db.frame(std::size_t(nextIdx)).pose, alpha, poseA);

        // Optional override state clip (e.g. Howl)
        if (inst.overrideClip && inst.overrideWeight > 1e-4) {
            inst.overrideTime = wrapTime(inst.overrideTime + dt, inst.overrideClip->duration, inst.overrideClip->loop);
            sampleAnimationClip(skel, *inst.overrideClip, inst.overrideTime, poseB);
            const double ow = std::clamp(inst.overrideWeight, 0.0, 1.0);
            const double smoothOw = ow * ow * (3.0 - 2.0 * ow);
            blendPoses(poseA, poseB, smoothOw, poseA);
        }

        // Apply critically-damped spring inertialization for zero-pop motion transitions
        stepInertializer(inst.inertializer, poseA, dt);

        applyProceduralLayer(skel, inst.procedural, poseA);
        computeSkinningPalette(skel, poseA, inst.palette);
        return;
    }

    if (inst.locomotion.enabled) {
        auto& loc = inst.locomotion;
        if (loc.idleClip) loc.idleTime = wrapTime(loc.idleTime + dt, loc.idleClip->duration, loc.idleClip->loop);
        // Sample idle base pose
        if (loc.idleClip) sampleAnimationClip(skel, *loc.idleClip, loc.idleTime, poseA);
        else {
            poseA.local.resize(skel.jointCount());
            for (std::size_t i = 0; i < skel.jointCount(); ++i) poseA.local[i] = skel.joint(i).bindLocal;
        }

        // Sample phase-synchronized 1D gait blend (Walk / Trot / Run)
        const double moveW = std::clamp(loc.moveWeight, 0.0, 1.0);
        if (moveW > 1e-4) {
            bool hasGait = false;
            double accW = 0.0;
            for (std::size_t g = 0; g < 3; ++g) {
                const double w = loc.gaitWeights[g];
                const auto* clip = loc.gaitClips[g];
                if (!clip || w <= 1e-4) continue;
                const double t = wrapTime(loc.syncPhase * clip->duration, clip->duration, clip->loop);
                if (!hasGait) {
                    sampleAnimationClip(skel, *clip, t, poseB);
                    accW = w;
                    hasGait = true;
                } else {
                    sampleAnimationClip(skel, *clip, t, poseC);
                    const double blendAlpha = w / (accW + w);
                    blendPoses(poseB, poseC, blendAlpha, poseB);
                    accW += w;
                }
            }
            if (hasGait) {
                blendPoses(poseA, poseB, moveW, poseA);
            }
        }

        // Optional override state clip (e.g. Howl)
        if (inst.overrideClip && inst.overrideWeight > 1e-4) {
            inst.overrideTime = wrapTime(inst.overrideTime + dt, inst.overrideClip->duration, inst.overrideClip->loop);
            sampleAnimationClip(skel, *inst.overrideClip, inst.overrideTime, poseB);
            const double ow = std::clamp(inst.overrideWeight, 0.0, 1.0);
            const double smoothOw = ow * ow * (3.0 - 2.0 * ow);
            blendPoses(poseA, poseB, smoothOw, poseA);
        }

        applyProceduralLayer(skel, inst.procedural, poseA);
        computeSkinningPalette(skel, poseA, inst.palette);
        return;
    }

    if (!inst.primaryClip) return;
    const double step = dt * inst.playbackRate;
    inst.primaryTime = wrapTime(inst.primaryTime + step, inst.primaryClip->duration, inst.primaryClip->loop);
    if (inst.secondaryClip && inst.blendWeight > 1e-5) {
        inst.secondaryTime = wrapTime(inst.secondaryTime + step, inst.secondaryClip->duration, inst.secondaryClip->loop);
        if (inst.blendDuration > 1e-5) {
            inst.blendWeight = std::max(0.0, inst.blendWeight - dt / inst.blendDuration);
        } else {
            inst.blendWeight = 0.0;
        }
        if (inst.blendWeight <= 1e-5) {
            inst.secondaryClip = nullptr;
            inst.blendWeight = 0.0;
        }
    }

    sampleAnimationClip(skel, *inst.primaryClip, inst.primaryTime, poseA);
    if (inst.secondaryClip && inst.blendWeight > 1e-5) {
        sampleAnimationClip(skel, *inst.secondaryClip, inst.secondaryTime, poseB);
        const double w = inst.blendWeight * inst.blendWeight * (3.0 - 2.0 * inst.blendWeight);
        blendPoses(poseA, poseB, w, poseA);
    }
    applyProceduralLayer(skel, inst.procedural, poseA);
    computeSkinningPalette(skel, poseA, inst.palette);
}

void skinInstance(const AnimatedInstance& inst, Vertex* dst) {
    if (!inst.mesh || inst.palette.skinMatrices.empty()) return;
    const auto& verts = inst.mesh->vertices;
    const auto& skins = inst.palette.skinMatrices;
    const std::size_t jointLimit = skins.size();
    const Vec origin = inst.worldOrigin;
    const Vec right = inst.worldRight * inst.worldScale;
    const Vec forward = inst.worldForward * inst.worldScale;
    const Vec up = inst.worldUp * inst.worldScale;
    const Vec nr = inst.worldRight, nf = inst.worldForward, nu = inst.worldUp;

    for (std::size_t i = 0; i < verts.size(); ++i) {
        const auto& src = verts[i];
        Vec p{};
        Vec n{};
        for (int b = 0; b < 4; ++b) {
            const double w = double(src.weights[b]);
            if (w <= 1e-6) continue;
            const std::size_t j = std::min<std::size_t>(src.joints[b], jointLimit - 1);
            const auto& mat = skins[j];
            p = p + mat.transformPoint(src.position) * w;
            n = n + mat.transformDirection(src.normal) * w;
        }
        const Vec worldPos = origin + right * p.x + forward * p.y + up * p.z;
        const Vec worldNormal = unit(nr * n.x + nf * n.y + nu * n.z, nu);
        dst[i] = {worldPos, worldNormal, src.color, inst.motionId};
    }
}

}  // namespace

Quat Quat::fromAxisAngle(Vec axis, double radians) {
    const Vec u = unit(axis, {0, 0, 1});
    const double half = radians * 0.5;
    const double s = std::sin(half);
    return {u.x * s, u.y * s, u.z * s, std::cos(half)};
}

Quat Quat::fromEuler(double pitchX, double yawY, double rollZ) {
    const double cx = std::cos(pitchX * 0.5), sx = std::sin(pitchX * 0.5);
    const double cy = std::cos(yawY * 0.5), sy = std::sin(yawY * 0.5);
    const double cz = std::cos(rollZ * 0.5), sz = std::sin(rollZ * 0.5);
    return {
        sx * cy * cz - cx * sy * sz,
        cx * sy * cz + sx * cy * sz,
        cx * cy * sz - sx * sy * cz,
        cx * cy * cz + sx * sy * sz,
    };
}

Quat Quat::normalized() const {
    const double len = std::sqrt(x * x + y * y + z * z + w * w);
    if (len <= 1e-12) return identity();
    const double inv = 1.0 / len;
    return {x * inv, y * inv, z * inv, w * inv};
}

Quat Quat::operator*(const Quat& rhs) const {
    return {
        w * rhs.x + x * rhs.w + y * rhs.z - z * rhs.y,
        w * rhs.y - x * rhs.z + y * rhs.w + z * rhs.x,
        w * rhs.z + x * rhs.y - y * rhs.x + z * rhs.w,
        w * rhs.w - x * rhs.x - y * rhs.y - z * rhs.z,
    };
}

Vec Quat::rotate(Vec v) const {
    const Vec qv{x, y, z};
    const Vec t = cross(qv, v) * 2.0;
    return v + t * w + cross(qv, t);
}

Quat Quat::slerp(const Quat& a, const Quat& b, double t) {
    double cosTheta = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    Quat end = b;
    if (cosTheta < 0.0) {
        cosTheta = -cosTheta;
        end = {-b.x, -b.y, -b.z, -b.w};
    }
    if (cosTheta > 0.9995) {
        return Quat{
            a.x + (end.x - a.x) * t,
            a.y + (end.y - a.y) * t,
            a.z + (end.z - a.z) * t,
            a.w + (end.w - a.w) * t,
        }.normalized();
    }
    const double angle = std::acos(std::clamp(cosTheta, -1.0, 1.0));
    const double invSin = 1.0 / std::sin(angle);
    const double wa = std::sin((1.0 - t) * angle) * invSin;
    const double wb = std::sin(t * angle) * invSin;
    return {
        a.x * wa + end.x * wb,
        a.y * wa + end.y * wb,
        a.z * wa + end.z * wb,
        a.w * wa + end.w * wb,
    };
}

Transform Transform::blend(const Transform& a, const Transform& b, double t) {
    return {
        a.translation + (b.translation - a.translation) * t,
        Quat::slerp(a.rotation, b.rotation, t),
        a.scale + (b.scale - a.scale) * t,
    };
}

Mat4 Mat4::fromTransform(const Transform& t) {
    const Quat q = t.rotation.normalized();
    const double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    Mat4 r{};
    r.m[0][0] = (1.0 - 2.0 * (yy + zz)) * t.scale.x;
    r.m[0][1] = 2.0 * (xy - wz) * t.scale.y;
    r.m[0][2] = 2.0 * (xz + wy) * t.scale.z;
    r.m[0][3] = t.translation.x;

    r.m[1][0] = 2.0 * (xy + wz) * t.scale.x;
    r.m[1][1] = (1.0 - 2.0 * (xx + zz)) * t.scale.y;
    r.m[1][2] = 2.0 * (yz - wx) * t.scale.z;
    r.m[1][3] = t.translation.y;

    r.m[2][0] = 2.0 * (xz - wy) * t.scale.x;
    r.m[2][1] = 2.0 * (yz + wx) * t.scale.y;
    r.m[2][2] = (1.0 - 2.0 * (xx + yy)) * t.scale.z;
    r.m[2][3] = t.translation.z;
    return r;
}

Mat4 Mat4::operator*(const Mat4& rhs) const {
    Mat4 out{};
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            out.m[r][c] = m[r][0] * rhs.m[0][c] + m[r][1] * rhs.m[1][c] +
                          m[r][2] * rhs.m[2][c] + m[r][3] * rhs.m[3][c];
        }
    }
    return out;
}

Mat4 Mat4::inverseAffine() const {
    const double a = m[0][0], b = m[0][1], c = m[0][2];
    const double d = m[1][0], e = m[1][1], f = m[1][2];
    const double g = m[2][0], h = m[2][1], i = m[2][2];
    const double det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
    if (std::abs(det) <= 1e-15) return identity();
    const double inv = 1.0 / det;
    Mat4 r{};
    r.m[0][0] = (e * i - f * h) * inv;
    r.m[0][1] = (c * h - b * i) * inv;
    r.m[0][2] = (b * f - c * e) * inv;
    r.m[1][0] = (f * g - d * i) * inv;
    r.m[1][1] = (a * i - c * g) * inv;
    r.m[1][2] = (c * d - a * f) * inv;
    r.m[2][0] = (d * h - e * g) * inv;
    r.m[2][1] = (b * g - a * h) * inv;
    r.m[2][2] = (a * e - b * d) * inv;
    const Vec t{m[0][3], m[1][3], m[2][3]};
    r.m[0][3] = -(r.m[0][0] * t.x + r.m[0][1] * t.y + r.m[0][2] * t.z);
    r.m[1][3] = -(r.m[1][0] * t.x + r.m[1][1] * t.y + r.m[1][2] * t.z);
    r.m[2][3] = -(r.m[2][0] * t.x + r.m[2][1] * t.y + r.m[2][2] * t.z);
    return r;
}

Vec Mat4::transformPoint(Vec p) const {
    return {
        m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z + m[0][3],
        m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z + m[1][3],
        m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z + m[2][3],
    };
}

Vec Mat4::transformDirection(Vec d) const {
    return {
        m[0][0] * d.x + m[0][1] * d.y + m[0][2] * d.z,
        m[1][0] * d.x + m[1][1] * d.y + m[1][2] * d.z,
        m[2][0] * d.x + m[2][1] * d.y + m[2][2] * d.z,
    };
}

int Skeleton::addJoint(std::string name, int parent, Transform bindLocal) {
    if (parent >= int(joints_.size())) throw std::invalid_argument("Joint parent must precede child");
    const int idx = int(joints_.size());
    joints_.push_back({std::move(name), parent, bindLocal, Mat4::identity()});
    finalized_ = false;
    return idx;
}

void Skeleton::finalize() {
    std::vector<Mat4> bindModels(joints_.size());
    for (std::size_t i = 0; i < joints_.size(); ++i) {
        const Mat4 local = Mat4::fromTransform(joints_[i].bindLocal);
        bindModels[i] = joints_[i].parent >= 0 ? (bindModels[std::size_t(joints_[i].parent)] * local) : local;
        joints_[i].invBindModel = bindModels[i].inverseAffine();
    }
    finalized_ = true;
}

int Skeleton::findJoint(const std::string& name) const {
    for (std::size_t i = 0; i < joints_.size(); ++i) {
        if (joints_[i].name == name) return int(i);
    }
    return -1;
}

void AnimatedInstance::play(const AnimationClip* clip, double crossFadeSeconds, bool restartIfSame) {
    if (!clip) return;
    if (primaryClip == clip && !restartIfSame) return;
    if (primaryClip && crossFadeSeconds > 1e-4) {
        secondaryClip = primaryClip;
        secondaryTime = primaryTime;
        blendWeight = 1.0;
        blendDuration = crossFadeSeconds;
    } else {
        secondaryClip = nullptr;
        blendWeight = 0.0;
        blendDuration = 0.0;
    }
    primaryClip = clip;
    primaryTime = 0.0;
}

void sampleAnimationClip(const Skeleton& skeleton, const AnimationClip& clip, double time, Pose& outPose) {
    const std::size_t count = skeleton.jointCount();
    outPose.local.resize(count);
    for (std::size_t i = 0; i < count; ++i) outPose.local[i] = skeleton.joint(i).bindLocal;
    const double t = wrapTime(time, clip.duration, clip.loop);

    for (const auto& track : clip.tracks) {
        if (track.joint < 0 || std::size_t(track.joint) >= count || track.keys.empty()) continue;
        const auto& keys = track.keys;
        if (keys.size() == 1 || t <= keys.front().time) {
            outPose.local[std::size_t(track.joint)] = keys.front().transform;
            continue;
        }
        if (t >= keys.back().time) {
            outPose.local[std::size_t(track.joint)] = keys.back().transform;
            continue;
        }
        auto it = std::upper_bound(keys.begin(), keys.end(), t,
                                   [](double val, const JointKeyframe& k) { return val < k.time; });
        const auto& b = *it;
        const auto& a = *(it - 1);
        const double span = std::max(1e-9, b.time - a.time);
        const double alpha = std::clamp((t - a.time) / span, 0.0, 1.0);
        outPose.local[std::size_t(track.joint)] = Transform::blend(a.transform, b.transform, alpha);
    }
}

void blendPoses(const Pose& a, const Pose& b, double alpha, Pose& outPose) {
    const std::size_t count = std::min(a.local.size(), b.local.size());
    outPose.local.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        outPose.local[i] = Transform::blend(a.local[i], b.local[i], alpha);
    }
}

Quat quatFromTo(Vec from, Vec to) {
    const double lf = length(from), lt = length(to);
    if (lf < 1e-9 || lt < 1e-9) return Quat::identity();
    const Vec a = from / lf;
    const Vec b = to / lt;
    const double d = std::clamp(dot(a, b), -1.0, 1.0);
    if (d > 0.999999) return Quat::identity();
    if (d < -0.999999) {
        Vec ortho = cross({1, 0, 0}, a);
        if (length(ortho) < 1e-4) ortho = cross({0, 1, 0}, a);
        return Quat::fromAxisAngle(ortho, 3.14159265358979323846);
    }
    const Vec axis = cross(a, b);
    const double s = std::sqrt((1.0 + d) * 2.0);
    return Quat{axis.x / s, axis.y / s, axis.z / s, 0.5 * s}.normalized();
}

void computeModelMatrices(const Skeleton& skeleton, const Pose& pose, std::vector<Mat4>& models) {
    const std::size_t count = skeleton.jointCount();
    models.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        const auto& j = skeleton.joint(i);
        const Mat4 local = Mat4::fromTransform(pose.local[i]);
        models[i] = j.parent >= 0 ? (models[std::size_t(j.parent)] * local) : local;
    }
}

void solveTwoBoneIK(const Skeleton& skeleton, const TwoBoneIKTarget& ik, Pose& pose, std::vector<Mat4>& models) {
    const int n = int(pose.local.size());
    if (!ik.enabled || ik.weight <= 1e-4) return;
    if (ik.upperJoint < 0 || ik.upperJoint >= n || ik.lowerJoint < 0 || ik.lowerJoint >= n ||
        ik.effectorJoint < 0 || ik.effectorJoint >= n) return;

    const double w = std::clamp(ik.weight, 0.0, 1.0);
    const auto uIdx = std::size_t(ik.upperJoint);
    const auto lIdx = std::size_t(ik.lowerJoint);
    const auto eIdx = std::size_t(ik.effectorJoint);

    const Vec p0 = models[uIdx].transformPoint({0, 0, 0});
    const Vec p1 = models[lIdx].transformPoint({0, 0, 0});
    const Vec p2 = models[eIdx].transformPoint({0, 0, 0});

    const double l1 = length(p1 - p0);
    const double l2 = length(p2 - p1);
    if (l1 < 1e-4 || l2 < 1e-4) return;

    const Vec toTarget = ik.targetLocal - p0;
    const double rawDist = length(toTarget);
    if (rawDist < 1e-5) return;
    const Vec dir = toTarget / rawDist;
    const double minDist = std::abs(l1 - l2) + 0.02;
    const double maxDist = (l1 + l2) * 0.992;
    const double dist = std::clamp(rawDist, minDist, maxDist);

    // Construct bend plane from poleDirection orthogonalized against dir.
    Vec poleProj = ik.poleDirection - dir * dot(ik.poleDirection, dir);
    if (length(poleProj) < 1e-5) {
        poleProj = Vec{0, -1, 0} - dir * dot(Vec{0, -1, 0}, dir);
        if (length(poleProj) < 1e-5) poleProj = Vec{1, 0, 0} - dir * dot(Vec{1, 0, 0}, dir);
    }
    const Vec bendDir = unit(poleProj);

    const double cosA = std::clamp((l1 * l1 + dist * dist - l2 * l2) / (2.0 * l1 * dist), -1.0, 1.0);
    const double sinA = std::sqrt(std::max(0.0, 1.0 - cosA * cosA));
    const Vec p1Des = p0 + dir * (l1 * cosA) + bendDir * (l1 * sinA);
    const Vec p2Des = p0 + dir * dist;

    // 1. Rotate upper joint so limb upper segment aligns with (p1Des - p0).
    const int uParent = skeleton.joint(uIdx).parent;
    const Mat4 invUParent = uParent >= 0 ? models[std::size_t(uParent)].inverseAffine() : Mat4::identity();
    const Vec uFrom = invUParent.transformDirection(p1 - p0);
    const Vec uTo = invUParent.transformDirection(p1Des - p0);
    const Quat qUpper = Quat::slerp(Quat::identity(), quatFromTo(uFrom, uTo), w);
    pose.local[uIdx].rotation = (qUpper * pose.local[uIdx].rotation).normalized();

    // Update model matrices for upper -> lower -> effector.
    models[uIdx] = uParent >= 0 ? (models[std::size_t(uParent)] * Mat4::fromTransform(pose.local[uIdx]))
                                : Mat4::fromTransform(pose.local[uIdx]);
    models[lIdx] = models[uIdx] * Mat4::fromTransform(pose.local[lIdx]);
    models[eIdx] = models[lIdx] * Mat4::fromTransform(pose.local[eIdx]);

    // 2. Rotate lower joint so lower segment aligns with (p2Des - p1New).
    const Vec p1New = models[lIdx].transformPoint({0, 0, 0});
    const Vec p2New = models[eIdx].transformPoint({0, 0, 0});
    const Mat4 invLParent = models[uIdx].inverseAffine();
    const Vec lFrom = invLParent.transformDirection(p2New - p1New);
    const Vec lTo = invLParent.transformDirection(p2Des - p1New);
    const Quat qLower = Quat::slerp(Quat::identity(), quatFromTo(lFrom, lTo), w);
    pose.local[lIdx].rotation = (qLower * pose.local[lIdx].rotation).normalized();

    // 3. Optional distal paw pitch (toe-off / landing leveling).
    if (std::abs(ik.distalPitch) > 1e-4) {
        pose.local[eIdx].rotation = (pose.local[eIdx].rotation * Quat::fromEuler(ik.distalPitch * w, 0.0, 0.0)).normalized();
    }
}

void applyProceduralLayer(const Skeleton& skeleton, const ProceduralPoseLayer& layer, Pose& pose) {
    // 1. Suspension vertical bounce, slope/inertia pitch, banking & lateral spine curvature
    if (std::abs(layer.pelvisOffsetZ) > 1e-5 || std::abs(layer.bodyPitch) > 1e-4 || std::abs(layer.turnBank) > 1e-4) {
        rotateJoint(pose, layer.pelvisJoint, layer.bodyPitch, layer.turnBank, 0.0, {0.0, 0.0, layer.pelvisOffsetZ});
    }
    if (std::abs(layer.turnCurvature) > 1e-4) {
        const double c = std::clamp(layer.turnCurvature, -0.55, 0.55);
        rotateJoint(pose, layer.lumbarJoint, 0.0, 0.0, c * 0.20);
        rotateJoint(pose, layer.spineJoint, 0.0, 0.0, c * 0.24);
        rotateJoint(pose, layer.midSpineJoint, 0.0, 0.0, c * 0.24);
        rotateJoint(pose, layer.chestJoint, 0.0, 0.0, c * 0.22);
        rotateJoint(pose, layer.neckJoint, 0.0, 0.0, c * 0.16);
        rotateJoint(pose, layer.neckUpperJoint, 0.0, 0.0, c * 0.14);
        rotateJoint(pose, layer.tailBaseJoint, 0.0, 0.0, -c * 0.30);
        rotateJoint(pose, layer.tailMidJoint, 0.0, 0.0, -c * 0.26);
        rotateJoint(pose, layer.tailMid2Joint, 0.0, 0.0, -c * 0.22);
    }

    // 2. Spring-damper secondary 5-bone tail pendulum & ear bounce
    if (std::abs(layer.tailSwingYaw) > 1e-4 || std::abs(layer.tailSwingPitch) > 1e-4) {
        const double ty = std::clamp(layer.tailSwingYaw, -0.75, 0.75);
        const double tp = std::clamp(layer.tailSwingPitch, -0.65, 0.65);
        rotateJoint(pose, layer.tailBaseJoint, tp * 0.32, 0.0, ty * 0.30);
        rotateJoint(pose, layer.tailMidJoint,  tp * 0.28, 0.0, ty * 0.28);
        rotateJoint(pose, layer.tailMid2Joint, tp * 0.22, 0.0, ty * 0.24);
        rotateJoint(pose, layer.tailTipJoint,  tp * 0.18, 0.0, ty * 0.20);
        rotateJoint(pose, layer.tailTip2Joint, tp * 0.14, 0.0, ty * 0.16);
    }
    if (std::abs(layer.earBounce) > 1e-4) {
        const double eb = std::clamp(layer.earBounce, -0.35, 0.35);
        rotateJoint(pose, layer.earLJoint, eb, -eb * 0.3, 0.0);
        rotateJoint(pose, layer.earRJoint, eb,  eb * 0.3, 0.0);
    }

    // 3. Alert watchful crouch posture (lowered shoulders, raised tense tail, forward ears)
    if (layer.alertCrouch > 1e-4) {
        const double a = std::clamp(layer.alertCrouch, 0.0, 1.0);
        rotateJoint(pose, layer.pelvisJoint, -0.05 * a, 0.0, 0.0, {0.0, 0.0, -0.050 * a});
        rotateJoint(pose, layer.chestJoint, -0.09 * a, 0.0, 0.0);
        rotateJoint(pose, layer.neckJoint, 0.12 * a, 0.0, 0.0);
        rotateJoint(pose, layer.neckUpperJoint, 0.08 * a, 0.0, 0.0);
        rotateJoint(pose, layer.earLJoint, 0.20 * a, 0.0, -0.10 * a);
        rotateJoint(pose, layer.earRJoint, 0.20 * a, 0.0, 0.10 * a);
        rotateJoint(pose, layer.tailBaseJoint, 0.20 * a, 0.0, 0.0);
    }

    // 4. Multi-bone LookAt targeting (distributed across Chest -> Neck -> NeckUpper -> Head)
    if (layer.lookAtWeight > 1e-4) {
        const double w = std::clamp(layer.lookAtWeight, 0.0, 1.0);
        const double yaw = std::clamp(layer.lookAtYaw, -1.35, 1.35) * w;
        const double pitch = std::clamp(layer.lookAtPitch, -0.55, 0.85) * w;
        rotateJoint(pose, layer.chestJoint, pitch * 0.10, 0.0, yaw * 0.14);
        rotateJoint(pose, layer.neckJoint, pitch * 0.26, 0.0, yaw * 0.26);
        rotateJoint(pose, layer.neckUpperJoint, pitch * 0.24, 0.0, yaw * 0.24);
        rotateJoint(pose, layer.headJoint, pitch * 0.40, 0.0, yaw * 0.36);
        // Subtle ear swivel toward target
        rotateJoint(pose, layer.earLJoint, 0.08 * w, 0.0, yaw * 0.12);
        rotateJoint(pose, layer.earRJoint, 0.08 * w, 0.0, yaw * 0.12);
    }

    // 5. Analytical 2-bone Limb IK (after pelvis/spine/suspension transforms so paws stay pinned to ground!)
    bool anyIK = false;
    for (const auto& ik : layer.limbIK) {
        if (ik.enabled && ik.weight > 1e-4) { anyIK = true; break; }
    }
    if (anyIK) {
        std::vector<Mat4> models;
        computeModelMatrices(skeleton, pose, models);
        for (const auto& ik : layer.limbIK) {
            solveTwoBoneIK(skeleton, ik, pose, models);
        }
    }
}

void MotionDatabase::addClip(const Skeleton& skeleton, const AnimationClip& clip, double speed, double yawRate,
                             double alertWeight, int fps) {
    const int count = std::max(2, int(std::round(clip.duration * double(fps))));
    const double dt = clip.duration / double(count);
    const int firstIdx = int(frames_.size());
    const int clipId = clipCount_++;
    constexpr std::array<double, 3> kHorizons{0.15, 0.35, 0.60};
    constexpr double kTau = 6.28318530717958647692;

    for (int i = 0; i < count; ++i) {
        MotionDatabaseFrame f;
        f.clipIndex = clipId;
        f.time = double(i) * dt;
        f.dt = dt;
        f.nextFrame = (i + 1 < count) ? (firstIdx + i + 1) : (clip.loop ? firstIdx : (firstIdx + count - 1));
        sampleAnimationClip(skeleton, clip, f.time, f.pose);

        const double phase = (clip.duration > 1e-6) ? (f.time / clip.duration) : 0.0;
        f.feature.speed = speed;
        f.feature.yawRate = yawRate;
        f.feature.alertWeight = alertWeight;
        f.feature.gaitPhaseSin = std::sin(phase * kTau);
        f.feature.gaitPhaseCos = std::cos(phase * kTau);
        for (std::size_t h = 0; h < 3; ++h) {
            const double t = kHorizons[h];
            const double dyaw = yawRate * t;
            f.feature.futureYaw[h] = dyaw;
            if (std::abs(yawRate) > 1e-4) {
                const double r = speed / yawRate;
                f.feature.futurePos[h] = {r * (1.0 - std::cos(dyaw)), r * std::sin(dyaw), 0.0};
            } else {
                f.feature.futurePos[h] = {0.0, speed * t, 0.0};
            }
        }
        frames_.push_back(std::move(f));
    }
}

int MotionDatabase::queryBestFrame(const MotionFeature& desired, int currentFrame, double stayBias) const {
    if (frames_.empty()) return -1;
    int bestIdx = 0;
    double bestCost = 1e30;
    const int curClip = (currentFrame >= 0 && std::size_t(currentFrame) < frames_.size())
        ? frames_[std::size_t(currentFrame)].clipIndex : -1;

    for (std::size_t i = 0; i < frames_.size(); ++i) {
        const auto& feat = frames_[i].feature;
        const double dSpeed = desired.speed - feat.speed;
        const double dYaw = desired.yawRate - feat.yawRate;
        const double dAlert = desired.alertWeight - feat.alertWeight;
        double cost = dSpeed * dSpeed * 1.4 + dYaw * dYaw * 1.8 + dAlert * dAlert * 6.0;

        // Trajectory matching at +0.15s, +0.35s, +0.60s
        constexpr std::array<double, 3> kW{1.6, 1.1, 0.7};
        for (std::size_t h = 0; h < 3; ++h) {
            const Vec dp = desired.futurePos[h] - feat.futurePos[h];
            const double dy = desired.futureYaw[h] - feat.futureYaw[h];
            cost += (dp.x * dp.x + dp.y * dp.y) * kW[h] + dy * dy * (0.9 * kW[h]);
        }

        // Preserve gait phase continuity when moving so feet never suddenly swap mid-stride
        if (desired.speed > 0.35 && feat.speed > 0.35) {
            const double ds = desired.gaitPhaseSin - feat.gaitPhaseSin;
            const double dc = desired.gaitPhaseCos - feat.gaitPhaseCos;
            cost += (ds * ds + dc * dc) * 2.2;
        }

        // Slight hysteresis favoring staying on the current clip/frame unless another clip is clearly better
        if (int(i) == currentFrame) cost -= stayBias * 2.0;
        else if (curClip >= 0 && frames_[i].clipIndex == curClip) cost -= stayBias * 0.5;

        if (cost < bestCost) {
            bestCost = cost;
            bestIdx = int(i);
        }
    }
    return bestIdx;
}

void computeSkinningPalette(const Skeleton& skeleton, const Pose& pose, SkinningPalette& outPalette) {
    const std::size_t count = skeleton.jointCount();
    outPalette.modelMatrices.resize(count);
    outPalette.skinMatrices.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        const auto& joint = skeleton.joint(i);
        const Mat4 local = Mat4::fromTransform(pose.local[i]);
        outPalette.modelMatrices[i] = joint.parent >= 0
            ? (outPalette.modelMatrices[std::size_t(joint.parent)] * local)
            : local;
        outPalette.skinMatrices[i] = outPalette.modelMatrices[i] * joint.invBindModel;
    }
}

AnimationSystem::AnimationSystem(int maxThreads) : maxThreads_(maxThreads) {
    if (maxThreads_ <= 0) {
        const unsigned hw = std::thread::hardware_concurrency();
        maxThreads_ = std::max(1, std::min<int>(hw ? int(hw) : 4, 8));
    }
}

AnimationStats AnimationSystem::updatePalettes(std::vector<AnimatedInstance>& instances, double dt) const {
#if VOXEL_PROFILING
    const auto start = Clock::now();
#endif
    AnimationStats stats{};
    stats.activeInstances = instances.size();
    stats.workerThreads = maxThreads_;
    if (instances.empty()) return stats;

    for (const auto& inst : instances) {
        if (inst.skeleton) stats.totalJoints += inst.skeleton->jointCount();
    }

    tbb::task_arena arena(maxThreads_);
    arena.execute([&] {
        tbb::parallel_for(tbb::blocked_range<std::size_t>(0, instances.size(), 1), [&](const auto& range) {
            Pose poseA, poseB, poseC;
            for (std::size_t i = range.begin(); i != range.end(); ++i) {
                advanceInstance(instances[i], dt, poseA, poseB, poseC);
            }
        });
    });

#if VOXEL_PROFILING
    stats.updateMs = milliseconds(start);
#endif
    return stats;
}

AnimationStats AnimationSystem::update(std::vector<AnimatedInstance>& instances, double dt,
                                       std::vector<Vertex>& outVertices) const {
#if VOXEL_PROFILING
    const auto start = Clock::now();
#endif
    AnimationStats stats{};
    stats.activeInstances = instances.size();
    stats.workerThreads = maxThreads_;
    if (instances.empty()) return stats;

    std::vector<std::size_t> offsets(instances.size());
    std::size_t baseOffset = outVertices.size();
    std::size_t addedVerts = 0;
    for (std::size_t i = 0; i < instances.size(); ++i) {
        offsets[i] = baseOffset + addedVerts;
        if (instances[i].skeleton) stats.totalJoints += instances[i].skeleton->jointCount();
        if (instances[i].mesh) addedVerts += instances[i].mesh->vertices.size();
    }
    stats.totalVertices = addedVerts;
    outVertices.resize(baseOffset + addedVerts);

    tbb::task_arena arena(maxThreads_);
    arena.execute([&] {
        tbb::parallel_for(tbb::blocked_range<std::size_t>(0, instances.size(), 1), [&](const auto& range) {
            Pose poseA, poseB, poseC;
            for (std::size_t i = range.begin(); i != range.end(); ++i) {
                advanceInstance(instances[i], dt, poseA, poseB, poseC);
                if (instances[i].mesh && !instances[i].mesh->vertices.empty()) {
                    skinInstance(instances[i], outVertices.data() + offsets[i]);
                }
            }
        });
    });

#if VOXEL_PROFILING
    stats.updateMs = milliseconds(start);
#endif
    return stats;
}

}  // namespace voxel
