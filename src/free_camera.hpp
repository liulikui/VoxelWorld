#pragma once

#include "terrain.hpp"

#include <algorithm>
#include <cmath>

namespace voxel {

// Independent double-precision flight camera. In classic mode the entry view
// defines its frame so switching from an orbital or surface camera never
// changes the initial view. In planet-surface mode the local radial normal
// unit(position) stays up so the horizon remains level, yaw rotates around
// local up, WASD glides along the curved planet surface and Q/E moves radially.
class FreeCamera {
public:
    bool surfaceMode() const { return surfaceMode_; }

    void setSurfaceMode(bool enabled) {
        if (surfaceMode_ == enabled) return;
        const Vec currentForward = forward();
        const Vec currentUp = up();
        surfaceMode_ = enabled;
        if (surfaceMode_) alignSurfaceFrame(currentForward, currentUp);
        else anchorClassicFrame(currentForward, currentUp);
    }

    void reset(Vec eye, Vec forward, Vec up) {
        position_ = eye;
        if (surfaceMode_) alignSurfaceFrame(forward, up);
        else anchorClassicFrame(forward, up);
    }

    Vec position() const { return position_; }

    // Position correction must not rebuild the classic flight frame or change
    // yaw/pitch. In surface mode, parallel-transport heading to the new radial.
    void setPosition(Vec position) {
        if (!surfaceMode_) {
            position_ = position;
            return;
        }
        const Vec oldUp = surfaceUp_;
        position_ = position;
        if (length(position_) > 1e-6) {
            const Vec nextUp = unit(position_);
            heading_ = transportTangent(heading_, oldUp, nextUp);
            surfaceUp_ = nextUp;
        }
    }

    Vec right() const {
        if (surfaceMode_) return unit(cross(heading_, surfaceUp_));
        return initialRight_ * std::cos(yaw_) - initialForward_ * std::sin(yaw_);
    }

    Vec forward() const {
        if (surfaceMode_) {
            return heading_ * std::cos(pitch_) + surfaceUp_ * std::sin(pitch_);
        }
        return (initialForward_ * std::cos(yaw_) + initialRight_ * std::sin(yaw_)) * std::cos(pitch_)
             + initialUp_ * std::sin(pitch_);
    }

    Vec up() const { return unit(cross(right(), forward())); }

    void look(double rightRadians, double upRadians) {
        constexpr double pi = 3.14159265358979323846;
        constexpr double maxPitch = pi * 89.0 / 180.0;
        if (surfaceMode_) {
            const Vec r = right();
            const Vec rotated = heading_ * std::cos(rightRadians) + r * std::sin(rightRadians);
            heading_ = unit(rotated - surfaceUp_ * dot(rotated, surfaceUp_), r);
            pitch_ = std::clamp(pitch_ + upRadians, -maxPitch, maxPitch);
            return;
        }
        yaw_ = std::remainder(yaw_ + rightRadians, 2 * pi);
        pitch_ = std::clamp(pitch_ + upRadians, -maxPitch, maxPitch);
    }

    void move(double ahead, double sideways, double vertical, double seconds, double speed) {
        if (seconds <= 0 || speed <= 0) return;
        if (!surfaceMode_) {
            Vec direction = forward() * ahead + right() * sideways + up() * vertical;
            const double magnitude = length(direction);
            if (magnitude > 1) direction = direction / magnitude;
            position_ = position_ + direction * (seconds * speed);
            return;
        }
        const Vec rAxis = right();
        const Vec horizontal = heading_ * ahead + rAxis * sideways;
        const double horizontalMagnitude = length(horizontal);
        const double totalMagnitude = std::hypot(horizontalMagnitude, vertical);
        if (totalMagnitude <= 0) return;
        const double scale = totalMagnitude > 1.0 ? 1.0 / totalMagnitude : 1.0;
        const double horizontalDistance = horizontalMagnitude * scale * seconds * speed;
        const double verticalDistance = vertical * scale * seconds * speed;
        const double radius = length(position_);
        if (radius > 1e-6) {
            const Vec oldUp = surfaceUp_;
            const double nextRadius = std::max(1.0, radius + verticalDistance);
            if (horizontalDistance > 0) {
                const Vec moveDir = horizontal / horizontalMagnitude;
                const double angle = horizontalDistance / radius;
                const double c = std::cos(angle), s = std::sin(angle);
                const Vec nextUp = unit(oldUp * c + moveDir * s);
                const Vec nextMoveDir = unit(moveDir * c - oldUp * s);
                const double along = dot(heading_, moveDir);
                const Vec perp = heading_ - moveDir * along;
                const Vec transported = perp + nextMoveDir * along;
                heading_ = unit(transported - nextUp * dot(transported, nextUp), nextMoveDir);
                surfaceUp_ = nextUp;
                position_ = nextUp * nextRadius;
            } else {
                position_ = oldUp * nextRadius;
            }
        } else {
            const Vec direction = (horizontal + surfaceUp_ * vertical) * scale;
            position_ = position_ + direction * (seconds * speed);
            if (length(position_) > 1e-6) {
                const Vec nextUp = unit(position_);
                heading_ = transportTangent(heading_, surfaceUp_, nextUp);
                surfaceUp_ = nextUp;
            }
        }
    }

private:
    static Vec tangentFallback(Vec normal) {
        const Vec reference = std::abs(normal.z) < 0.9 ? Vec{0, 0, 1} : Vec{0, 1, 0};
        return unit(cross(reference, normal));
    }

    static Vec transportTangent(Vec tangent, Vec oldUp, Vec newUp) {
        const double cosine = dot(oldUp, newUp);
        if (1.0 - cosine < 1e-15) {
            return unit(tangent - newUp * dot(tangent, newUp), tangentFallback(newUp));
        }
        if (1.0 + cosine > 1e-12) {
            const Vec rotated = tangent - (oldUp + newUp) * (dot(tangent, newUp) / (1.0 + cosine));
            return unit(rotated - newUp * dot(rotated, newUp), tangentFallback(newUp));
        }
        return unit(tangent - newUp * dot(tangent, newUp), tangentFallback(newUp));
    }

    void anchorClassicFrame(Vec forwardDir, Vec upDir) {
        initialForward_ = unit(forwardDir, {0, 0, -1});
        initialRight_ = unit(cross(initialForward_, upDir), tangentFallback(initialForward_));
        initialUp_ = unit(cross(initialRight_, initialForward_));
        yaw_ = pitch_ = 0;
    }

    void alignSurfaceFrame(Vec forwardDir, Vec upDir) {
        constexpr double pi = 3.14159265358979323846;
        constexpr double maxPitch = pi * 89.0 / 180.0;
        const Vec f = unit(forwardDir, {0, 0, -1});
        surfaceUp_ = length(position_) > 1e-6 ? unit(position_) : unit(upDir, {0, 1, 0});
        const double sinPitch = std::clamp(dot(f, surfaceUp_), -1.0, 1.0);
        pitch_ = std::clamp(std::asin(sinPitch), -maxPitch, maxPitch);
        const Vec projectedForward = f - surfaceUp_ * dot(f, surfaceUp_);
        if (length(projectedForward) > 1e-6) {
            heading_ = unit(projectedForward);
        } else {
            const Vec upRef = sinPitch >= 0 ? upDir * -1.0 : upDir;
            const Vec projectedUp = upRef - surfaceUp_ * dot(upRef, surfaceUp_);
            heading_ = unit(projectedUp, tangentFallback(surfaceUp_));
        }
        yaw_ = 0;
    }

    bool surfaceMode_{false};
    Vec position_{}, initialForward_{0, 0, -1}, initialRight_{1, 0, 0}, initialUp_{0, 1, 0};
    Vec surfaceUp_{0, 1, 0}, heading_{0, 0, -1};
    double yaw_{}, pitch_{};
};

} // namespace voxel
