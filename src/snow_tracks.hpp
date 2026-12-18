#pragma once

#include "terrain.hpp"

#include <deque>

namespace voxel {

// The resting terrain and its collision field stay fixed. A shallow snow
// height field is reconstructed from recent contacts in a local tangent plane.
class SnowTracks {
public:
    static constexpr double recoverySeconds = 100;
    static constexpr double areaRadius = snowBasinRadius;
    static constexpr double compressionRadius = 2400;

    struct Stamp {
        Vec position, forward;
        double halfWidth, halfLength, depth, time, loadedUntil;
        std::uint64_t id;
        double bank{};
        bool swept{};
    };

    struct Paw {
        Vec lastStamp{}, ground{}, previousGround{};
        double clearance{}, sink{}, depth{}, plantedAt{};
        std::uint64_t stampId{};
        bool observed{}, planted{};
    };

    struct Invoker {
        Vec ground{}, lastStamp{}, direction{};
        double sink{}, settledAt{}, powderTravel{}, lastPowder{}, speed{}, turn{}, pitch{};
        std::uint64_t stampId{};
    };

    struct Lift {
        Vec position, up, forward;
        double scale, strength, time, side{};
        std::uint32_t seed;
    };

    void reset(Vec center = {}) {
        center_ = center;
        time_=0;
        nextStamp_=0;
        nextLift_=0;
        stamps_.clear();
        lifts_.clear();
    }

    bool contains(Vec position) const {
        const Vec offset=position-center_;
        return dot(center_,center_)>0 && dot(offset,offset)<areaRadius*areaRadius;
    }

    bool canCompress(const Planet& planet, Vec position) const {
        const Vec offset=position-center_;
        if (dot(center_,center_)==0 || dot(offset,offset)>compressionRadius*compressionRadius) return false;
        const double elevation=length(position)-planetRadius;
        const auto climate=planet.climate(unit(position),elevation);
        return elevation > length(center_)-planetRadius-75 &&
               elevation > climate.snowline-70 && climate.temperature<4;
    }

    bool overlapsCompression(Box box) const {
        const Vec offset=box.clamp(center_)-center_;
        return dot(center_,center_)>0 && dot(offset,offset)<=compressionRadius*compressionRadius;
    }

    std::uint64_t stamp(Vec position, Vec forward, double width, double length, double depth,
                        double preload = 0, bool swept = false, double bank = 0) {
        if (stamps_.size() == 4096) stamps_.pop_front();
        stamps_.push_back({position,forward,width,length,depth,time_-preload,time_,++nextStamp_,bank,swept});
        return nextStamp_;
    }

    static double loadedFraction(double seconds) {
        const double t=std::clamp(seconds/.115,0.0,1.0);
        return .24+.76*t*t*(3-2*t);
    }

    // The support height comes from the undeformed terrain. Keep the motion
    // controller there and return the extra downward displacement for skinning.
    void stepPaw(Paw& paw,Vec ground,Vec up,Vec forward,double clearance,double scale,double dt) {
        if (paw.observed && length(ground-paw.previousGround)>1.15*scale) paw={};
        const double distance=length(ground-paw.ground);
        const double rise=paw.observed && dt>0 ? (clearance-paw.clearance)/dt : 0;
        if (paw.planted && (clearance>.105*scale || distance>.26*scale)) {
            if (clearance>.105*scale && rise>.27 && time_-paw.plantedAt>.035 &&
                length(paw.ground-paw.lastStamp)<.44*scale) {
                emitPowder(paw.ground,up,forward,scale,std::clamp(.45+rise*.23,.5,1.0));
            }
            paw.planted=false;
        }
        const double landingHeight=.063*scale;
        if (!paw.planted && clearance<=landingHeight && clearance>-.23*scale) {
            paw.planted=true;
            paw.plantedAt=time_;
            paw.ground=ground;
            paw.depth=std::min(.235,scale*(.147+.036*std::clamp(-rise/.8,0.0,1.0)));
            const auto* previous=findStamp(paw.stampId);
            if (!previous || time_-previous->loadedUntil>=recoverySeconds || length(ground-paw.lastStamp)>.12*scale) {
                paw.stampId=stamp(ground,forward,.115*scale,.155*scale,paw.depth);
                paw.lastStamp=ground;
            }
        }
        if (paw.planted) {
            auto* footprint=findStamp(paw.stampId);
            if (!footprint) {
                paw.stampId=stamp(paw.ground,forward,.115*scale,.155*scale,paw.depth);
                paw.lastStamp=paw.ground;
                footprint=&stamps_.back();
            }
            footprint->loadedUntil=time_;
            paw.depth=footprint->depth;
            paw.sink=std::max(0.0,clearance+paw.depth*loadedFraction(time_-paw.plantedAt));
        } else {
            paw.sink*=std::exp(-dt*23);
        }
        paw.clearance=clearance;
        paw.previousGround=ground;
        paw.observed=true;
    }

    void stepInvoker(Invoker& contact,Vec ground,Vec heading,double dt) {
        constexpr double depth=.188, halfWidth=.38, halfLength=.28, spacing=.17;
        const Vec up=unit(ground);
        const Vec motion=ground-contact.ground;
        const double moved=length(motion);
        if (!contact.stampId || moved>2.5) {
            contact={};
            contact.ground=contact.lastStamp=ground;
            contact.direction=heading;
            contact.stampId=stamp(ground,heading,halfWidth,halfLength,depth,0,true);
            contact.settledAt=contact.lastPowder=time_;
        } else {
            const double speed=dt>0 ? moved/dt : 0;
            const Vec tangent=unit(motion-up*dot(up,motion),contact.direction);
            const double blend=1-std::exp(-dt*11);
            const double turn= speed>.48 ? dot(cross(contact.direction,tangent),up) : 0;
            const double acceleration=dt>0 ? (speed-contact.speed)/dt : 0;
            contact.speed+=(speed-contact.speed)*blend;
            contact.turn+=(std::clamp(turn*2.4,-1.0,1.0)-contact.turn)*blend;
            contact.pitch+=(std::clamp(acceleration*.085,-1.0,1.0)-contact.pitch)*blend;
            if (speed>.24) contact.direction=unit(contact.direction*(1-blend)+tangent*blend,tangent);

            const Vec offset=ground-contact.lastStamp;
            const double distance=length(offset);
            if (distance>=spacing) {
                const Vec direction=offset/distance;
                for (int step=0; step<int(distance/spacing); ++step) {
                    contact.lastStamp=contact.lastStamp+direction*spacing;
                    const double bank=std::clamp(contact.turn,-1.0,1.0);
                    contact.stampId=stamp(contact.lastStamp,tangent,halfWidth,halfLength,depth,.115,true,bank);
                }
            }
            contact.ground=ground;
            contact.powderTravel+=moved;
            const bool shove=time_-contact.lastPowder>.22 && speed>.72 &&
                             (std::abs(turn)>.09 || (contact.speed<1.35 && acceleration>4.0));
            if (time_-contact.lastPowder>=.12 && speed>.48 && (contact.powderTravel>=.48 || shove)) {
                const Vec across=unit(cross(tangent,up));
                const double side=shove && std::abs(turn)>.09 ? std::copysign(1.0,turn) :
                                  (nextLift_%2==0 ? -1.0 : 1.0);
                const double strength=std::clamp(.43+speed*.07+(shove?.24:0),.50,.95);
                emitPowder(ground+tangent*.12+across*(side*halfWidth*.72),up,tangent,1.03,strength,side);
                contact.lastPowder=time_;
                contact.powderTravel=0;
            }
        }
        if (auto* footprint=findStamp(contact.stampId)) footprint->loadedUntil=time_;
        else {
            contact.stampId=stamp(ground,contact.direction,halfWidth,halfLength,depth,.115,true,contact.turn);
            contact.lastStamp=ground;
        }
        contact.sink=depth*loadedFraction(time_-contact.settledAt);
    }

    void expire(double time) {
        time_=time;
        while (!stamps_.empty() && time_-stamps_.front().loadedUntil>=recoverySeconds) {
            stamps_.pop_front();
        }
        while (!lifts_.empty() && time_-lifts_.front().time>=.72) lifts_.pop_front();
    }

    Vec center() const { return center_; }
    double time() const { return time_; }
    const std::deque<Stamp>& stamps() const { return stamps_; }
    const std::deque<Lift>& lifts() const { return lifts_; }

private:
    void emitPowder(Vec point,Vec up,Vec forward,double scale,double strength,double side = 0) {
        if (lifts_.size()==32) lifts_.pop_front();
        lifts_.push_back({point+up*.026,up,forward,scale,strength,time_,side,++nextLift_});
    }

    Stamp* findStamp(std::uint64_t id) {
        if (stamps_.empty() || id<stamps_.front().id || id>stamps_.back().id) return nullptr;
        return &stamps_[std::size_t(id-stamps_.front().id)];
    }

    Vec center_{};
    double time_{};
    std::uint64_t nextStamp_{};
    std::uint32_t nextLift_{};
    std::deque<Stamp> stamps_;
    std::deque<Lift> lifts_;
};

} // namespace voxel
