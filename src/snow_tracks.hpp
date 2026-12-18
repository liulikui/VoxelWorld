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
        double bank{}, powder{.5};
        bool swept{};
    };

    struct Paw {
        Vec lastStamp{}, ground{}, previousGround{};
        double clearance{}, lowestClearance{}, sink{}, depth{}, plantedAt{}, releaseUntil{}, powder{};
        std::uint64_t stampId{};
        bool observed{}, planted{};
    };

    struct Invoker {
        Vec ground{}, lastStamp{}, direction{};
        double sink{}, depth{}, settledAt{}, powderTravel{}, lastPowder{}, speed{}, turn{}, pitch{};
        std::uint64_t stampId{};
    };

    struct Lift {
        Vec position, up, forward;
        double scale, strength, time, side{}, powder{}, momentum{};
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

    SnowpackSample contactSnowpack(const Planet& planet, Vec position) const {
        const Vec offset=position-center_;
        if (dot(center_,center_)==0 || dot(offset,offset)>compressionRadius*compressionRadius) return {};
        const auto pack=planet.snowpack(unit(position),length(position)-planetRadius);
        return pack.thickness>=.055 ? pack : SnowpackSample{};
    }

    bool overlapsCompression(Box box) const {
        const Vec offset=box.clamp(center_)-center_;
        return dot(center_,center_)>0 && dot(offset,offset)<=compressionRadius*compressionRadius;
    }

    std::uint64_t stamp(Vec position, Vec forward, double width, double length, double depth,
                        double preload = 0, bool swept = false, double bank = 0, double powder = .5) {
        if (stamps_.size() == 4096) stamps_.pop_front();
        stamps_.push_back({position,forward,width,length,depth,time_-preload,time_,++nextStamp_,bank,powder,swept});
        return nextStamp_;
    }

    static double loadedFraction(double seconds,double depth) {
        const double t=std::clamp(seconds/(.065+.37*depth),0.0,1.0);
        return .20+.80*t*t*(3-2*t);
    }
    static double slopeSupport(double grade) {
        const double t=std::clamp((grade-.68)/.20,0.0,1.0);
        return t*t*(3-2*t);
    }

    // The support height comes from the undeformed terrain. Keep the motion
    // controller there and return the extra downward displacement for skinning.
    void stepPaw(Paw& paw,Vec ground,Vec up,Vec forward,double clearance,double scale,SnowpackSample pack,double dt) {
        if (pack.thickness<=0) { paw={}; return; }
        if (paw.observed && length(ground-paw.previousGround)>1.15*scale) paw={};
        const double distance=length(ground-paw.ground);
        const double rise=paw.observed && dt>0 ? (clearance-paw.clearance)/dt : 0;
        if (paw.planted) paw.lowestClearance=std::min(paw.lowestClearance,clearance);
        if (paw.planted && (clearance>.083*scale || distance>.26*scale)) {
            if (time_-paw.plantedAt>.028) paw.releaseUntil=time_+.12;
            paw.planted=false;
        }
        // The projected sole can leave its footprint before its upward swing.
        // Keep the released contact briefly so powder follows that swing.
        if (!paw.planted && paw.releaseUntil>time_ && distance<.70*scale && rise>.11*scale &&
            clearance>std::max(.043*scale,paw.lowestClearance+.025*scale)) {
            emitPowder(paw.ground+up*(.21*paw.depth),up,forward,scale,
                       std::clamp(.40+rise*.22,.35,1.0),0,paw.powder,rise);
            paw.releaseUntil=0;
        }
        const double landingHeight=.063*scale;
        if (!paw.planted && clearance<=landingHeight && clearance>-.23*scale && rise<=.10*scale) {
            paw.planted=true;
            paw.plantedAt=time_;
            paw.lowestClearance=clearance;
            paw.releaseUntil=0;
            paw.ground=ground;
            paw.powder=pack.powder;
            const double weight=scale*(.138+.085*pack.powder+.036*std::clamp(-rise/.8,0.0,1.0));
            paw.depth=std::min(weight,pack.thickness*(.40+.23*pack.powder));
            const auto* previous=findStamp(paw.stampId);
            if (!previous || time_-previous->loadedUntil>=recoverySeconds || length(ground-paw.lastStamp)>.12*scale) {
                paw.stampId=stamp(ground,forward,.115*scale,.155*scale,paw.depth,0,false,0,paw.powder);
                paw.lastStamp=ground;
            }
        }
        if (paw.planted) {
            auto* footprint=findStamp(paw.stampId);
            if (!footprint) {
                paw.stampId=stamp(paw.ground,forward,.115*scale,.155*scale,paw.depth,0,false,0,paw.powder);
                paw.lastStamp=paw.ground;
                footprint=&stamps_.back();
            }
            footprint->loadedUntil=time_;
            paw.depth=footprint->depth;
            paw.sink=std::max(0.0,clearance+paw.depth*loadedFraction(time_-paw.plantedAt,paw.depth));
        } else {
            paw.sink*=std::exp(-dt*23);
        }
        paw.clearance=clearance;
        paw.previousGround=ground;
        paw.observed=true;
    }

    void stepInvoker(Invoker& contact,Vec ground,Vec heading,SnowpackSample pack,double dt,double slope=1) {
        if (pack.thickness<=0 || slope<=.015) { contact={}; return; }
        constexpr double spacing=.17;
        const double targetDepth=std::min(.59,pack.thickness*(.32+.36*pack.powder));
        const double halfWidth=.365+.15*targetDepth, halfLength=.27+.13*targetDepth;
        const Vec up=unit(ground);
        const Vec motion=ground-contact.ground;
        const double moved=length(motion);
        if (!contact.stampId || moved>2.5) {
            contact={};
            contact.ground=contact.lastStamp=ground;
            contact.direction=heading;
            contact.depth=targetDepth;
            contact.stampId=stamp(ground,heading,halfWidth,halfLength,contact.depth,0,true,0,pack.powder);
            contact.settledAt=contact.lastPowder=time_;
        } else {
            const double speed=dt>0 ? moved/dt : 0;
            const Vec tangent=unit(motion-up*dot(up,motion),contact.direction);
            const double blend=1-std::exp(-dt*11);
            const double turn= speed>.48 ? dot(cross(contact.direction,tangent),up) : 0;
            const double acceleration=dt>0 ? (speed-contact.speed)/dt : 0;
            contact.speed+=(speed-contact.speed)*blend;
            contact.depth=std::min(pack.thickness*.76,contact.depth+(targetDepth-contact.depth)*blend);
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
                    contact.stampId=stamp(contact.lastStamp,tangent,halfWidth,halfLength,contact.depth,.30,true,bank,pack.powder);
                }
            }
            contact.ground=ground;
            contact.powderTravel+=moved;
            const bool shove=time_-contact.lastPowder>.22 && speed>.72 &&
                             (std::abs(turn)>.09 || (contact.speed<1.35 && acceleration>4.0));
            if (slope>.18 && time_-contact.lastPowder>=.12 && speed>.48 && (contact.powderTravel>=.48 || shove)) {
                const Vec across=unit(cross(tangent,up));
                const double side=shove && std::abs(turn)>.09 ? std::copysign(1.0,turn) :
                                  (nextLift_%2==0 ? -1.0 : 1.0);
                const double strength=std::clamp(.31+contact.depth*.57+speed*.09+(shove?.22:0),.40,1.0);
                const Vec crest=ground+tangent*.19+across*(side*halfWidth*.80)+up*(.018+.30*contact.depth);
                emitPowder(crest,up,tangent,
                           .67+contact.depth*1.22,strength,side,pack.powder,speed);
                contact.lastPowder=time_;
                contact.powderTravel=0;
            }
        }
        if (auto* footprint=findStamp(contact.stampId)) footprint->loadedUntil=time_;
        else {
            contact.stampId=stamp(ground,contact.direction,halfWidth,halfLength,contact.depth,.30,true,contact.turn,pack.powder);
            contact.lastStamp=ground;
        }
        contact.sink=slope*contact.depth*loadedFraction(time_-contact.settledAt,contact.depth);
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
    void emitPowder(Vec point,Vec up,Vec forward,double scale,double strength,double side,double powder,double momentum) {
        if (lifts_.size()==32) lifts_.pop_front();
        lifts_.push_back({point+up*.026,up,forward,scale,strength,time_,side,powder,std::clamp(momentum,0.0,8.0),++nextLift_});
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
