#pragma once
#include "track.hpp"
#include "vehicle.hpp"
#include "suspension.hpp"
namespace walriderz {
struct SteerReentry {
    static constexpr int rampTicks=18; // 150 ms at 120 Hz.
    int initial{}, ticks{};
    bool onGravel{}, countered{}, returning{};
    double origin{};
    static double yawGain(double alignedYawRad){
        constexpr double rad=3.14159265358979323846/180.;
        return 1.-.65*std::clamp((alignedYawRad-12.*rad)/(33.*rad),0.,1.);
    }
    double step(double input,double wheelAngle,double requestedAngle,bool braking,bool gravel,double yawRate=0.,bool scaleByYaw=false){
        if(!braking){*this={};return requestedAngle;}
        onGravel=onGravel||gravel;
        if(!onGravel)return requestedAngle;
        const int sign=input>.05?1:input<-.05?-1:0;
        if(!initial&&sign)initial=sign;
        if(!returning&&initial&&sign==-initial&&wheelAngle*initial<0.)countered=true;
        if(!returning&&countered&&sign==initial){returning=true;ticks=0;origin=wheelAngle;}
        if(returning){
            if(sign!=initial){returning=false;countered=false;return requestedAngle;}
            if(ticks<rampTicks){
                const double t=++ticks/double(rampTicks);
                // Start at the measured angle; a linear path can saturate the slew limit.
                const double gain=scaleByYaw?yawGain(sign*yawRate):1.;
                // Release attenuation by the end of the ramp, without a target jump.
                const double endBlend=t*t*t*t;
                const double goal=requestedAngle*(gain+(1.-gain)*endBlend);
                return origin+(goal-origin)*t*t*(3.-2.*t);
            }
            returning=false;countered=false;
        }
        return requestedAngle;
    }
};
struct Session {
    Car car;
    Suspension suspension;
    bool suspensionEnabled{},wheelGripEnabled{},gravelSteerLimit{},wheelBrakeModulation{},frontBrakeRelief{},saturationBrakeRelief{};
    TireContacts tireContacts{};
    bool normalizeTireLoad{},projectSlopeGravity{},longitudinalGravity{};
    static void normalizeLoads(TireContacts& contacts){
        double sum=0.;
        for(const auto& t:contacts)sum+=std::max(0.,t.load);
        // An airborne vehicle must not gain artificial traction.
        if(sum<=1e-9)return;
        const double scale=Car::mass*9.81/sum;
        for(auto& t:contacts)t.load=std::max(0.,t.load)*scale;
    }
    SteerReentry reentry;
    bool gradualReentry{},yawScaledReentry{};
    double elapsed{},lastGrip{1.},finishTime{};
    bool done{};
    Session(){reset();}
    void reset(){car={};reentry={};car.gravelSteerLimit=gravelSteerLimit;car.wheelBrakeModulation=wheelBrakeModulation;car.frontBrakeRelief=frontBrakeRelief;car.saturationBrakeRelief=saturationBrakeRelief; elapsed=finishTime=0; lastGrip=1; done=false;tireContacts={};if(suspensionEnabled||wheelGripEnabled)suspension.reset(Suspension::sample(car));}
    void step(Input i){
        if(done)return;
        const double previous=car.x;
        lastGrip=(grip(car.x+Car::lf*std::cos(car.yaw),car.y+Car::lf*std::sin(car.yaw)) + grip(car.x-Car::lr*std::cos(car.yaw),car.y-Car::lr*std::sin(car.yaw)))*.5;
        const double u=car.u,v=car.v;
        const double grade=longitudinalGravity
            ?(elevation(car.x+.05,car.y-center(car.x))-elevation(car.x-.05,car.y-center(car.x)))/.1:0.;
        if(wheelGripEnabled){
            if(!suspension.ready)suspension.reset(Suspension::sample(car));
            // Use the last completed suspension tick; update loads after integrating forces.
            tireContacts=suspension.contacts(car);
            if(normalizeTireLoad)normalizeLoads(tireContacts);
            lastGrip=0.;for(const auto& t:tireContacts)lastGrip+=t.mu*.25;
            const auto wheelTarget=gradualReentry
                ?std::optional<double>{reentry.step(i.steer,car.steering,car.steeringTarget(i.steer),i.brake>0.,lastGrip<1.,car.r,yawScaledReentry)}
                :std::nullopt;
            car.step(i,lastGrip,&tireContacts,wheelTarget,grade);
        }else car.step(i,lastGrip,nullptr,std::nullopt,grade);
        if(suspensionEnabled||wheelGripEnabled)suspension.step(Suspension::sample(car),(car.u-u)/Car::dt-car.r*car.v,
            (car.v-v)/Car::dt+car.r*car.u,elevation(car.x,car.y-center(car.x)),Car::dt,
            (elevation(car.x+.05,car.y-center(car.x))-elevation(car.x-.05,car.y-center(car.x)))/.1,
            projectSlopeGravity,longitudinalGravity);
        if(car.x>=finish&&previous<finish&&std::abs(car.y-center(car.x))<halfRoad){
            done=true; finishTime=elapsed+Car::dt*(finish-previous)/(car.x-previous);
        }
        elapsed+=Car::dt;
    }
};
}
