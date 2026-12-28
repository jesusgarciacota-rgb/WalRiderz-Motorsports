#pragma once
#include "track.hpp"
#include "vehicle.hpp"
#include <array>
namespace walriderz {
// Sprung chassis only: rigid body heave, pitch and roll, with four unilateral spring-dampers.
// The optional per-wheel tire model consumes the last completed suspension loads.
struct Suspension {
    static constexpr double mass=1280., gravity=9.81, spring=32000., damper=3100.;
    static constexpr double halfTrack=Car::halfTrack, pitchInertia=1950., rollInertia=590., cg=.48;
    static constexpr std::array<double,4> axle{Car::lf,Car::lf,-Car::lr,-Car::lr};
    static constexpr std::array<double,4> side{-halfTrack,halfTrack,-halfTrack,halfTrack};
    static constexpr double frontRest=mass*gravity*Car::lr/(Car::lf+Car::lr)/2.;
    static constexpr double rearRest=mass*gravity*Car::lf/(Car::lf+Car::lr)/2.;
    double y{},vy{},pitch{},pitchRate{},roll{},rollRate{},cameraOffset{};
    std::array<double,4> previous{},load{},travel{};
    bool ready=false;
    static std::array<double,2> contactPosition(const Car& c,int i){
        return {c.x+axle[i]*std::cos(c.yaw)-side[i]*std::sin(c.yaw),
                c.y+axle[i]*std::sin(c.yaw)+side[i]*std::cos(c.yaw)};
    }
    static std::array<double,4> sample(const Car& c){
        std::array<double,4> h{};
        for(int i=0;i<4;++i){const auto [x,z]=contactPosition(c,i);h[i]=elevation(x,z-center(x));}
        return h;
    }
    TireContacts contacts(const Car& c)const{
        TireContacts out{};
        for(int i=0;i<4;++i){const auto [x,z]=contactPosition(c,i);
            out[i]={load[i]*Car::mass/mass,grip(x,z)};}
        return out;
    }
    void reset(const std::array<double,4>& h){
        *this=Suspension{}; previous=h; ready=true;
        const double f=(h[0]+h[1])*.5,r=(h[2]+h[3])*.5;
        pitch=(f-r)/(Car::lf+Car::lr); y=f-Car::lf*pitch;
        roll=(h[1]+h[3]-h[0]-h[2])/(4*halfTrack);
        load={frontRest,frontRest,rearRest,rearRest};
    }
    void step(const std::array<double,4>& h,double ax,double ay,double ground,double dt=Car::dt,double slope=0.,bool projectedGravity=false,bool gravityAlreadyInAx=false){
        if(!ready)reset(h);
        const double theta=projectedGravity?std::atan(slope):0.;
        const double normalGravity=gravity*std::cos(theta);
        const double longitudinalGravity=gravity*std::sin(theta);
        double f=-mass*normalGravity,
            mp=mass*cg*std::clamp(ax-(gravityAlreadyInAx?0.:longitudinalGravity),-15.,15.),
            mr=mass*cg*std::clamp(ay,-15.,15.);
        for(int i=0;i<4;++i){
            const double rest=i<2?frontRest:rearRest;
            travel[i]=h[i]-(y+axle[i]*pitch+side[i]*roll);
            const double speed=(h[i]-previous[i])/dt-vy-axle[i]*pitchRate-side[i]*rollRate;
            load[i]=std::clamp(rest+spring*travel[i]+damper*speed,0.,12000.);
            f+=load[i];mp+=axle[i]*load[i];mr+=side[i]*load[i];
        }
        previous=h;
        vy+=dt*f/mass; pitchRate+=dt*mp/pitchInertia; rollRate+=dt*mr/rollInertia;
        y+=dt*vy;pitch+=dt*pitchRate;roll+=dt*rollRate;
        cameraOffset+=(-std::expm1(-dt/.28))*(std::clamp(y-ground,-.24,.24)-cameraOffset);
    }
};
}
