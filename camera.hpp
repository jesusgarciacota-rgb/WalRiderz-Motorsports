#pragma once
#include "track.hpp"
#include "vehicle.hpp"
namespace walriderz {
constexpr double pi=3.14159265358979323846;
inline double wrap(double a){return std::remainder(a,2.*pi);}
inline double ground(double x,double z){return elevation(z,x-center(z));}
struct Point { double x,y,z; };
struct CameraPose { Point eye,aim; double yaw,pitch,clearance; bool body,occluded; };
struct Camera {
    double yaw{},lift{};
    void reset(double target){yaw=wrap(target);lift=0.;}
    void step(double target,double dt){
        const double change=wrap(target-yaw)*(-std::expm1(-dt/.16));
        const double cap=100.*pi/180.*dt;
        yaw=wrap(yaw+std::clamp(change,-cap,cap));
        lift*=std::exp(-dt/.28);
    }
    CameraPose pose(const Car& c,double chassisOffset=0.,double chassisY=0.){
        const double sy=ground(c.y,c.x),dx=std::sin(yaw),dz=std::cos(yaw);
        Point eye{c.y-7*dx,sy+3.3+chassisOffset,c.x-7*dz};
        const Point aim{c.y+7*dx,sy+1.+chassisOffset,c.x+7*dz}, target{c.y,sy+.76+chassisY,c.x};
        lift=std::max(lift,ground(eye.x,eye.z)+.50-eye.y);
        // Keep the line from the eye to the car above terrain; release height gradually.
        for(int i=1;i<35;++i){
            const double t=i/35.;
            const double g=ground(eye.x+t*(target.x-eye.x),eye.z+t*(target.z-eye.z));
            lift=std::max(lift,(g+.12-t*target.y)/(1-t)-eye.y);
        }
        eye.y+=lift;
        bool occluded=false;
        for(int i=1;i<35;++i){
            const double t=i/35.;
            if(eye.y+t*(target.y-eye.y)<ground(eye.x+t*(target.x-eye.x),eye.z+t*(target.z-eye.z)))occluded=true;
        }
        return {eye,aim,yaw,std::atan2(aim.y-eye.y,14.),eye.y-ground(eye.x,eye.z),std::hypot(eye.x-c.y,eye.z-c.x)<2.6 && eye.y<sy+1.5,occluded};
    }
};
struct FocusGate {
    bool ready=true;
    bool allow(bool active,bool keysDown){
        if(!active){ready=false;return false;}
        if(!ready&&!keysDown)ready=true;
        return ready;
    }
};
}
