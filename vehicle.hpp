#pragma once
#include <algorithm>
#include <cmath>
#include <optional>
#include "tire.hpp"

namespace walriderz {
struct Input { double throttle{}, brake{}, steer{}; };
struct Car {
    static constexpr double dt=1./120., mass=1450., inertia=2350., lf=1.28, lr=1.42, halfTrack=.79;
    bool gravelSteerLimit{},wheelBrakeModulation{},frontBrakeRelief{},saturationBrakeRelief{};
    std::array<TireForce,4> tireForces{};
    double x{}, y{}, yaw{}, u{}, v{}, r{}, steering{};
    double steeringTarget(double input)const{return std::clamp(input,-1.,1.)*.48/(1.+.045*u);}
    void step(Input i, double mu=1.,const TireContacts* contacts=nullptr,
              std::optional<double> wheelTarget=std::nullopt,double slope=0.) {
        using std::clamp;
        i.throttle=clamp(i.throttle,0.,1.); i.brake=clamp(i.brake,0.,1.); i.steer=clamp(i.steer,-1.,1.);
        mu=clamp(mu,.1,1.5);
        const double target=wheelTarget.value_or(steeringTarget(i.steer));
        double rate=1.8;
        if(gravelSteerLimit&&contacts&&i.brake>0.){
            double least=1.;for(const auto& tire:*contacts)least=std::min(least,tire.mu);
            const double blend=clamp((1.-least)/.43,0.,1.)*i.brake;
            // Limit buildup only; keep full target angle and allow fast unwinding.
            if(target*steering>=0.&&std::abs(target)>std::abs(steering))rate*=1.-.45*blend;
        }
        steering+=clamp(target-steering,-rate*dt,rate*dt);
        tireForces={};
        // Forward speed alone cannot distinguish a stop from a sideways slide.
        constexpr double restSpeed=.03, restYawRate=.02;
        if(i.throttle==0. && std::hypot(u,v)<=restSpeed && std::abs(r)<=restYawRate){
            u=v=r=0.;return;
        }
        const double nf=mass*9.81*lr/(lf+lr), nr=mass*9.81-nf;
        const double c=std::cos(steering), s=std::sin(steering);
        const double vyf=v+lf*r, vyr=v-lr*r;
        const double uf=u*c+vyf*s, vf=-u*s+vyf*c;
        double fyf=-80000.*std::atan2(vf,std::max(6.,std::abs(uf)));
        double fyr=-87000.*std::atan2(vyr,std::max(6.,u));
        const double braking=16000.*i.brake;
        double fxf=-braking*.65, fxr=i.throttle*std::min(8500.,180000./std::max(1.,u))-braking*.35;
        auto budget=[](double& fx,double& fy,double limit){
            const double norm=std::hypot(fx,fy);
            if(norm>limit){fx*=limit/norm; fy*=limit/norm;}
        };
        double forceX=0.,forceY=0.,moment=0.;
        if(!contacts){
            budget(fxf,fyf,nf*mu); budget(fxr,fyr,nr*mu);
            const double frontX=fxf*c-fyf*s,frontY=fxf*s+fyf*c;
            forceX=frontX+fxr;forceY=frontY+fyr;moment=lf*frontY-lr*fyr;
        }else{
            for(int n=0;n<4;++n){
                const bool front=n<2;
                const double along=front?lf:-lr, across=n%2?halfTrack:-halfTrack;
                const double wc=front?c:1.,ws=front?s:0.;
                const double longitudinal=u-r*across, lateral=v+r*along;
                const double wheelU=wc*longitudinal+ws*lateral,wheelV=wc*lateral-ws*longitudinal;
                const double base=(front?fxf:fxr)*.5;
                const double sideForce=-(front?40000.:43500.)*std::atan2(wheelV,std::max(6.,std::abs(wheelU)));
                const bool correcting=i.brake>0.&&std::abs(i.steer)>.05;
                const auto contact=(*contacts)[n];
                auto wheel=tireForce(contact,base,sideForce);
                if(saturationBrakeRelief&&correcting&&wheel.limit>0.&&wheel.longitudinal<0.){
                    const double demand=std::hypot(base,sideForce);
                    const double utilization=demand/wheel.limit;
                    const double lateralShare=std::abs(sideForce)/std::max(1.,demand);
                    const double saturation=clamp((utilization-.95)/.10,0.,1.);
                    const double relief=.25*saturation*lateralShare;
                    if(relief>0.){
                        wheel.longitudinal*=1.-relief;
                        const double x=std::abs(wheel.longitudinal);
                        const double room=std::sqrt(std::max(0.,(wheel.limit-x)*(wheel.limit+x)));
                        wheel.lateral=clamp(sideForce,-room,room);
                    }
                }else if(frontBrakeRelief){
                    if(front&&correcting&&wheel.longitudinal<0.){
                        // Scale applied force, not requested force: saturation can hide a request cut.
                        const double entry=clamp((std::abs(i.steer)-.05)/.95,0.,1.);
                        wheel.longitudinal*=1.-.15*entry;
                        const double x=std::abs(wheel.longitudinal);
                        const double room=std::sqrt(std::max(0.,(wheel.limit-x)*(wheel.limit+x)));
                        wheel.lateral=clamp(sideForce,-room,room);
                    }
                }else if(wheelBrakeModulation&&correcting)wheel=modulatedBrake(contact,base,sideForce);
                tireForces[n]=wheel;
                const double xForce=wc*wheel.longitudinal-ws*wheel.lateral;
                const double yForce=ws*wheel.longitudinal+wc*wheel.lateral;
                forceX+=xForce;forceY+=yForce;moment+=along*yForce-across*xForce;
            }
        }
        const double drag=(u>0.?125.:0.)+.42*u*u;
        // Gravity along the local longitudinal tangent (positive slope is uphill).
        const double gradeAcceleration=-9.81*std::sin(std::atan(slope));
        const double newU=std::max(0.,u+dt*((forceX-drag)/mass+r*v+gradeAcceleration));
        v+=dt*(forceY/mass-r*u);
        r+=dt*moment/inertia;
        u=newU;
        yaw+=dt*r;
        x+=dt*(u*std::cos(yaw)-v*std::sin(yaw));
        y+=dt*(u*std::sin(yaw)+v*std::cos(yaw));
    }
};
}
