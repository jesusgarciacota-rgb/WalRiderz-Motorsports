#include "rolling_test_setup.hpp"
#include "camera.hpp"
#include <cassert>
#include <cstdio>
using namespace walriderz;

static void checkCircle(const Session& s){
    for(int i=0;i<4;++i){const auto& f=s.car.tireForces[i];const auto& c=s.tireContacts[i];
        assert(std::isfinite(f.limit) && std::hypot(f.longitudinal,f.lateral)<=f.limit+1e-8);
        if(c.load==0.)assert(f.longitudinal==0.&&f.lateral==0.&&f.limit==0.);
    }
}
int main(){
    const auto revisedBrake=modulatedBrake({3500.,1.},-5200.,2100.);
    assert(revisedBrake.lateral>modulatedBrake({3500.,1.},-5200.,100.).lateral);
    assert(std::abs(revisedBrake.lateral-875.)<1e-8 && std::abs(revisedBrake.longitudinal+3500.*std::sqrt(1.-.25*.25))<1e-8);
    assert(modulatedBrake({0.,1.},-5200.,2100.).limit==0.);
    const auto straight=tireForce({3500.,1.},-5200.,0.);
    assert(std::abs(modulatedBrake({3500.,1.},-5200.,0.).longitudinal-straight.longitudinal)<1e-8);
    TireContacts split{{{3500.,.57},{3500.,1.},{3500.,.57},{3500.,1.}}};
    Car rolling;rolling.u=100./3.6;rolling.v=1.;
    auto guarded=rolling;guarded.wheelBrakeModulation=true;
    rolling.step({0.,1.,0.},1.,&split);guarded.step({0.,1.,0.},1.,&split);
    for(int n=0;n<4;++n)assert(rolling.tireForces[n].longitudinal==guarded.tireForces[n].longitudinal&&rolling.tireForces[n].lateral==guarded.tireForces[n].lateral);
    Car stock,frontOnly;stock.u=frontOnly.u=100./3.6;frontOnly.frontBrakeRelief=true;
    stock.step({0.,1.,1.},1.,&split);frontOnly.step({0.,1.,1.},1.,&split);
    for(int n=0;n<4;++n){const auto a=stock.tireForces[n],b=frontOnly.tireForces[n];
        assert(std::abs(b.longitudinal-a.longitudinal*(n<2?.85:1.))<1e-8);
        assert(std::hypot(b.longitudinal,b.lateral)<=b.limit+1e-8);
        if(n>=2)assert(b.lateral==a.lateral);
    }
    const auto unloaded=tireForce({0.,1.},-10000.,6000.);
    assert(unloaded.limit==0.&&unloaded.longitudinal==0.&&unloaded.lateral==0.);
    const auto a=tireForce({3500.,1.},-10000.,6000.),b=tireForce({7000.,1.},-10000.,6000.);
    assert(std::abs(std::hypot(a.longitudinal,a.lateral)-a.limit)<1e-9);
    assert(a.limit<b.limit&&b.limit<2.*a.limit);
    assert(tireForce({2000.,1.},0.,0.).limit+tireForce({5000.,1.},0.,0.).limit<2.*a.limit);
    const auto drive=[](double offset){Session s;s.wheelGripEnabled=true;s.car.y=offset;s.car.u=100./3.6;test::resetRollingSuspension(s);return s;};
    auto dry=drive(0.),loose=drive(20.),mixed=drive(halfRoad),mirrored=drive(-halfRoad);
    mixed.step({0.,1.,0.});mirrored.step({0.,1.,0.});
    assert(mixed.tireContacts[0].mu==1.&&mixed.tireContacts[1].mu==.57);
    assert(mixed.car.r<-.001&&mirrored.car.r>.001);
    checkCircle(mixed);checkCircle(mirrored);
    auto lift=drive(0.);lift.suspension.load[0]=0.;
    lift.step({0.,1.,.4});checkCircle(lift);assert(lift.car.tireForces[0].limit==0.);
    for(int i=0;i<120;++i){dry.step({0.,1.,.42});loose.step({0.,1.,.42});checkCircle(dry);checkCircle(loose);}
    assert(dry.car.u+2.<loose.car.u&&dry.car.y>0.&&loose.car.y>20.);
    std::printf("Load 3500 -> 7000 N: limit %.0f -> %.0f N; brake and turn after 1 s: asphalt %.1f, gravel %.1f km/h; split-grip yaw %.4f rad/s\n",a.limit,b.limit,dry.car.u*3.6,loose.car.u*3.6,mixed.car.r);
    Session run;run.wheelGripEnabled=true;run.reset();Camera camera;double clearance=100.;
    for(int n=0;n<120*180&&!run.done;++n){
        const auto& c=run.car;const double ahead=std::clamp(c.u*.8,8.,24.);
        const double error=wrap(std::atan2(center(c.x+ahead)-c.y,ahead)-c.yaw);
        run.step({c.u<22?.85:0.,c.u>24?.12:0.,std::clamp(error*2.-c.r*.30,-1.,1.)});checkCircle(run);
        camera.step(c.yaw,Car::dt);const auto p=camera.pose(c,run.suspension.cameraOffset,run.suspension.y-ground(c.y,c.x));
        assert(!p.body&&!p.occluded&&p.clearance>=.5-1e-8);clearance=std::min(clearance,p.clearance);
    }
    assert(run.done&&run.finishTime>70.&&run.finishTime<130.);
    std::printf("Coupled 2 km time trial: %.2f s, minimum camera clearance %.2f m\n",run.finishTime,clearance);
}
