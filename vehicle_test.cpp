#include "vehicle.hpp"
#include <cassert>
#include <cstdio>
using walriderz::Car;
int main(){
    walriderz::TireContacts allGrip{{{3500.,1.},{3500.,1.},{3500.,1.},{3500.,1.}}};
    Car stockBrake,adaptiveBrake;stockBrake.u=adaptiveBrake.u=100./3.6;
    adaptiveBrake.saturationBrakeRelief=true;
    stockBrake.step({0.,1.,0.},1.,&allGrip);
    adaptiveBrake.step({0.,1.,0.},1.,&allGrip);
    for(int j=0;j<4;++j){
        assert(stockBrake.tireForces[j].longitudinal==adaptiveBrake.tireForces[j].longitudinal);
        assert(stockBrake.tireForces[j].lateral==adaptiveBrake.tireForces[j].lateral);
    }
    Car turningStock,turningAdaptive;turningStock.u=turningAdaptive.u=100./3.6;
    turningAdaptive.saturationBrakeRelief=true;
    turningStock.step({0.,1.,1.},1.,&allGrip);
    turningAdaptive.step({0.,1.,1.},1.,&allGrip);
    bool released=false;
    for(int j=0;j<4;++j){
        auto a=turningStock.tireForces[j],b=turningAdaptive.tireForces[j];
        assert(std::hypot(b.longitudinal,b.lateral)<=b.limit+1e-8);
        if(b.longitudinal>a.longitudinal+1e-8)released=true;
    }
    assert(released);
    // Uphill acceleration must be smaller; downhill larger, for identical inputs.
    Car level,uphill,downhill;level.u=uphill.u=downhill.u=20.;
    level.step({0.,0.,0.},1.,nullptr,std::nullopt,0.);
    uphill.step({0.,0.,0.},1.,nullptr,std::nullopt,.10);
    downhill.step({0.,0.,0.},1.,nullptr,std::nullopt,-.10);
    assert(uphill.u<level.u&&level.u<downhill.u);
    assert(std::abs((downhill.u-level.u)-(level.u-uphill.u))<1e-12);

    Car rest; for(int n=0;n<1200;++n)rest.step({0,1,1});
    assert(rest.x==0 && rest.y==0 && rest.r==0);
    Car launch; for(int n=0;n<720;++n)launch.step({1,0,0});
    assert(launch.u>20 && launch.y==0 && launch.r==0);
    auto stops=[](double grip){Car c;c.u=100./3.6;for(int n=0;n<2400 && c.u>0;++n)c.step({0,1,0},grip);assert(c.u==0);return c.x;};
    auto dry=stops(1.0), wet=stops(.6); assert(wet>dry*1.4);
    Car l=launch, r=launch;
    for(int n=0;n<240;++n){l.step({.25,0,.6}); r.step({.25,0,-.6});}
    assert(l.y>1 && r.y<-1 && std::abs(l.y+r.y)<1e-9);
    std::printf("4 tests passed: standstill, acceleration %.1f km/h, braking dry %.1f m / low grip %.1f m, symmetric steering\n",launch.u*3.6,dry,wet);
}
