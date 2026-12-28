#include "rolling_test_setup.hpp"
#include <cassert>
#include <cstdio>
#include <numeric>
#include <cstring>
using namespace walriderz;
using Heights=std::array<double,4>;
struct Sample { Heights h; double ax,ay; };
static double sum(const Heights& h){return std::accumulate(h.begin(),h.end(),0.);}
int main(){
    constexpr int count=60;
    constexpr double dt=Car::dt, scaled=Car::mass/Suspension::mass;
    Session live;live.wheelGripEnabled=true;live.car.u=100./3.6;live.car.y=-3.35;live.car.yaw=-5.*3.141592653589793/180.;
    const auto initial=Suspension::sample(live.car);
    live.suspension.reset(initial);
    std::array<Sample,count> replay{}; std::array<Heights,count> originalLoads{};
    for(int n=0;n<count;++n){
        const double u=live.car.u,v=live.car.v;
        live.step({0,1,0});const auto& c=live.car;
        replay[n]={Suspension::sample(c),(c.u-u)/dt-c.r*c.v,(c.v-v)/dt+c.r*c.u};originalLoads[n]=live.suspension.load;
    }
    const double rise=(sum(replay[0].h)-sum(initial))*.25/dt;
    std::printf("initial common road rise %.4f m/s\n",rise);
    // Retain the zero-vertical-speed replay above as the diagnostic control.
    Session corrected;corrected.wheelGripEnabled=true;corrected.car.u=100./3.6;
    corrected.car.y=-3.35;
    corrected.car.yaw=-5.*3.141592653589793/180.;
    test::resetRollingSuspension(corrected);
    auto parked=corrected;parked.car.u=0.;test::resetRollingSuspension(parked);
    assert(parked.suspension.vy==0. && corrected.suspension.vy>2. && corrected.suspension.vy<3.);
    const double vy=corrected.suspension.vy;
    double lo=1e9,hi=0.,first=0.;
    for(int n=0;n<count;++n){
        corrected.step({0,1,0});
        const double total=sum(corrected.suspension.load)*scaled;
        if(n==0)first=total;
        lo=std::min(lo,total);hi=std::max(hi,total);
    }
    assert(first<20000. && lo>9000. && hi<22000.);
    std::printf("corrected live vy %.4f m/s first %.3f kN range %.3f..%.3f kN\n",vy,first/1000.,lo/1000.,hi/1000.);
    for(const char* name:{"flat_no_brake","flat_brake","constant_ramp","constant_ramp_matched","road_replay","road_matched","road_no_common_rise"}){
        const bool flat=std::strncmp(name,"flat",4)==0,ramp=std::strncmp(name,"constant",8)==0;
        const bool matched=std::strstr(name,"matched")!=nullptr,remove=std::strstr(name,"no_common")!=nullptr;
        Suspension s;s.reset(flat?Heights{}:initial);if(matched)s.vy=rise;
        double lo=1e9,hi=0,initialDamper=0;int high=0,low=0;
        for(int n=0;n<count;++n){
            const auto& f=replay[n]; Heights h=flat?Heights{}:f.h;
            if(ramp)for(int i=0;i<4;++i)h[i]=initial[i]+rise*dt*(n+1);
            if(remove){const double common=(sum(h)-sum(initial))*.25;for(double& x:h)x-=common;}
            Heights springs{},dampers{};double preload=0;
            for(int i=0;i<4;++i){
                springs[i]=Suspension::spring*(h[i]-s.y-Suspension::axle[i]*s.pitch-Suspension::side[i]*s.roll);
                dampers[i]=Suspension::damper*((h[i]-s.previous[i])/dt-s.vy-Suspension::axle[i]*s.pitchRate-Suspension::side[i]*s.rollRate);
                preload+=i<2?Suspension::frontRest:Suspension::rearRest;
            }
            const bool brake=std::strcmp(name,"flat_no_brake")!=0;
            s.step(h,brake?f.ax:0.,brake?f.ay:0.,sum(h)*.25);
            const double total=sum(s.load)*scaled;
            if(std::strcmp(name,"road_replay")==0){
                for(int i=0;i<4;++i)assert(std::abs(s.load[i]-originalLoads[n][i])<1e-8);
                if(n==0||n==11||n==42){
                    std::printf("road tick %d: preload %.3f kN spring %.3f damper %.3f net %.3f\n",n+1,preload*scaled/1000.,sum(springs)*scaled/1000.,sum(dampers)*scaled/1000.,total/1000.);
                    for(int i=0;i<4;++i)std::printf(" wheel %d spring %.3f damper %.3f load %.3f kN\n",i,springs[i]*scaled/1000.,dampers[i]*scaled/1000.,s.load[i]*scaled/1000.);
                }
            }
            if(n==0)initialDamper=sum(dampers)*scaled;
            if(total<lo){lo=total;low=n+1;}if(total>hi){hi=total;high=n+1;}
        }
        std::printf("%s min %.3f kN @%d max %.3f kN @%d first damper %.3f kN\n",name,lo/1000.,low,hi/1000.,high,initialDamper/1000.);
        if(flat)assert(hi-lo<2000.);
    }
}
