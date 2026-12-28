#include "vehicle.hpp"
#include <cassert>
#include <cstdio>
using namespace walriderz;
int main(){
    constexpr double deg=180./3.14159265358979323846;
    TireContacts contacts{{{3500.,1.},{3500.,1.},{3500.,1.},{3500.,1.}}};
    Car parked;
    for(int n=0;n<1200;++n)parked.step({0.,1.,n%2?1.:-1.},1.,&contacts);
    assert(parked.x==0.&&parked.y==0.&&parked.yaw==0.);
    for(double u:{.20,.02,0.})for(int mode=0;mode<4;++mode){
        Car c;c.u=u;c.v=(mode==1||mode==3)?-14.:0.;c.r=(mode==1||mode==2)?1.9:0.;c.steering=-.48;
        const double oldR=c.r; c.step({0.,1.,-1.},1.,&contacts);
        double moment[2]{};
        for(int i=0;i<4;++i){const bool f=i<2;const double a=f?c.steering:0.;const auto q=c.tireForces[i];
            const double fx=std::cos(a)*q.longitudinal-std::sin(a)*q.lateral;
            const double fy=std::sin(a)*q.longitudinal+std::cos(a)*q.lateral;
            moment[i/2]+=(f?Car::lf:-Car::lr)*fy-(i%2?Car::halfTrack:-Car::halfTrack)*fx;
        }
        if(u<=.03&&mode==0){assert(c.u==0.&&c.r==0.&&c.v==0.&&moment[0]==0.&&moment[1]==0.&&c.x==0.&&c.y==0.&&c.yaw==0.);}
        else{
            const double expected=oldR+Car::dt*(moment[0]+moment[1])/Car::inertia;
            assert(std::abs(c.r-expected)<1e-10);
            if(mode==1||mode==3)assert(c.v<-13.&&std::abs(c.y)>.10);
            if(mode==1||mode==2)assert(c.r>1.7&&c.yaw>0.);
            if(u==0.)assert(std::abs(moment[0])+std::abs(moment[1])>100.);
        }
        std::printf("u %.2f mode %d front %.1f rear %.1f net %.1f final yaw rate %.2f deg/s final u %.5f final v %.5f\n",u,mode,moment[0],moment[1],moment[0]+moment[1],c.r*deg,c.u,c.v);
    }
}
