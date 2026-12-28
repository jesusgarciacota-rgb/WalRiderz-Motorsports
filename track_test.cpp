#include "session.hpp"
#include <cassert>
#include <cstdio>
int main(){
    using namespace walriderz;
    const auto mesh=makeTrack();
    assert(mesh.size()%3==0 && mesh.size()>24000);
    for(auto v:mesh)assert(std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z));
    assert(std::abs(elevation(110,halfRoad+.0001)-elevation(110,halfRoad))<.001);
    assert(grip(160,center(160))==1 && grip(160,center(160)+7)<.6);
    Session s; s.car.y=center(0)+7; s.step({0,0,0}); assert(s.lastGrip<.6); s.reset(); assert(s.lastGrip==1);
    Session edge; edge.car.y=halfRoad; edge.car.yaw=1.5707963267948966;
    edge.step({0,0,0}); assert(std::abs(edge.lastGrip-.785)<1e-9);
    auto curvedBrake=[](double surface){
        Car c; c.u=100./3.6;
        for(int n=0;n<120;++n)c.step({0,1,.42},surface);
        assert(std::isfinite(c.yaw)&&c.y>0&&c.u>0);
        return c;
    };
    const auto dry=curvedBrake(1.), loose=curvedBrake(.57);
    assert(loose.u>dry.u+2.);
    std::printf("Mixed axle grip %.3f; after 1 s braking and steering: %.1f / %.1f km/h\n",edge.lastGrip,dry.u*3.6,loose.u*3.6);
    int mixed=0;
    for(int n=0;n<120*180&&!s.done;++n){
        const auto& c=s.car;
        const double ahead=std::clamp(c.u*.8,8.,24.);
        const double desired=std::atan2(center(c.x+ahead)-c.y,ahead);
        const double error=std::remainder(desired-c.yaw,6.283185307179586);
        if(s.lastGrip<1.)++mixed;
        s.step({c.u<22?.85:0.,c.u>24?.12:0.,std::clamp(error*2.0-c.r*.30,-1.,1.)});
    }
    assert(s.done&&s.finishTime>70&&s.finishTime<130);
    assert(mixed<120*5);
    const auto time=s.finishTime; s.step({1,0,0}); assert(s.finishTime==time); s.reset(); assert(!s.done&&s.elapsed==0);
    std::printf("Track: %zu triangles; automated 2000 m time trial %.2f s; %.2f s lower grip; reset OK\n",mesh.size()/3,time,mixed/120.);
}
