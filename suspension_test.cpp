#include "session.hpp"
#include "camera.hpp"
#include <cassert>
#include <cstdio>
#include <vector>
using namespace walriderz;
int main(){
    const std::array<double,4> flat{};
    Suspension s;s.reset(flat);for(int n=0;n<1200;++n)s.step(flat,0,0,0);
    assert(std::abs(s.y)<1e-9&&std::abs(s.pitch)<1e-9&&std::abs(s.roll)<1e-9);
    for(int n=0;n<240;++n)s.step(flat,-6,4,0);
    assert(s.pitch<-.005&&s.roll>.005&&s.load[0]>s.load[2]&&s.load[0]>s.load[1]);
    std::printf("Load transfer: front %.1f N, rear %.1f N; roll %.2f deg\n",s.load[0]+s.load[1],s.load[2]+s.load[3],s.roll*180/pi);
    s.reset(flat);double peak=0,tail=0;
    for(int n=0;n<600;++n){auto h=flat; if(n<30)h[0]=.075*std::sin(pi*n/30.);s.step(h,0,0,0);peak=std::max(peak,std::abs(s.roll));if(n>=360)tail=std::max(tail,std::abs(s.roll));for(double l:s.load)assert(l>=0.&&l<=12000.);}
    assert(peak>.003&&tail<peak*.02);std::printf("One-wheel bump: peak %.3f deg, residual after 3 s %.5f deg\n",peak*180/pi,tail*180/pi);
    Session baseline,candidate;candidate.suspensionEnabled=true;candidate.reset();Camera a,b;
    double tilt=0.,clearance=100.,extraPitch=0.,maxVertical=0.;int count=0;
    while(!baseline.done&&count<21600){
        const auto& c=baseline.car;const double ahead=std::clamp(c.u*.8,8.,24.);
        const double error=wrap(std::atan2(center(c.x+ahead)-c.y,ahead)-c.yaw);
        const Input i{c.u<22?.85:0.,c.u>24?.12:0.,std::clamp(error*2.-c.r*.30,-1.,1.)};
        baseline.step(i);candidate.step(i);a.step(baseline.car.yaw,Car::dt);b.step(candidate.car.yaw,Car::dt);
        const auto p=a.pose(baseline.car),q=b.pose(candidate.car,candidate.suspension.cameraOffset,candidate.suspension.y-ground(candidate.car.y,candidate.car.x));
        assert(!q.body&&!q.occluded&&q.clearance>=.5-1e-8);clearance=std::min(clearance,q.clearance);
        tilt=std::max(tilt,std::abs(candidate.suspension.pitch));
        extraPitch=std::max(extraPitch,std::abs(q.pitch-p.pitch));maxVertical=std::max(maxVertical,std::abs(p.eye.y-q.eye.y));++count;
    }
    assert(baseline.done&&candidate.done&&baseline.finishTime==candidate.finishTime);
    assert(tilt<.20&&extraPitch*180/pi<2.);
    std::printf("A/B: %d ticks, finish %.2f s, max pitch delta %.3f deg, max camera height delta %.3f m, clearance %.2f m\n",count,baseline.finishTime,extraPitch*180/pi,maxVertical,clearance);
}
