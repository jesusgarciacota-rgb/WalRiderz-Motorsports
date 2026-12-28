#include "camera.hpp"
#include "session.hpp"
#include <array>
#include <cassert>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <locale>
#include <vector>
using namespace walriderz;
constexpr double deg=180./pi;
struct Sample{int tick; CameraPose p; double screen;};
static double projectedY(const CameraPose& p,const Car& c){
    const double h=ground(c.y,c.x)+.76-p.eye.y, forward=7.;
    const double z=forward*std::cos(p.pitch)+h*std::sin(p.pitch);
    return .5-.5*(h*std::cos(p.pitch)-forward*std::sin(p.pitch))/(z*std::tan(pi/6));
}
static std::vector<Sample> run(int fps,int scenario,int pass){
    Camera camera; Car car;
    std::vector<Sample> out;
    for(int i=0;i<=600;++i){
        const double t=i/120.; const double speed=scenario==2?(pass>=3?80.:40.):80.;
        car.x=(scenario==2? 354.+4*(pass%3) : 0.)+speed/3.6*t;
        car.y=center(car.x)+(scenario==2?7.*std::clamp((t-1.)*.7,0.,1.):0.);
        const double target=scenario==1 ? .40*std::sin(2.4*t)*std::sin(.6*t) : heading(car.x);
        if(i==0)camera.reset(target);
        else camera.step(target,1./120.);
        const auto p=camera.pose(car);
        if(i%(120/fps)==0)out.push_back({i,p,projectedY(p,car)});
    }
    return out;
}
static double vangle(CameraPose a,CameraPose b){
    const double dp=a.pitch-b.pitch,dy=wrap(a.yaw-b.yaw);
    const double h=std::pow(std::sin(dp*.5),2)+std::cos(a.pitch)*std::cos(b.pitch)*std::pow(std::sin(dy*.5),2);
    return 2.*std::asin(std::sqrt(std::clamp(h,0.,1.)))*deg;
}
static int settle(int fps){
    Camera c;c.reset(0.);const double goal=15./deg;int settled=-1,first=-1;
    for(int i=1;i<=120;++i){c.step(goal,1./120.);if(i%(120/fps)!=0)continue;
        assert((c.yaw-goal)*deg<=2.);
        if(std::abs(wrap(goal-c.yaw))*deg<=2.){ if(first<0)first=i;if(i-first>=24&&settled<0)settled=first; }
        else first=-1;
    }
    assert(settled>=0 && settled*1000./120.<=450.);return settled;
}
int main(int argc,char** argv){
    std::ofstream csv;
    if(argc>1){csv.open(argv[1]);if(!csv)return 2;csv.imbue(std::locale::classic());csv<<std::setprecision(17)<<"sample_hz,tick,sim_s,eye_x,eye_y,eye_z,yaw_rad,pitch_rad,clearance_m,inside_body,terrain_occluded\n";}
    FocusGate focus; assert(focus.allow(true,true));assert(!focus.allow(false,true));assert(!focus.allow(true,true));assert(focus.allow(true,false));assert(focus.allow(true,true));
    double worstSpeed=0.,worstDeviation=0.,worstDelta=0.,minClear=100.,diffSettle=std::abs(settle(30)-settle(60))*1000./120.;
    assert(diffSettle<=50.);
    for(int scenario=0;scenario<3;++scenario)for(int pass=0;pass<(scenario==2?6:3);++pass){
        const auto a=run(30,scenario,pass),b=run(60,scenario,pass);
        double mean=0.;for(auto s:b)mean+=s.screen;mean/=b.size();int good=0,agree=0;
        for(auto s:b){assert(std::isfinite(s.screen));const double d=std::abs(s.screen-mean);if(d<.005)++good;
            if(scenario==0)worstDeviation=std::max(worstDeviation,d);
            if(scenario==2){assert(!s.p.body&&!s.p.occluded&&s.p.clearance>0.);minClear=std::min(minClear,s.p.clearance);}
        }
        if(scenario==0)assert(good>=.95*b.size());
        for(size_t i=0;i<a.size();++i){assert(a[i].tick==b[2*i].tick);const double d=vangle(a[i].p,b[2*i].p);if(d<=2.)++agree;worstDelta=std::max(worstDelta,d);}
        assert(agree>=.95*a.size());
        if(scenario==1)for(const auto* v:{&a,&b}){const int fps=(v==&a)?30:60;std::vector<double> omega;
            for(size_t i=1;i<v->size();++i){const double q=vangle((*v)[i-1].p,(*v)[i].p)*fps;assert(q<=120.);omega.push_back(q);worstSpeed=std::max(worstSpeed,q);}
            for(size_t i=1;i+1<omega.size();++i)assert(omega[i]<=60.||omega[i]<=2.*std::max(omega[i-1],omega[i+1]));
        }
    }
    // Record actual control inputs and replay them through the same physics and camera.
    Session driver; std::vector<Input> inputs;
    while(!driver.done && inputs.size()<120*180){
        const auto& c=driver.car;const double ahead=std::clamp(c.u*.8,8.,24.);
        const double error=wrap(std::atan2(center(c.x+ahead)-c.y,ahead)-c.yaw);
        const Input i{c.u<22?.85:0.,c.u>24?.12:0.,std::clamp(error*2.-c.r*.30,-1.,1.)};
        inputs.push_back(i);driver.step(i);
    }
    assert(driver.done);
    auto replay=[&](int fps){
        Camera camera;Session drive;std::vector<CameraPose> frames;
        for(size_t n=0;n<inputs.size();++n){
            drive.step(inputs[n]);camera.step(drive.car.yaw,Car::dt);const auto pose=camera.pose(drive.car);
            assert(pose.clearance>0.&&!pose.body&&!pose.occluded);
            if((n+1)%(120/fps)==0){frames.push_back(pose);
                if(csv.is_open())csv<<fps<<','<<n+1<<','<<(n+1)*Car::dt<<','<<pose.eye.x<<','<<pose.eye.y<<','<<pose.eye.z<<','<<pose.yaw<<','<<pose.pitch<<','<<pose.clearance<<','<<pose.body<<','<<pose.occluded<<'\n';
            }
        }
        assert(drive.done&&drive.finishTime==driver.finishTime);return frames;
    };
    const auto r30=replay(30),r60=replay(60);
    for(size_t n=0;n<r30.size();++n)assert(vangle(r30[n],r60[2*n+1])<1e-8);
    std::printf("Input replay: %zu ticks, both runs finish in %.2f s\n",inputs.size(),driver.finishTime);
    if(csv.is_open()){csv.close();if(!csv)return 2;}
    // Deliberately induce a blocked line of sight near a sharp procedural side slope.
    Car c;c.x=140;c.y=center(c.x)+8.;Camera k;k.reset(-pi/2.);auto p=k.pose(c);assert(p.clearance>=.5-1e-8&&!p.occluded);
    std::printf("Angular peak %.2f deg/s, max projected deviation %.3f%%, minimum ground clearance %.2f m\n",worstSpeed,worstDeviation*100,minClear);
    std::printf("Settle %.1f ms (30), %.1f ms (60); orientation delta %.5f deg; focus gate OK\n",settle(30)*1000./120.,settle(60)*1000./120.,worstDelta);
}
