#include "rolling_test_setup.hpp"
#include "camera.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>
using namespace walriderz;
constexpr double deg=180./pi;
struct Result { double crossing=-1., recovery=-1., settleY{}, peakYaw{}, excursion{}, steerPeak{}, speedAtReturn{}; double distance{},stopDistance=-1.; int rampSteps{},holdSteps=-1,firstSteerTick=-1; bool finite=true; };
struct PulseReplay { std::array<double,720> commands{}; int mode{},touch=-1,firstCenter=-1; };
static constexpr const char* pulseNames[]={"sustained","released","pulse_50","pulse_75","counter_50","counter_100","counter_to_center","counter_center_plus_100","counter_center_plus_50","counter_center_plus_75"};
static Result simulate(int kmh,int side,double brake,bool correct,bool keys,bool limit,std::FILE* trace=nullptr,bool modulation=false,bool frontRelief=false,PulseReplay* pulse=nullptr,int reentryMode=0,std::optional<int> correctionDelay=std::nullopt,bool normalized=false,bool slopePhysics=false,int gravityMode=-1,bool saturationRelief=false){
    Session s;s.wheelGripEnabled=true;s.gravelSteerLimit=limit;s.wheelBrakeModulation=modulation;s.frontBrakeRelief=frontRelief;s.saturationBrakeRelief=saturationRelief;s.normalizeTireLoad=normalized;s.longitudinalGravity=gravityMode<0?slopePhysics:(gravityMode&1)!=0;s.projectSlopeGravity=gravityMode<0?slopePhysics:(gravityMode&2)!=0;s.reset();
    s.gradualReentry=reentryMode>=2;
    s.yawScaledReentry=reentryMode==4;
    auto& c=s.car;c.y=side*3.35;c.u=kmh/3.6;c.yaw=side*5./deg;
    test::resetRollingSuspension(s);
    for(int j=0;j<4;++j){auto p=Suspension::contactPosition(c,j);assert(grip(p[0],p[1])==1.);}
    Result z; double dwell=0.;int key=0, phase=0, centerTick=-1,gravelTick=-1; double previousHeading=side*5./deg;
    for(int n=0;n<720;++n){
        const double t=n*Car::dt,d=c.y-center(c.x),hd=wrap(c.yaw-heading(c.x));
        int stones=0;
        for(int j=0;j<4;++j){const auto p=Suspension::contactPosition(c,j);stones+=grip(p[0],p[1])<1.;}
        if(stones&&z.crossing<0.){z.crossing=t;gravelTick=n;}
        double steer=0.;
        if(z.crossing>=0.){
            z.excursion=std::max(z.excursion,std::abs(d)-halfRoad);
            z.peakYaw=std::max(z.peakYaw,std::abs(hd)*deg);
            const double latSpeed=c.u*std::sin(hd)+c.v*std::cos(hd);
            if(!stones&&std::abs(hd)*deg<=8.&&std::abs(latSpeed)<=1.2&&std::hypot(c.u,c.v)>1.){
                dwell+=Car::dt;if(dwell>=.30&&z.recovery<0.){
                    z.recovery=t-z.crossing-dwell+Car::dt;z.speedAtReturn=std::hypot(c.u,c.v)*3.6;z.settleY=d;
                }
            }else dwell=0.;
            if(t-z.crossing>=2.8)break;
            if(correct&&(correctionDelay?n-gravelTick>=*correctionDelay:t-z.crossing>=.25)){
                const double look=std::clamp(c.u*.65,5.,16.);
                const double target=std::atan2(center(c.x+look)-c.y,look);
                steer=std::clamp(2.*wrap(target-c.yaw)-.32*c.r,-1.,1.);
                if(keys){if(std::abs(steer)>.18)key=steer>0.?1:-1;else if(std::abs(steer)<.065||steer*key<0.)key=0;steer=key;}
            }
        }
        if(pulse){
            if(pulse->mode==0){pulse->commands[n]=steer;if(stones&&pulse->touch<0)pulse->touch=n;}
            else{
                steer=pulse->commands[n];
                const int k=n-pulse->touch-68; // [0.5667, 0.9917) seconds after contact.
                if(pulse->mode>=6){
                    if(k>=0){
                        if(pulse->firstCenter<0&&c.steering<=0.)pulse->firstCenter=n;
                        const int extra=pulse->mode==7?12:pulse->mode==8?6:pulse->mode==9?9:0;
                        if(pulse->firstCenter<0||n<pulse->firstCenter+extra)steer=-1.;
                    }
                }else if(pulse->mode>=4){
                    if(k>=0&&k<(pulse->mode==4?6:12))steer=-steer;
                }else if(k>=0&&k<51){
                    const bool on=pulse->mode==2?k%12<6:pulse->mode==3&&k%12<9;
                    if(!on)steer=0.;
                }
            }
        }
        if(reentryMode&&correct&&z.crossing>=0.){
            if(phase==0&&side*previousHeading>0.&&side*hd<=0.&&side*c.steering<0.)phase=1;
            if(phase==1){
                if(centerTick<0&&side*c.steering>0.)centerTick=n;
                // Use track-relative lateral motion, not the direction the nose points.
                const double outward=side*(c.u*std::sin(hd)+c.v*std::cos(hd));
                const double inwardYaw=-side*c.r*deg;
                const int held=centerTick<0?0:n-centerTick;
                const double yawRelease=18.+8.*std::clamp(outward,0.,1.5);
                const bool ready=reentryMode>=3
                    ?held>=18||(held>=3&&(inwardYaw<=yawRelease||side*d>=halfRoad+.75))
                    :held>=9;
                if(centerTick<0||!ready)steer=side;
                else{phase=2;key=-side;steer=-side;z.holdSteps=held;}
            }
        }
        previousHeading=hd;
        if(z.firstSteerTick<0&&steer!=0.)z.firstSteerTick=n-gravelTick;
        z.steerPeak=std::max(z.steerPeak,std::abs(steer));
        const double speed=c.u*3.6,yawRate=c.r*deg,forward=c.x,lateralPos=c.y,lateralSpeed=c.v;
        s.step({0.,brake,steer});
        if(s.gradualReentry&&s.reentry.returning)++z.rampSteps;
        z.distance+=std::hypot(c.x-forward,c.y-lateralPos);
        if(z.stopDistance<0.&&std::hypot(c.u,c.v)<.1)z.stopDistance=z.distance;
        if(trace)for(int j=0;j<4;++j){
            const auto& f=c.tireForces[j]; const auto& g=s.tireContacts[j];
            const double used=std::hypot(f.longitudinal,f.lateral);
            assert(used<=f.limit+1e-8);
            const double a=j<2?c.steering:0.;
            const double fx=std::cos(a)*f.longitudinal-std::sin(a)*f.lateral;
            const double fy=std::sin(a)*f.longitudinal+std::cos(a)*f.lateral;
            const double mz=Suspension::axle[j]*fy-Suspension::side[j]*fx;
            std::fprintf(trace,"%s,%d,%.9f,%.5f,%.5f,%.5f,%.3f,%.3f,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.8f,%.8f,%.8f\n",
                pulse?pulseNames[pulse->mode]:frontRelief?"front_relief":modulation?"modulated":!correct?"neutral":limit?"limit":"baseline",n,t,speed,hd*deg,yawRate,steer,c.steering*deg,j,g.mu,g.load,
                f.longitudinal,f.lateral,f.limit,f.limit>0.?100.*used/f.limit:0.,mz,forward,lateralPos,lateralSpeed);
        }
        z.finite=z.finite&&std::isfinite(c.yaw)&&std::isfinite(c.y)&&std::isfinite(c.u);
        assert(z.finite);
    }
    return z;
}
int main(int argc,char** argv){
    if(argc==2&&std::strcmp(argv[1],"--saturation-brake-matrix")==0){
        std::puts("relief,controller,kmh,side,brake,mode,delay,recovery,peak_yaw,excursion,stop_distance,pass");
        for(int speed:{60,80,100,120})for(int side:{-1,1})for(double brake:{.65,1.})
        for(int relief=0;relief<2;++relief){
            for(int mode=0;mode<3;++mode){
                const auto z=simulate(speed,side,brake,mode!=0,mode==2,false,nullptr,false,false,nullptr,0,std::nullopt,false,false,-1,relief!=0);
                const bool pass=z.recovery>=0.&&z.recovery<=2.5&&z.peakYaw<=25.&&z.excursion<=2.;
                std::printf("%d,%d,%d,%d,%.2f,%d,%d,%.6f,%.3f,%.3f,%.3f,%d\n",relief,0,speed,side,brake,mode,-1,z.recovery,z.peakYaw,z.excursion,z.stopDistance,int(pass));
            }
            for(int controller:{3,4})for(int delay:{25,27,29}){
                const auto z=simulate(speed,side,brake,true,true,false,nullptr,false,false,nullptr,controller,delay,false,false,-1,relief!=0);
                const bool pass=z.recovery>=0.&&z.recovery<=2.5&&z.peakYaw<=25.&&z.excursion<=2.;
                std::printf("%d,%d,%d,%d,%.2f,%d,%d,%.6f,%.3f,%.3f,%.3f,%d\n",relief,controller,speed,side,brake,2,delay,z.recovery,z.peakYaw,z.excursion,z.stopDistance,int(pass));
            }
        }
        return 0;
    }
    if(argc==2&&std::strcmp(argv[1],"--gravity-components-matrix")==0){
        std::puts("gravity_mode,controller,kmh,side,brake,mode,delay,recovery,peak_yaw,excursion,stop_distance,pass");
        for(int speed:{60,80,100,120})for(int side:{-1,1})for(double brake:{.65,1.})
        for(int gravity=0;gravity<4;++gravity){
            for(int mode=0;mode<3;++mode){
                const auto z=simulate(speed,side,brake,mode!=0,mode==2,false,nullptr,false,false,nullptr,0,std::nullopt,false,false,gravity);
                const bool pass=z.crossing>=0.&&z.recovery>=0.&&z.recovery<=2.5&&z.peakYaw<=25.&&z.excursion<=2.;
                std::printf("%d,%d,%d,%d,%.2f,%d,%d,%.6f,%.3f,%.3f,%.3f,%d\n",gravity,0,speed,side,brake,mode,-1,z.recovery,z.peakYaw,z.excursion,z.stopDistance,int(pass));
            }
            for(int controller:{3,4})for(int delay:{25,27,29}){
                const auto z=simulate(speed,side,brake,true,true,false,nullptr,false,false,nullptr,controller,delay,false,false,gravity);
                const bool pass=z.crossing>=0.&&z.recovery>=0.&&z.recovery<=2.5&&z.peakYaw<=25.&&z.excursion<=2.;
                std::printf("%d,%d,%d,%d,%.2f,%d,%d,%.6f,%.3f,%.3f,%.3f,%d\n",gravity,controller,speed,side,brake,2,delay,z.recovery,z.peakYaw,z.excursion,z.stopDistance,int(pass));
            }
        }
        return 0;
    }
    if(argc==2&&std::strcmp(argv[1],"--gravity-full-matrix")==0){
        std::puts("gravity,controller,kmh,side,brake,mode,delay,recovery,peak_yaw,excursion,stop_distance,pass");
        for(int speed:{60,80,100,120})for(int side:{-1,1})for(double brake:{.65,1.})
        for(int gravity=0;gravity<2;++gravity){
            for(int mode=0;mode<3;++mode){
                const auto z=simulate(speed,side,brake,mode!=0,mode==2,false,nullptr,false,false,nullptr,0,std::nullopt,false,gravity!=0);
                const bool pass=z.crossing>=0.&&z.recovery>=0.&&z.recovery<=2.5&&z.peakYaw<=25.&&z.excursion<=2.;
                std::printf("%d,%d,%d,%d,%.2f,%d,%d,%.6f,%.3f,%.3f,%.3f,%d\n",gravity,0,speed,side,brake,mode,-1,z.recovery,z.peakYaw,z.excursion,z.stopDistance,int(pass));
            }
            for(int controller:{3,4})for(int delay:{25,27,29}){
                const auto z=simulate(speed,side,brake,true,true,false,nullptr,false,false,nullptr,controller,delay,false,gravity!=0);
                const bool pass=z.crossing>=0.&&z.recovery>=0.&&z.recovery<=2.5&&z.peakYaw<=25.&&z.excursion<=2.;
                std::printf("%d,%d,%d,%d,%.2f,%d,%d,%.6f,%.3f,%.3f,%.3f,%d\n",gravity,controller,speed,side,brake,2,delay,z.recovery,z.peakYaw,z.excursion,z.stopDistance,int(pass));
            }
        }
        return 0;
    }
    if(argc==2&&std::strcmp(argv[1],"--normalized-load-matrix")==0){
        TireContacts test{{{5000.,1.},{0.,.57},{2500.,1.},{1000.,.57}}};
        Session::normalizeLoads(test);
        double total=0.;for(const auto& t:test)total+=t.load;
        assert(std::abs(total-Car::mass*9.81)<1e-8&&test[1].load==0.);
        TireContacts airborne{};Session::normalizeLoads(airborne);
        for(const auto& t:airborne)assert(t.load==0.);
        std::puts("normalized,variant,kmh,side,brake,delay,recovery,peak_yaw,excursion,stop_distance,pass");
        for(int speed:{60,80,100,120})for(int side:{-1,1})for(double brake:{.65,1.})
            for(int delay:{25,27,29})for(int variant:{3,4})for(int normalized=0;normalized<2;++normalized){
                const auto z=simulate(speed,side,brake,true,true,false,nullptr,false,false,nullptr,variant,delay,normalized!=0);
                const bool pass=z.recovery>=0.&&z.recovery<=2.5&&z.peakYaw<=25.&&z.excursion<=2.;
                std::printf("%d,%d,%d,%d,%.2f,%d,%.6f,%.3f,%.3f,%.3f,%d\n",normalized,variant,speed,side,brake,delay,z.recovery,z.peakYaw,z.excursion,z.stopDistance,int(pass));
            }
        return 0;
    }
    if(argc==2&&std::strcmp(argv[1],"--correction-timing-matrix")==0){
        std::puts("variant,kmh,side,brake,tick,recovery,peak_yaw,excursion,stop_distance,pass");
        for(int speed:{60,80,100,120})for(int side:{-1,1})for(double brake:{.65,1.})
            for(int delay:{25,27,29})for(int variant:{3,4}){
                const auto z=simulate(speed,side,brake,true,true,false,nullptr,false,false,nullptr,variant,delay);
                assert(z.firstSteerTick==delay);
                const bool pass=z.recovery>=0.&&z.recovery<=2.5&&z.peakYaw<=25.&&z.excursion<=2.;
                std::printf("%d,%d,%d,%.2f,%d,%.6f,%.3f,%.3f,%.3f,%d\n",variant,speed,side,brake,delay,z.recovery,z.peakYaw,z.excursion,z.stopDistance,int(pass));
            }
        return 0;
    }
    if(argc==2&&std::strcmp(argv[1],"--longitudinal-gravity-test")==0){
        std::puts("speed,side,brake,gravity,projection,tick,kmh,load_total");
        for(int speed:{60,80,100,120})for(int side:{-1,1})for(double brake:{.65,1.})
            for(int gravity=0;gravity<2;++gravity){
                Session s;s.wheelGripEnabled=true;s.longitudinalGravity=gravity;s.projectSlopeGravity=gravity;s.reset();
                auto& c=s.car;c.y=side*3.35;c.u=speed/3.6;c.yaw=side*5./deg;
                test::resetRollingSuspension(s);
                int first=-1;
                for(int n=0;n<150;++n){
                    int stones=0;for(int j=0;j<4;++j){auto p=Suspension::contactPosition(c,j);stones+=grip(p[0],p[1])<1.;}
                    if(stones&&first<0)first=n;
                    if(first>=0&&n-first<=30){
                        auto contacts=s.suspension.contacts(c);double total=0.;for(auto x:contacts)total+=x.load;
                        std::printf("%d,%d,%.2f,%d,%d,%d,%.6f,%.6f\n",speed,side,brake,gravity,gravity,n-first,c.u*3.6,total);
                    }
                    if(first>=0&&n-first>=30)break;
                    s.step({0.,brake,0.});
                }
            }
        return 0;
    }
    if(argc==2&&std::strcmp(argv[1],"--slope-gravity-loads")==0){
        std::puts("projection,kmh,side,brake,tick,wheel,load_n,mu");
        for(int projected=0;projected<2;++projected)
        for(int speed:{60,80,100,120})for(int side:{-1,1})for(double brake:{.65,1.}){
            Session s;s.wheelGripEnabled=true;s.projectSlopeGravity=projected!=0;s.reset();
            auto& c=s.car;c.y=side*3.35;c.u=speed/3.6;c.yaw=side*5./deg;
            test::resetRollingSuspension(s);
            int first=-1;
            for(int n=0;n<150;++n){
                int stones=0;
                for(int j=0;j<4;++j){const auto p=Suspension::contactPosition(c,j);stones+=grip(p[0],p[1])<1.;}
                if(stones&&first<0)first=n;
                if(first>=0&&n-first<=30){
                    const auto contacts=s.suspension.contacts(c);
                    for(int j=0;j<4;++j)std::printf("%d,%d,%d,%.2f,%d,%d,%.6f,%.2f\n",projected,speed,side,brake,n-first,j,contacts[j].load,contacts[j].mu);
                }
                if(first>=0&&n-first>=30)break;
                s.step({0.,brake,0.});
            }
            assert(first>=0);
        }
        return 0;
    }
    if(argc==2&&std::strcmp(argv[1],"--load-first-250")==0){
        std::puts("kmh,side,brake,tick,elapsed_ms,wheel,load_n,mu");
        for(int speed:{60,80,100,120})for(int side:{-1,1})for(double brake:{.65,1.}){
            Session s;s.wheelGripEnabled=true;s.reset();
            auto& c=s.car;c.y=side*3.35;c.u=speed/3.6;c.yaw=side*5./deg;
            test::resetRollingSuspension(s);
            int first=-1;
            for(int n=0;n<150;++n){
                int stones=0;
                for(int j=0;j<4;++j){const auto p=Suspension::contactPosition(c,j);stones+=grip(p[0],p[1])<1.;}
                if(stones&&first<0)first=n;
                if(first>=0&&n-first<=30){
                    const auto contacts=s.suspension.contacts(c);
                    for(int j=0;j<4;++j)std::printf("%d,%d,%.2f,%d,%.6f,%d,%.6f,%.2f\n",speed,side,brake,n-first,(n-first)*Car::dt*1000.,j,contacts[j].load,contacts[j].mu);
                }
                if(first>=0&&n-first>=30)break;
                s.step({0.,brake,0.});
            }
            assert(first>=0);
        }
        return 0;
    }
    const bool denseTiming=argc==2&&std::strcmp(argv[1],"--correction-timing-sweep-80")==0;
    if(denseTiming||(argc==2&&std::strcmp(argv[1],"--correction-timing-80")==0)){
        std::puts("variant,offset_ms,first_steer_tick,recovery_s,peak_yaw_deg,excursion_m,stop_distance_m,pass");
        const auto reference=simulate(80,1,1.,true,true,false,nullptr,false,false,nullptr,4);
        assert(reference.firstSteerTick>=3);
        for(int variant:{3,4})for(int shift=denseTiming?-6:-3;shift<=(denseTiming?6:3);shift+=denseTiming?1:3){
            const int delay=reference.firstSteerTick+shift;
            const auto z=simulate(80,1,1.,true,true,false,nullptr,false,false,nullptr,variant,delay);
            assert(z.firstSteerTick==delay);
            if(variant==4&&shift==0)assert(z.recovery==reference.recovery&&z.peakYaw==reference.peakYaw);
            const bool pass=z.recovery>=0.&&z.recovery<=2.5&&z.peakYaw<=25.&&z.excursion<=2.;
            std::printf("%d,%.6f,%d,%.6f,%.3f,%.3f,%.3f,%d\n",variant,shift*Car::dt*1000.,z.firstSteerTick,z.recovery,z.peakYaw,z.excursion,z.stopDistance,int(pass));
        }
        return 0;
    }
    if(argc==3&&std::strcmp(argv[1],"--trace-pulses")==0){
        auto* f=std::fopen(argv[2],"w");if(!f)return 2;
        std::fputs("run,tick,time_s,kmh,heading_error_deg,yaw_rate_deg_s,input,steering_deg,wheel,mu,load_n,fx_n,fy_n,limit_n,used_pct,yaw_moment_nm,x_m,y_m,v_m_s\n",f);
        PulseReplay pulse;
        for(;pulse.mode<10;++pulse.mode){
            pulse.firstCenter=-1;
            const auto z=simulate(100,-1,1.,true,true,false,f,false,false,&pulse);
            assert(pulse.touch>=0);
            if(pulse.mode>=6)assert(pulse.firstCenter>pulse.touch+68);
            std::printf("%s peak %.3f excursion %.3f recovery %.3f\n",pulseNames[pulse.mode],z.peakYaw,z.excursion,z.recovery);
        }
        return std::fclose(f)==0?0:2;
    }
    if(argc==3&&std::strcmp(argv[1],"--trace-left100")==0){
        auto* f=std::fopen(argv[2],"w");if(!f)return 2;
        std::fputs("run,tick,time_s,kmh,heading_error_deg,yaw_rate_deg_s,input,steering_deg,wheel,mu,load_n,fx_n,fy_n,limit_n,used_pct,yaw_moment_nm,x_m,y_m,v_m_s\n",f);
        simulate(100,-1,1.,false,false,false,f);
        simulate(100,-1,1.,true,true,false,f);
        simulate(100,-1,1.,true,true,true,f);
        simulate(100,-1,1.,true,true,false,f,true);
        simulate(100,-1,1.,true,true,false,f,false,true);
        return std::fclose(f)==0?0:2;
    }
    const bool adaptiveMatrix=argc==2&&std::strcmp(argv[1],"--adaptive-reentry-matrix")==0;
    if(adaptiveMatrix||(argc==2&&std::strcmp(argv[1],"--reentry-matrix")==0)){
        assert(SteerReentry::yawGain(0.)==1. && SteerReentry::yawGain(-1.)==1.);
        assert(std::abs(SteerReentry::yawGain(45./deg)-.35)<1e-12);
        assert(SteerReentry::yawGain(20./deg)>SteerReentry::yawGain(35./deg));
        for(int sign:{-1,1}){
            SteerReentry ramp;
            const double origin=-.14*sign,target=.24*sign;
            assert(ramp.step(sign,0.,target,true,false)==target);
            assert(ramp.step(sign,0.,target,true,true)==target);
            assert(ramp.step(-sign,origin,-target,true,true)==-target);
            Car eased,abrupt;eased.u=abrupt.u=80./3.6;eased.steering=abrupt.steering=origin;
            for(int n=1;n<=SteerReentry::rampTicks;++n){
                const double t=n/double(SteerReentry::rampTicks),before=eased.steering;
                const double desired=ramp.step(sign,before,target,true,true);
                assert(std::abs(desired-(origin+(target-origin)*t*t*(3.-2.*t)))<1e-12);
                eased.step({0.,0.,double(sign)},1.,nullptr,desired);
                abrupt.step({0.,0.,double(sign)},1.,nullptr,target);
                assert(std::abs(eased.steering-before)<=1.8*Car::dt+1e-12);
                if(n==1)assert(std::abs(eased.steering-origin)<std::abs(abrupt.steering-origin));
            }
            assert(ramp.step(sign,0.,target,true,true)==target);
            assert(ramp.step(-sign,0.,-target,false,true)==-target);
        }
        std::printf("variant,kmh,side,brake,mode,recovery,peak_yaw,excursion,distance,stop_distance,pass,ramp_steps%s\n",adaptiveMatrix?",hold_steps":"");
        for(int speed:{60,80,100,120})for(int side:{-1,1})for(double brake:{.65,1.})for(int mode=0;mode<3;++mode)for(int variant=0;variant<(adaptiveMatrix?5:3);++variant){
            const auto z=simulate(speed,side,brake,mode!=0,mode==2,false,nullptr,false,false,nullptr,variant);
            const bool pass=z.crossing>=0.&&z.recovery>=0.&&z.recovery<=2.5&&z.peakYaw<=25.&&z.excursion<=2.;
            std::printf("%d,%d,%d,%.2f,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%d",variant,speed,side,brake,mode,z.recovery,z.peakYaw,z.excursion,z.distance,z.stopDistance,int(pass),z.rampSteps);
            if(adaptiveMatrix)std::printf(",%d",z.holdSteps);
            std::putchar('\n');
        }
        return 0;
    }
    const bool frontRelief=argc==2&&std::strcmp(argv[1],"--front-relief")==0;
    const bool modulation=argc==2&&std::strcmp(argv[1],"--modulated")==0;
    const bool limit=argc==1;
    TireContacts gravel{}, asphalt{};gravel.fill({3500.,.57});asphalt.fill({3500.,1.});
    Car slow,normal,clean;slow.u=normal.u=clean.u=100./3.6;
    slow.gravelSteerLimit=clean.gravelSteerLimit=true;
    slow.step({0.,1.,1.},.57,&gravel);normal.step({0.,1.,1.},.57,&gravel);clean.step({0.,1.,1.},1.,&asphalt);
    assert(std::abs(slow.steering-.55*normal.steering)<1e-12 && clean.steering==normal.steering);
    std::puts("kmh,side,brake,mode,crossing,recovery,peak_yaw,excursion,steer_peak,kmh_at_confirmation,pass");
    for(int speed:{60,80,100,120})for(int side:{-1,1})for(double brake:{.65,1.})for(int mode=0;mode<3;++mode){
        const auto z=simulate(speed,side,brake,mode!=0,mode==2,limit,nullptr,modulation,frontRelief);
        const bool pass=z.crossing>=0.&&z.recovery>=0.&&z.recovery<=2.5&&z.peakYaw<=25.&&z.excursion<=2.;
        std::printf("%d,%d,%.2f,%d,%.3f,%.3f,%.2f,%.2f,%.2f,%.1f,%d\n",speed,side,brake,mode,z.crossing,z.recovery,z.peakYaw,z.excursion,z.steerPeak,z.speedAtReturn,int(pass));
    }
}
