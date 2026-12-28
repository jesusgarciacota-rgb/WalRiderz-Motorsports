#include "rolling_test_setup.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>
using namespace walriderz;
int main(){
    std::puts("speed_kmh,side,brake,step,grade,gravity_nm,braking_nm,combined_nm,projected_vertical_n,baseline_vertical_n");
    for(int speed:{60,80,100,120})for(int side:{-1,1})for(double brake:{.65,1.}){
        Session baseline,projected;
        for(Session* s:{&baseline,&projected}){
            s->wheelGripEnabled=true;s->projectSlopeGravity=(s==&projected);
            s->reset();s->car.y=side*3.35;s->car.u=speed/3.6;
            s->car.yaw=side*5.*3.14159265358979323846/180.;
            test::resetRollingSuspension(*s);
            assert(!s->normalizeTireLoad);
        }
        int first=-1;
        for(int n=0;n<150;++n){
            const Car& c=baseline.car;
            int stones=0;
            for(int j=0;j<4;++j){auto p=Suspension::contactPosition(c,j);stones+=grip(p[0],p[1])<1.;}
            if(stones&&first<0)first=n;
            const double beforeU=c.u,beforeV=c.v;
            baseline.step({0.,brake,0.});projected.step({0.,brake,0.});
            if(first>=0&&n-first<=30){
                const Car& now=baseline.car;
                const double grade=(elevation(now.x+.05,now.y-center(now.x))-elevation(now.x-.05,now.y-center(now.x)))/.1;
                const double theta=std::atan(grade);
                const double ax=(now.u-beforeU)/Car::dt-now.r*now.v;
                const double brakeMoment=Suspension::mass*Suspension::cg*std::clamp(ax,-15.,15.);
                const double gravityMoment=-Suspension::mass*Suspension::cg*Suspension::gravity*std::sin(theta);
                const double combined=Suspension::mass*Suspension::cg*std::clamp(ax-Suspension::gravity*std::sin(theta),-15.,15.);
                const double projectedNormal=Suspension::mass*Suspension::gravity*std::cos(theta);
                const double baselineNormal=Suspension::mass*Suspension::gravity;
                assert(std::isfinite(combined)&&std::isfinite(beforeV));
                std::printf("%d,%d,%.2f,%d,%.8f,%.6f,%.6f,%.6f,%.6f,%.6f\n",speed,side,brake,n-first,grade,gravityMoment,brakeMoment,combined,projectedNormal,baselineNormal);
            }
            if(first>=0&&n-first>=30)break;
        }
        assert(first>=0);
    }
}
