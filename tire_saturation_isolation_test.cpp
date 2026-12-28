#include "rolling_test_setup.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>
using namespace walriderz;
int main(){
 std::puts("speed_kmh,side,brake,configuration,tick,time_ms,wheel,mu,load_n,limit_n,fx_n,fy_n,used_pct,saturated");
 for(int speed:{60,80,100,120})for(int side:{-1,1})for(double brake:{.65,1.})for(int mode=0;mode<4;++mode){
  Session s;s.wheelGripEnabled=true;s.longitudinalGravity=(mode&1)!=0;s.projectSlopeGravity=(mode&2)!=0;s.reset();
  auto& c=s.car;c.y=side*3.35;c.u=speed/3.6;c.yaw=side*5.*3.14159265358979323846/180.;
  test::resetRollingSuspension(s);assert(!s.normalizeTireLoad);
  int first=-1;
  for(int n=0;n<180;++n){
   int stones=0;for(int j=0;j<4;++j){const auto p=Suspension::contactPosition(c,j);stones+=grip(p[0],p[1])<1.;}
   if(stones&&first<0)first=n;
   s.step({0.,brake,0.});
   if(first>=0&&n-first<30){
    for(int j=0;j<4;++j){
     const auto contact=s.tireContacts[j];const auto f=c.tireForces[j];
     const double used=f.limit>0.?100.*std::hypot(f.longitudinal,f.lateral)/f.limit:0.;
     assert(std::isfinite(used)&&used<=100.0000001);
     std::printf("%d,%d,%.2f,%d,%d,%.6f,%d,%.3f,%.9f,%.9f,%.9f,%.9f,%.6f,%d\n",speed,side,brake,mode,n-first,(n-first)*Car::dt*1000.,j,contact.mu,contact.load,f.limit,f.longitudinal,f.lateral,used,int(used>=99.9));
    }
   }
   if(first>=0&&n-first>=29)break;
  }
  assert(first>=0);
 }
}
