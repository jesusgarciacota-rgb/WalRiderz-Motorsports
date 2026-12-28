#include "rolling_test_setup.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>
using namespace walriderz;
int main(){
 std::puts("speed_kmh,side,brake,configuration,tick,time_ms,u_before_m_s,u_after_m_s,ax_m_s2,grade,gravity_ax_m_s2,non_gravity_ax_m_s2,load_total_n");
 for(int speed:{60,80,100,120})for(int side:{-1,1})for(double brake:{.65,1.})for(int mode=0;mode<4;++mode){
  Session s;s.wheelGripEnabled=true;s.longitudinalGravity=(mode&1)!=0;s.projectSlopeGravity=(mode&2)!=0;s.reset();
  auto& c=s.car;c.y=side*3.35;c.u=speed/3.6;c.yaw=side*5.*3.14159265358979323846/180.;
  test::resetRollingSuspension(s);assert(!s.normalizeTireLoad);
  int first=-1;
  for(int n=0;n<180;++n){
   int stones=0;for(int j=0;j<4;++j){const auto p=Suspension::contactPosition(c,j);stones+=grip(p[0],p[1])<1.;}
   if(stones&&first<0)first=n;
   const double before=c.u;
   const double grade=(elevation(c.x+.05,c.y-center(c.x))-elevation(c.x-.05,c.y-center(c.x)))/.1;
   const double gax=s.longitudinalGravity?-9.81*std::sin(std::atan(grade)):0.;
   double load=0.;for(const auto& t:s.suspension.contacts(c))load+=t.load;
   s.step({0.,brake,0.});
   if(first>=0&&n-first<30){
    const double ax=(c.u-before)/Car::dt;
    std::printf("%d,%d,%.2f,%d,%d,%.6f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.6f\n",speed,side,brake,mode,n-first,(n-first)*Car::dt*1000.,before,c.u,ax,grade,gax,ax-gax,load);
   }
   if(first>=0&&n-first>=29)break;
  }
  assert(first>=0);
 }
}
