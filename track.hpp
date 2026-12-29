#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

namespace walriderz {
constexpr double finish=2000., halfRoad=4.5;
inline double center(double s){return 48.*std::sin(s/103.)-48.*s/103.*std::exp(-s*s/9000.)+25.*(std::cos(s/270.)-1.);}
inline double heading(double s){return std::atan2(center(s+.05)-center(s-.05),.1);}
inline double height(double s){return 9.*std::sin(s/178.)+3.*std::sin(s/62.);}
inline double bank(double s){return std::clamp((center(s+1.)+center(s-1.)-2.*center(s))*17.,-.10,.10);}
// Cross sections are parameterized in global forward/lateral coordinates.
inline double elevation(double s,double lateral){
    const double edge=std::clamp(lateral,-halfRoad,halfRoad);
    const double off=lateral-edge;
    return height(s)+edge*bank(s)+off*(.10+.09*std::sin(s/91.))*(1-std::exp(-std::abs(off)/4.));
}
inline double grip(double s,double y){return std::abs(y-center(s))<=halfRoad?1.0:.57;}
struct Vertex {float x,y,z,r,g,b;};
inline Vertex point(double s,double d,float r,float g,float b,double lift=0){return {float(center(s)+d),float(elevation(s,d)+lift),float(s),r,g,b};}
inline std::vector<Vertex> makeTrack(){
    std::vector<Vertex> mesh;
    auto strip = [&](double s, double e, double l, double r,
                     float a, float b, float c, double lift=0.0) {
        const auto p=point(s,l,a,b,c,lift), q=point(s,r,a,b,c,lift), t=point(e,l,a,b,c,lift), u=point(e,r,a,b,c,lift);
        mesh.insert(mesh.end(),{p,t,q,q,t,u});
    };
    for(int i=-10;i<510;++i){
        double s=4.*i,e=s+4.;
        strip(s,e,-160,-9,.25f,.29f,.18f); strip(s,e,9,160,.30f,.32f,.18f);
        strip(s,e,-9,-halfRoad,.52f,.42f,.28f); strip(s,e,halfRoad,9,.52f,.42f,.28f);
        const float a=.13f+.008f*std::sin(i*.95);
        strip(s,e,-halfRoad,0,a,a+.015f,a+.03f); strip(s,e,0,halfRoad,a,a+.015f,a+.03f);
        strip(s,e,-4.30,-4.21,.86f,.85f,.74f,.016); strip(s,e,4.21,4.30,.86f,.85f,.74f,.016);
        if(i%3==0)strip(s,e,-.06,.06,.94f,.69f,.24f,.019);
    }
    for(int i=0;i<12;++i) strip(finish,finish+1,-halfRoad+.75*i,-halfRoad+.75*(i+1),i%2?.85f:.08f,i%2?.85f:.08f,i%2?.85f:.08f,.03);
    return mesh;
}
}
