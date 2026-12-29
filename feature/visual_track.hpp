#pragma once
#include "../track.hpp"
#include "terrain-chunks.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace walriderz {
enum class VisualTrackDetail { Low, Medium, High };
struct VisualTrackMesh {
    std::vector<Vertex> vertices;
    std::vector<TerrainChunk<Vertex>> chunks;
    std::size_t originalTriangles{};
};
inline VisualTrackMesh makeVisualTrack(VisualTrackDetail detail = VisualTrackDetail::Low) {
    VisualTrackMesh result;
    const auto original=makeTrack();
    result.originalTriangles=original.size()/3;
    if(original.empty())return result;
    double start=original.front().z,end=original.front().z;
    for(const auto& v:original){start=std::min(start,double(v.z));end=std::max(end,double(v.z));}
    if(!(end>start))return result;
    const double targetStep=detail==VisualTrackDetail::High?1.0:detail==VisualTrackDetail::Medium?2.0:4.0;
    const int sections=std::max(1,int(std::ceil((end-start)/targetStep)));
    const double step=(end-start)/double(sections);
    result.vertices.reserve(std::size_t(sections)*18u*6u);
    const auto vertex=[](double s,double lateral,float r,float g,float b,double lift)->Vertex {
        return Vertex{float(center(s)+lateral),float(elevation(s,lateral)+lift),float(s),r,g,b};
    };
    const auto strip=[&](double s0,double s1,double l0,double r0,double l1,double r1,
                         float red,float green,float blue,double lift=0.) {
        if(r0<=l0||r1<=l1)return;
        const auto a=vertex(s0,l0,red,green,blue,lift);
        const auto b=vertex(s0,r0,red,green,blue,lift);
        const auto c=vertex(s1,l1,red,green,blue,lift);
        const auto d=vertex(s1,r1,red,green,blue,lift);
        result.vertices.insert(result.vertices.end(),{a,c,b,b,c,d});
    };
    const double h=double(halfRoad);
    const double gravelOuter=std::max(9.0,h+2.0);
    const double terrainOuter=20.0;
    const double curbWidth=std::min(.48,h*.20);
    const double lineWidth=.07;
    for(int k=0;k<sections;++k){
        const double s0=start+double(k)*step;
        const double s1=k+1==sections?end:start+double(k+1)*step;
        // Terreno izquierdo, tres franjas.
        strip(s0,s1,-terrainOuter,-16.,-terrainOuter,-16.,.25f,.32f,.21f);
        strip(s0,s1,-16.,-12.,-16.,-12.,.25f,.32f,.21f);
        strip(s0,s1,-12.,-gravelOuter,-12.,-gravelOuter,.25f,.32f,.21f);
        // Terreno derecho, tres franjas.
        strip(s0,s1,gravelOuter,12.,gravelOuter,12.,.25f,.32f,.21f);
        strip(s0,s1,12.,16.,12.,16.,.25f,.32f,.21f);
        strip(s0,s1,16.,terrainOuter,16.,terrainOuter,.25f,.32f,.21f);
        // Grava.
        strip(s0,s1,-gravelOuter,-h,-gravelOuter,-h,.54f,.44f,.29f);
        strip(s0,s1,h,gravelOuter,h,gravelOuter,.54f,.44f,.29f);
        // Asfalto.
        strip(s0,s1,-h,0.,-h,0.,.15f,.17f,.19f);
        strip(s0,s1,0.,h,0.,h,.15f,.17f,.19f);
        // Bordillos.
        const double middle=(s0+s1)*.5;
        const bool redSection=(static_cast<int>(std::floor(middle/4.0))&1)==0;
        const float curbRed=redSection?.88f:.93f;
        const float curbGreen=redSection?.16f:.91f;
        const float curbBlue=redSection?.12f:.84f;
        strip(s0,s1,-h,-h+curbWidth,-h,-h+curbWidth,curbRed,curbGreen,curbBlue,.016);
        strip(s0,s1,h-curbWidth,h,h-curbWidth,h,curbRed,curbGreen,curbBlue,.016);
        // Lineas interiores claras.
        strip(s0,s1,-h+curbWidth,-h+curbWidth+lineWidth,-h+curbWidth,-h+curbWidth+lineWidth,.94f,.92f,.80f,.019);
        strip(s0,s1,h-curbWidth-lineWidth,h-curbWidth,h-curbWidth-lineWidth,h-curbWidth,.94f,.92f,.80f,.019);
    }
    // Marcas centrales amarillas discontinuas: solo geometria visual.
    // Se generan despues del asfalto para mantener su posicion ligeramente elevada.
    // Un patron 4 m pintados / 8 m sin pintar, independiente de la calidad visual.
    constexpr double dashPeriod=12.0;
    constexpr double dashLength=4.0;
    constexpr double dashHalfWidth=.065;
    constexpr double dashLift=.026;
    const long long first=static_cast<long long>(std::floor(start/dashPeriod));
    const long long last=static_cast<long long>(std::floor(end/dashPeriod));
    for(long long dash=first;dash<=last;++dash){
        const double a=std::max(start,double(dash)*dashPeriod);
        const double b=std::min(end,double(dash)*dashPeriod+dashLength);
        if(!(b>a))continue;
        const int pieces=std::max(1,int(std::ceil((b-a)/targetStep)));
        for(int j=0;j<pieces;++j){
            const double s0=a+(b-a)*double(j)/pieces;
            const double s1=a+(b-a)*double(j+1)/pieces;
            strip(s0,s1,-dashHalfWidth,dashHalfWidth,-dashHalfWidth,dashHalfWidth,
                  .98f,.72f,.08f,dashLift);
        }
    }
    result.chunks=partitionTerrain(result.vertices,64.0f);
    return result;
}
} // namespace walriderz
