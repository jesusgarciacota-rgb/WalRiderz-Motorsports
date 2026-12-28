#pragma once
#include "../track.hpp"
#include "terrain_chunks.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

// Visual-only replacement for makeTrack(). Never changes physical geometry.
namespace walriderz {
enum class VisualTrackDetail { Low, Medium, High };
struct VisualTrackMesh {
    std::vector<Vertex> vertices;
    std::vector<TerrainChunk<Vertex>> chunks;
    std::size_t originalTriangles{};
};

inline VisualTrackMesh makeVisualTrack(VisualTrackDetail detail=VisualTrackDetail::Low) {
    const auto original=makeTrack();
    VisualTrackMesh result;
    result.originalTriangles=original.size()/3;
    if(original.empty())return result;
    float minS=original.front().z,maxS=original.front().z;
    for(const auto& v:original){minS=std::min(minS,v.z);maxS=std::max(maxS,v.z);}
    const double step=detail==VisualTrackDetail::High?2.0:
                      detail==VisualTrackDetail::Medium?4.0:8.0;
    const int sections=std::max(1,int(std::ceil((maxS-minS)/step)));
    result.vertices.reserve(std::size_t(sections)*16u*6u);
    const auto pointAt=[](double s,double d,float red,float green,float blue,double lift){
        return Vertex{float(center(s)+d),float(elevation(s,d)+lift),float(s),red,green,blue};
    };
    const auto band=[&](double s0,double s1,double l,double r,
                        float red,float green,float blue,double lift=0.) {
        const auto a=pointAt(s0,l,red,green,blue,lift);
        const auto b=pointAt(s0,r,red,green,blue,lift);
        const auto c=pointAt(s1,l,red,green,blue,lift);
        const auto d=pointAt(s1,r,red,green,blue,lift);
        result.vertices.insert(result.vertices.end(),{a,c,b,b,c,d});
    };
    // Graded edges are sampled from the same grip() used by the vehicle.
    // On each side the gravel boundary is searched in world lateral coordinates.
    for(int k=0;k<sections;++k){
        const double s0=minS+k*step,s1=std::min(double(maxS),s0+step);
        const double sm=(s0+s1)*.5;
        const auto gravelEdge=[&](int sign){
            const double base=center(sm);
            double boundary=double(halfRoad);
            const double asphaltMu=grip(sm,base);
            for(double d=halfRoad;d<30.;d+=.25){
                if(grip(sm,base+sign*d)<asphaltMu-0.01){boundary=d;break;}
            }
            return std::min(9.0,boundary);
        };
        const double left=gravelEdge(-1),right=gravelEdge(1);
        // Terrain, gravel, asphalt, curbs and edge lines (16 strips).
        band(s0,s1,-left,-halfRoad,.38f,.39f,.33f);
        band(s0,s1,halfRoad,right,.38f,.39f,.33f);
        band(s0,s1,-30.,-9.,.23f,.29f,.20f);
        band(s0,s1,9.,30.,.24f,.30f,.20f);
        band(s0,s1,-9.,-left,.55f,.47f,.33f);
        band(s0,s1,right,9.,.55f,.47f,.33f);
        band(s0,s1,-halfRoad,-halfRoad+.25,.65f,.65f,.62f);
        band(s0,s1,-halfRoad+.25,-halfRoad+.50,.83f,.25f,.19f,.007);
        band(s0,s1,-halfRoad+.50,-halfRoad+.75,.93f,.90f,.82f,.007);
        band(s0,s1,-halfRoad+.75,0.,.16f,.18f,.20f);
        band(s0,s1,0.,halfRoad-.75,.16f,.18f,.20f);
        band(s0,s1,halfRoad-.75,halfRoad-.50,.93f,.90f,.82f,.007);
        band(s0,s1,halfRoad-.50,halfRoad-.25,.83f,.25f,.19f,.007);
        band(s0,s1,halfRoad-.25,halfRoad,.65f,.65f,.62f);
        band(s0,s1,-halfRoad+.05,-halfRoad+.12,.94f,.93f,.82f,.015);
        band(s0,s1,halfRoad-.12,halfRoad-.05,.94f,.93f,.82f,.015);
    }
    result.chunks=partitionTerrain(result.vertices,64.f);
    return result;
}
}
