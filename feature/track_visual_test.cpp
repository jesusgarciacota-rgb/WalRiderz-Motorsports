#include "visual_track.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>
int main(){
    using namespace walriderz;
    for(auto q:{VisualTrackDetail::Low,VisualTrackDetail::Medium,VisualTrackDetail::High}){
        const auto mesh=makeVisualTrack(q);
        assert(mesh.vertices.size()%3==0);
        for(const auto& v:mesh.vertices)assert(std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z));
        std::printf("detail=%d before=%zu after=%zu\n",int(q),mesh.originalTriangles,mesh.vertices.size()/3);
    }
}
