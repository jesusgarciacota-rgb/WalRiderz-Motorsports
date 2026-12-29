#include "visual_track.hpp"
#include "chunk_identity_test.hpp"
#include <cmath>
#include <cstddef>
#include <iostream>
#include <map>
#include <stdexcept>

int main(){
    using namespace walriderz;
    for(const auto quality:{VisualTrackDetail::Low,VisualTrackDetail::Medium,VisualTrackDetail::High}){
        const auto mesh=makeVisualTrack(quality);
        if (!identity_test::identical(mesh.vertices, mesh.chunks))
            throw std::runtime_error("chunk triangle identity mismatch");
        std::cout << "PASS triangle identity quality=" << int(quality) << '\\n';
        if(mesh.vertices.empty()||mesh.vertices.size()%3)throw std::runtime_error("mesh invalid");
        std::size_t count=0,yellow=0;
        std::map<ChunkKey,std::size_t> keys;
        for(const auto& chunk:mesh.chunks){
            if(chunk.triangles.empty()||chunk.triangles.size()%3)throw std::runtime_error("chunk invalid");
            if(++keys[chunk.key]!=1)throw std::runtime_error("duplicate chunk key");
            for(std::size_t i=0;i<chunk.triangles.size();i+=3){
                const auto& a=chunk.triangles[i];const auto& b=chunk.triangles[i+1];const auto& c=chunk.triangles[i+2];
                for(const auto* v:{&a,&b,&c}){
                    if(!std::isfinite(v->x)||!std::isfinite(v->y)||!std::isfinite(v->z))throw std::runtime_error("nonfinite vertex");
                    if(v->x<chunk.minX-1.e-3f||v->x>chunk.maxX+1.e-3f||v->z<chunk.minZ-1.e-3f||v->z>chunk.maxZ+1.e-3f)throw std::runtime_error("invalid bounds");
                }
                const float x=(a.x+b.x+c.x)/3.f,z=(a.z+b.z+c.z)/3.f;
                const ChunkKey expected{int(std::floor(x/64.f)),int(std::floor(z/64.f))};
                if(expected.x!=chunk.key.x||expected.z!=chunk.key.z)throw std::runtime_error("wrong chunk key");
                if(a.r>.97f&&a.g>.70f&&a.g<.75f&&a.b<.1f)++yellow;
            }
            count+=chunk.triangles.size();
        }
        if(count!=mesh.vertices.size())throw std::runtime_error("missing triangles");
        if(!yellow)throw std::runtime_error("missing yellow center markings");
        std::cout<<"PASS chunks quality="<<int(quality)<<" chunks="<<mesh.chunks.size()
                 <<" triangles="<<count/3<<" yellow_triangles="<<yellow<<" chunk_size=64m\n";
    }
    return 0;
}
