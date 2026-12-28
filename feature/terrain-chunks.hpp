#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <stdexcept>
#include <utility>
#include <vector>

// Geometry-only chunk partition. No physics, GPU API, or global state.
namespace walriderz {
enum class TerrainQuality { Off, Low, Medium, High };
struct ChunkKey { int x{}, z{}; bool operator<(const ChunkKey& o) const {
    return x!=o.x?x<o.x:z<o.z;
} };
template<class VertexT> struct TerrainChunk {
    ChunkKey key;
    std::vector<VertexT> triangles;
    float minX{},maxX{},minZ{},maxZ{};
};
template<class VertexT> std::vector<TerrainChunk<VertexT>> partitionTerrain(
    const std::vector<VertexT>& mesh, float chunkSize=64.f) {
    if(!(chunkSize>0.f)||!std::isfinite(chunkSize))throw std::invalid_argument("chunkSize");
    if(mesh.size()%3)throw std::invalid_argument("triangle list required");
    std::map<ChunkKey,TerrainChunk<VertexT>> chunks;
    for(std::size_t i=0;i<mesh.size();i+=3){
        const auto& a=mesh[i];const auto& b=mesh[i+1];const auto& c=mesh[i+2];
        if(!std::isfinite(a.x)||!std::isfinite(a.z)||!std::isfinite(b.x)||
           !std::isfinite(b.z)||!std::isfinite(c.x)||!std::isfinite(c.z))
            throw std::invalid_argument("nonfinite coordinate");
        const float x=(a.x+b.x+c.x)/3.f,z=(a.z+b.z+c.z)/3.f;
        const ChunkKey key{int(std::floor(x/chunkSize)),int(std::floor(z/chunkSize))};
        auto& chunk=chunks[key];chunk.key=key;
        if(chunk.triangles.empty()){
            chunk.minX=chunk.maxX=a.x;chunk.minZ=chunk.maxZ=a.z;
        }
        for(const auto* v:{&a,&b,&c}){
            chunk.minX=std::min(chunk.minX,v->x);chunk.maxX=std::max(chunk.maxX,v->x);
            chunk.minZ=std::min(chunk.minZ,v->z);chunk.maxZ=std::max(chunk.maxZ,v->z);
            chunk.triangles.push_back(*v);
        }
    }
    std::vector<TerrainChunk<VertexT>> out;
    out.reserve(chunks.size());
    for(auto& kv:chunks)out.push_back(std::move(kv.second));
    return out;
}
// CPU-side coarse visibility test. A renderer may additionally frustum-cull.
template<class V> bool chunkWithinRange(const TerrainChunk<V>& c,
                                         float cameraX,float cameraZ,float range){
    if(!(range>=0.f)||!std::isfinite(range))return false;
    const float dx=std::max({c.minX-cameraX,0.f,cameraX-c.maxX});
    const float dz=std::max({c.minZ-cameraZ,0.f,cameraZ-c.maxZ});
    return dx*dx+dz*dz<=range*range;
}
}
