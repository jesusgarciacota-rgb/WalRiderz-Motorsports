#pragma once
#include "chunk_identity_test.hpp"
#include "terrain-chunks.hpp"
#include <array>
#include <cstddef>
#include <map>
#include <stdexcept>
#include <vector>
namespace walriderz { namespace chunk_trace_test {
template<class V> struct TriangleTrace {
    std::size_t triangleIndex{}; ChunkKey key{}; std::size_t localTriangleIndex{};
    std::array<V,3> vertices{};
};
template<class V> ChunkKey keyFor(const V& a,const V& b,const V& c,float size=64.f) {
    const float x=(a.x+b.x+c.x)/3.f,z=(a.z+b.z+c.z)/3.f;
    return ChunkKey{int(std::floor(x/size)),int(std::floor(z/size))};
}
template<class V,class Range>
std::vector<TriangleTrace<V>> buildTrace(const std::vector<V>& original,const Range& chunks,float size=64.f) {
    if(original.size()%3||!(size>0.f))throw std::runtime_error("invalid trace input");
    std::map<ChunkKey,std::vector<std::size_t>> byKey;
    for(std::size_t i=0;i<original.size();i+=3)byKey[keyFor(original[i],original[i+1],original[i+2],size)].push_back(i/3);
    std::map<ChunkKey,std::size_t> consumed,local;
    std::vector<TriangleTrace<V>> out;out.reserve(original.size()/3);
    for(const auto& chunk:chunks) {
        if(chunk.triangles.size()%3)throw std::runtime_error("incomplete chunk triangle");
        for(std::size_t i=0;i<chunk.triangles.size();i+=3) {
            const auto& a=chunk.triangles[i];const auto& b=chunk.triangles[i+1];const auto& c=chunk.triangles[i+2];
            const auto key=keyFor(a,b,c,size);
            if(key.x!=chunk.key.x||key.z!=chunk.key.z)throw std::runtime_error("chunk spatial key mismatch");
            const auto found=byKey.find(chunk.key);
            if(found==byKey.end()||consumed[chunk.key]>=found->second.size())throw std::runtime_error("extra chunk triangle");
            const auto index=found->second[consumed[chunk.key]++],offset=index*3;
            if(identity_test::key(a,b,c)!=identity_test::key(original[offset],original[offset+1],original[offset+2]))
                throw std::runtime_error("chunk triangle differs from original");
            out.push_back(TriangleTrace<V>{index,chunk.key,local[chunk.key]++,{a,b,c}});
        }
    }
    for(const auto& item:byKey)if(consumed[item.first]!=item.second.size())throw std::runtime_error("missing original triangle");
    if(out.size()!=original.size()/3)throw std::runtime_error("trace count mismatch");
    return out;
}
template<class V>
bool validateTrace(const std::vector<V>& original,const std::vector<TriangleTrace<V>>& trace,float size=64.f) {
    if(original.size()%3||trace.size()!=original.size()/3||!(size>0.f))return false;
    std::vector<bool> seen(trace.size(),false);
    std::map<ChunkKey,std::size_t> expectedLocal;
    for(const auto& r:trace) {
        if(r.triangleIndex>=seen.size()||seen[r.triangleIndex])return false;
        seen[r.triangleIndex]=true;
        const std::size_t offset=r.triangleIndex*3;
        const ChunkKey originalKey=keyFor(original[offset],original[offset+1],original[offset+2],size);
        if(originalKey.x!=r.key.x||originalKey.z!=r.key.z)return false;
        if(r.localTriangleIndex!=expectedLocal[r.key]++)return false;
        const ChunkKey key=keyFor(r.vertices[0],r.vertices[1],r.vertices[2],size);
        if(key.x!=r.key.x||key.z!=r.key.z)return false;
        if(identity_test::key(r.vertices[0],r.vertices[1],r.vertices[2])!=
           identity_test::key(original[offset],original[offset+1],original[offset+2]))return false;
    }
    for(bool b:seen)if(!b)return false;
    return true;
}
template<class V>
bool reconstruct(const std::vector<V>& original,const std::vector<TriangleTrace<V>>& trace,std::vector<V>& out) {
    if(original.size()%3||trace.size()!=original.size()/3)return false;
    out.assign(original.size(),V{});std::vector<bool> seen(trace.size(),false);
    for(const auto& r:trace) {
        if(r.triangleIndex>=seen.size()||seen[r.triangleIndex])return false;
        seen[r.triangleIndex]=true;const auto offset=r.triangleIndex*3;
        for(std::size_t v=0;v<3;++v)out[offset+v]=r.vertices[v];
    }
    for(bool b:seen)if(!b)return false;return true;
}
} } // namespace walriderz::chunk_trace_test
