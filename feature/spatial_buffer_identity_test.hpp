#pragma once
#include "chunk_traceability_test.hpp"
#include <algorithm>
#include <cstddef>
#include <set>
#include <utility>
#include <vector>
namespace walriderz { namespace spatial_buffer_test {
template<class V> bool sameVertex(const V& a,const V& b) {
 return a.x==b.x&&a.y==b.y&&a.z==b.z&&a.r==b.r&&a.g==b.g&&a.b==b.b;
}
template<class V,class Range>
bool validate(const std::vector<V>& original,const Range& chunks,float size=64.f) {
 try {
  if(original.size()%3||size!=64.f)return false;
  std::set<std::pair<int,int>> keys;std::size_t totalVertices=0;
  for(const auto& chunk:chunks) {
   if(chunk.triangles.empty()||chunk.triangles.size()%3)return false;
   if(!keys.emplace(chunk.key.x,chunk.key.z).second)return false;
   totalVertices+=chunk.triangles.size();
   float minX=chunk.triangles.front().x,maxX=minX;
   float minY=chunk.triangles.front().y,maxY=minY;
   float minZ=chunk.triangles.front().z,maxZ=minZ;
   for(std::size_t i=0;i<chunk.triangles.size();i+=3) {
    const auto& a=chunk.triangles[i];const auto& b=chunk.triangles[i+1];const auto& c=chunk.triangles[i+2];
    const auto key=chunk_trace_test::keyFor(a,b,c,size);
    if(key.x!=chunk.key.x||key.z!=chunk.key.z)return false;
    for(const auto* v:{&a,&b,&c}) {
     minX=std::min(minX,v->x);maxX=std::max(maxX,v->x);
     minY=std::min(minY,v->y);maxY=std::max(maxY,v->y);
     minZ=std::min(minZ,v->z);maxZ=std::max(maxZ,v->z);
    }
   }
   if(minX!=chunk.minX||maxX!=chunk.maxX||minZ!=chunk.minZ||maxZ!=chunk.maxZ)return false;
   (void)minY;(void)maxY;
  }
  if(totalVertices!=original.size())return false;
  const auto trace=chunk_trace_test::buildTrace(original,chunks,size);
  if(!chunk_trace_test::validateTrace(original,trace,size))return false;
  std::vector<V> rebuilt;
  if(!chunk_trace_test::reconstruct(original,trace,rebuilt)||rebuilt.size()!=original.size())return false;
  for(std::size_t i=0;i<original.size();++i)if(!sameVertex(original[i],rebuilt[i]))return false;
  return true;
 } catch(...) { return false; }
}
} } // namespace walriderz::spatial_buffer_test
