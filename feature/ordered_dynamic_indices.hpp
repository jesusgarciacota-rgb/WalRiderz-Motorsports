#pragma once
#include "chunk_traceability_test.hpp"
#include <cstdint>
#include <limits>
#include <set>
#include <stdexcept>
#include <vector>
namespace walriderz { namespace ordered_index {
enum class IndexFormat { UInt16, UInt32 };
struct TriangleRecord { std::size_t originalTriangleIndex{}; ChunkKey key{}; std::array<std::uint32_t,3> vertexIndices{}; };
struct BufferPlan { IndexFormat format{IndexFormat::UInt32}; std::size_t capacityIndices{},capacityBytes{}; };
template<class V> std::vector<TriangleRecord> buildTriangleMap(const std::vector<V>& original,const std::vector<chunk_trace_test::TriangleTrace<V>>& trace,float size=64.f) {
 if(original.size()%3||trace.size()!=original.size()/3)throw std::runtime_error("ordered index trace size mismatch");
 if(!chunk_trace_test::validateTrace(original,trace,size))throw std::runtime_error("ordered index trace validation failed");
 if(original.size()>std::uint64_t(std::numeric_limits<std::uint32_t>::max())+1ull)throw std::overflow_error("vertex index exceeds 32-bit range");
 std::vector<TriangleRecord> out(trace.size());std::vector<bool> seen(trace.size(),false);
 for(const auto& r:trace){const auto t=r.triangleIndex;if(t>=out.size()||seen[t])throw std::runtime_error("duplicate or out-of-range original triangle");seen[t]=true;const auto first=t*3;
  const auto key=chunk_trace_test::keyFor(original[first],original[first+1],original[first+2],size);
  if(key.x!=r.key.x||key.z!=r.key.z)throw std::runtime_error("ordered index XZ key mismatch");
  out[t]=TriangleRecord{t,r.key,{std::uint32_t(first),std::uint32_t(first+1),std::uint32_t(first+2)}};
 }
 for(bool b:seen)if(!b)throw std::runtime_error("missing original triangle in ordered index map");return out;
}
inline std::vector<std::uint32_t> buildFullIndices(std::size_t count){
 if(count%3)throw std::runtime_error("full ordered index list is not triangle-aligned");
 if(count>std::uint64_t(std::numeric_limits<std::uint32_t>::max())+1ull)throw std::overflow_error("full ordered index exceeds 32-bit range");
 std::vector<std::uint32_t> out;out.reserve(count);for(std::size_t i=0;i<count;++i)out.push_back(std::uint32_t(i));return out;
}
inline std::vector<std::uint32_t> buildFilteredIndices(const std::vector<TriangleRecord>& ordered,const std::vector<ChunkKey>& keys){
 std::set<ChunkKey> visible(keys.begin(),keys.end());std::vector<std::uint32_t> out;
 for(const auto& t:ordered)if(visible.find(t.key)!=visible.end())out.insert(out.end(),t.vertexIndices.begin(),t.vertexIndices.end());return out;
}
inline IndexFormat chooseFormat(std::size_t count,bool prefer16){return prefer16&&count<=std::size_t(std::numeric_limits<std::uint16_t>::max())+1u?IndexFormat::UInt16:IndexFormat::UInt32;}
inline BufferPlan makeBufferPlan(std::size_t vertices,std::size_t triangles,bool prefer16){
 if(vertices%3||triangles>std::numeric_limits<std::size_t>::max()/3||triangles*3!=vertices)throw std::runtime_error("ordered index capacity does not match complete triangles");
 const auto format=chooseFormat(vertices,prefer16);const auto width=format==IndexFormat::UInt16?sizeof(std::uint16_t):sizeof(std::uint32_t);
 if(vertices>std::numeric_limits<std::size_t>::max()/width)throw std::overflow_error("ordered index buffer capacity overflow");
 const auto bytes=vertices*width;if(bytes>std::numeric_limits<std::uint32_t>::max())throw std::overflow_error("ordered index buffer exceeds D3D11 ByteWidth");
 return BufferPlan{format,vertices,bytes};
}
inline std::vector<std::uint16_t> pack16(const std::vector<std::uint32_t>& in){std::vector<std::uint16_t> out;out.reserve(in.size());for(auto i:in){if(i>std::numeric_limits<std::uint16_t>::max())throw std::overflow_error("index exceeds R16_UINT range");out.push_back(std::uint16_t(i));}return out;}
inline std::vector<std::uint32_t> pack32(const std::vector<std::uint64_t>& in){std::vector<std::uint32_t> out;out.reserve(in.size());for(auto i:in){if(i>std::numeric_limits<std::uint32_t>::max())throw std::overflow_error("index exceeds R32_UINT range");out.push_back(std::uint32_t(i));}return out;}
} } // namespace walriderz::ordered_index
