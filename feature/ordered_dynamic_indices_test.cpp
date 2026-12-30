#include "visual_track.hpp"
#include "ordered_dynamic_indices.hpp"
#include <algorithm>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace walriderz;using namespace walriderz::ordered_index;
static bool negative16(){try{(void)pack16({0,65535,65536});}catch(const std::overflow_error&){std::cout<<"PASS negative R16 index overflow\n";return true;}return false;}
static bool negative32(){try{(void)pack32({0,std::uint64_t(std::numeric_limits<std::uint32_t>::max())+1ull});}catch(const std::overflow_error&){std::cout<<"PASS negative R32 index overflow\n";return true;}return false;}
static bool negativeCapacity(){try{(void)makeBufferPlan(9,std::numeric_limits<std::size_t>::max()/3,true);}catch(const std::exception&){std::cout<<"PASS negative ordered buffer capacity mismatch\n";return true;}return false;}
int main(){
 for(const auto q:{VisualTrackDetail::Low,VisualTrackDetail::Medium,VisualTrackDetail::High}){
  const auto mesh=makeVisualTrack(q);const auto trace=chunk_trace_test::buildTrace(mesh.vertices,mesh.chunks,64.f);
  const auto ordered=buildTriangleMap(mesh.vertices,trace,64.f);const auto full=buildFullIndices(mesh.vertices.size());
  if(ordered.size()!=mesh.vertices.size()/3||full.size()!=mesh.vertices.size())throw std::runtime_error("full index count mismatch");
  for(std::size_t i=0;i<full.size();++i)if(full[i]!=i)throw std::runtime_error("full indices changed original order");
  std::vector<ChunkKey> visible;for(std::size_t i=0;i<mesh.chunks.size();i+=2)visible.push_back(mesh.chunks[i].key);
  const auto filtered=buildFilteredIndices(ordered,visible);std::vector<std::uint32_t> expected;
  for(std::size_t tri=0;tri<mesh.vertices.size()/3;++tri){const auto first=tri*3;const auto key=chunk_trace_test::keyFor(mesh.vertices[first],mesh.vertices[first+1],mesh.vertices[first+2],64.f);
   if(std::find_if(visible.begin(),visible.end(),[&](const ChunkKey& k){return k.x==key.x&&k.z==key.z;})!=visible.end())
    expected.insert(expected.end(),{std::uint32_t(first),std::uint32_t(first+1),std::uint32_t(first+2)});
  }
  if(filtered!=expected||filtered.size()%3)throw std::runtime_error("filtered order/multiplicity mismatch");
  const bool low=q==VisualTrackDetail::Low;const auto plan=makeBufferPlan(mesh.vertices.size(),ordered.size(),low);
  if(low&&mesh.vertices.size()<=65536&&plan.format!=IndexFormat::UInt16)throw std::runtime_error("Low R16 selection failed");
  if(!low&&plan.format!=IndexFormat::UInt32)throw std::runtime_error("Medium/High must use R32");
  const auto width=plan.format==IndexFormat::UInt16?2u:4u;
  if(plan.capacityIndices<full.size()||plan.capacityBytes<full.size()*width)throw std::runtime_error("insufficient worst-case capacity");
  std::cout<<"PASS ordered dynamic indices quality="<<int(q)<<" triangles="<<ordered.size()<<" full_indices="<<full.size()<<" filtered_indices="<<filtered.size()<<" visible_keys="<<visible.size()<<" format="<<(low&&plan.format==IndexFormat::UInt16?"R16_UINT":"R32_UINT")<<" capacity_bytes="<<plan.capacityBytes<<" order=1 multiplicity=1 xz=1\n";
 }
 if(!negative16()||!negative32()||!negativeCapacity())return 1;
 std::cout<<"PASS all ordered dynamic index preparation tests\n";return 0;
}