#include "visual_track.hpp"
#include "spatial_buffer_identity_test.hpp"
#include <iostream>
#include <stdexcept>
#include <utility>
using namespace walriderz;
template<class Range>
static bool reject(const char* label,const std::vector<Vertex>& original,const Range& chunks) {
 if(spatial_buffer_test::validate(original,chunks)){std::cerr<<"FAIL negative spatial buffer "<<label<<'\n';return false;}
 std::cout<<"PASS negative spatial buffer "<<label<<'\n';return true;
}
int main() {
 for(const auto quality:{VisualTrackDetail::Low,VisualTrackDetail::Medium,VisualTrackDetail::High}) {
  const auto mesh=makeVisualTrack(quality);
  if(!spatial_buffer_test::validate(mesh.vertices,mesh.chunks,64.f))throw std::runtime_error("spatial buffer identity failed");
  std::size_t triangles=0;for(const auto& chunk:mesh.chunks)triangles+=chunk.triangles.size()/3;
  if(triangles!=mesh.vertices.size()/3)throw std::runtime_error("spatial triangle total mismatch");
  std::cout<<"PASS spatial XZ buffers quality="<<int(quality)<<" chunks="<<mesh.chunks.size()
           <<" triangles="<<triangles<<" vertices="<<mesh.vertices.size()
           <<" vertex_bytes="<<mesh.vertices.size()*sizeof(Vertex)
           <<" chunk_size=64m direct_source=partitionTerrain.chunk.triangles\n";
  if(quality!=VisualTrackDetail::Low)continue;
  auto badKey=mesh.chunks;badKey.front().key.x+=1;if(!reject("wrong XZ key",mesh.vertices,badKey))return 1;
  auto missing=mesh.chunks;missing.front().triangles.erase(missing.front().triangles.end()-3,missing.front().triangles.end());
  if(!reject("missing triangle",mesh.vertices,missing))return 1;
  auto duplicate=mesh.chunks;duplicate.front().triangles.insert(duplicate.front().triangles.end(),duplicate.front().triangles.begin(),duplicate.front().triangles.begin()+3);
  if(!reject("duplicate triangle",mesh.vertices,duplicate))return 1;
  auto coordinate=mesh.chunks;coordinate.front().triangles.front().x+=.25f;
  if(!reject("modified coordinate",mesh.vertices,coordinate))return 1;
  auto color=mesh.chunks;color.front().triangles.front().r+=.1f;
  if(!reject("modified color",mesh.vertices,color))return 1;
  auto bounds=mesh.chunks;bounds.front().minX-=1.f;
  if(!reject("incorrect real bounds",mesh.vertices,bounds))return 1;
  auto order=mesh.chunks;std::swap(order.front().triangles[0],order.front().triangles[1]);
  if(!reject("altered in-chunk vertex order",mesh.vertices,order))return 1;
 }
 std::cout<<"PASS all spatial buffer identity tests\n";return 0;
}
