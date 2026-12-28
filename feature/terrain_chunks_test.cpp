#include "terrain_chunks.hpp"
#include <cassert>
#include <cstdio>
struct V {float x,y,z,r,g,b;};
int main(){
    const std::vector<V> input={
        {0,0,0,1,1,1},{2,0,0,1,1,1},{0,0,2,1,1,1},
        {80,0,0,1,1,1},{82,0,0,1,1,1},{80,0,2,1,1,1},
        {-70,0,0,1,1,1},{-68,0,0,1,1,1},{-70,0,2,1,1,1}};
    auto chunks=walriderz::partitionTerrain(input,64.f);
    assert(chunks.size()==3);
    std::size_t vertices=0;
    for(const auto& c:chunks){vertices+=c.triangles.size();assert(c.triangles.size()%3==0);}
    assert(vertices==input.size());
    assert(walriderz::chunkWithinRange(chunks[1],0.f,0.f,1000.f));
    std::printf("PASS: %zu chunks, %zu triangles, no dropped vertices\n",chunks.size(),vertices/3);
}
