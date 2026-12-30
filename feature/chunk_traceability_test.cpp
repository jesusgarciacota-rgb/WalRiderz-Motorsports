#include "visual_track.hpp"
#include "chunk_traceability_test.hpp"
#include <iostream>
#include <vector>
#include <utility>
#include <stdexcept>
using namespace walriderz;
using Trace=chunk_trace_test::TriangleTrace<Vertex>;
static bool exact(const std::vector<Vertex>& a,const std::vector<Vertex>& b) {
    if(a.size()!=b.size()||a.size()%3)return false;
    for(std::size_t i=0;i<a.size();i+=3)
        if(identity_test::key(a[i],a[i+1],a[i+2])!=identity_test::key(b[i],b[i+1],b[i+2]))return false;
    return true;
}
static bool negative(const char* name,const std::vector<Vertex>& original,const std::vector<Trace>& records) {
    std::vector<Vertex> rebuilt;
    const bool accepted=chunk_trace_test::validateTrace(original,records)&&
        chunk_trace_test::reconstruct(original,records,rebuilt)&&exact(original,rebuilt);
    if(accepted){std::cerr<<"FAIL negative "<<name<<'\n';return false;}
    std::cout<<"PASS negative "<<name<<'\n';return true;
}
int main() {
    for(const auto quality:{VisualTrackDetail::Low,VisualTrackDetail::Medium,VisualTrackDetail::High}) {
        const auto mesh=makeVisualTrack(quality);
        const auto trace=chunk_trace_test::buildTrace(mesh.vertices,mesh.chunks,64.f);
        if(!chunk_trace_test::validateTrace(mesh.vertices,trace,64.f))throw std::runtime_error("trace validation failed");
        std::vector<Vertex> rebuilt;
        if(!chunk_trace_test::reconstruct(mesh.vertices,trace,rebuilt)||!exact(mesh.vertices,rebuilt))
            throw std::runtime_error("trace reconstruction failed");
        std::cout<<"PASS XZ trace quality="<<int(quality)<<" triangles="<<trace.size()
                 <<" chunks="<<mesh.chunks.size()<<" reconstructed=exact chunk_size=64m\n";
        if(quality!=VisualTrackDetail::Low)continue;
        auto wrongIndex=trace;wrongIndex[0].triangleIndex=trace.size()-1;
        if(!negative("wrong original index",mesh.vertices,wrongIndex))return 1;
        auto wrongKey=trace;wrongKey[0].key.x+=1;
        if(!negative("wrong XZ key",mesh.vertices,wrongKey))return 1;
        auto wrongLocal=trace;wrongLocal[0].localTriangleIndex+=1;
        if(!negative("wrong local position",mesh.vertices,wrongLocal))return 1;
        auto missing=trace;missing.pop_back();
        if(!negative("missing triangle",mesh.vertices,missing))return 1;
        auto duplicate=trace;duplicate.back()=trace.front();
        if(!negative("duplicate triangle",mesh.vertices,duplicate))return 1;
        auto coordinate=trace;coordinate[0].vertices[0].x+=1.f;
        if(!negative("modified coordinate",mesh.vertices,coordinate))return 1;
        auto color=trace;color[0].vertices[0].r+=.1f;
        if(!negative("modified color",mesh.vertices,color))return 1;
        auto vertexOrder=trace;std::swap(vertexOrder[0].vertices[0],vertexOrder[0].vertices[1]);
        if(!negative("altered vertex order",mesh.vertices,vertexOrder))return 1;
        auto order=trace;std::swap(order[0].triangleIndex,order[1].triangleIndex);
        if(!negative("reconstruction order",mesh.vertices,order))return 1;
    }
    std::cout<<"PASS all XZ traceability tests\n";return 0;
}
