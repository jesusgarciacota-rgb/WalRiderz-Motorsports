#include "renderer_buffer_identity_test.hpp"
#include <iostream>
#include <utility>
#include <vector>

struct V { float x,y,z,r,g,b; };

using Segment=walriderz::renderer_buffer_test::Segment<V>;
using Segments=std::vector<Segment>;

static Segments split(const std::vector<V>& source) {
    return walriderz::renderer_buffer_test::buildSegments(source,64.f);
}
static bool valid(const std::vector<V>& source,const Segments& segments) {
    return walriderz::renderer_buffer_test::sequenceIdentical(source,segments);
}
static bool negative(const char* name,const std::vector<V>& source,const Segments& segments) {
    if(valid(source,segments)){
        std::cerr<<"FAIL negative "<<name<<'\n';
        return false;
    }
    std::cout<<"PASS negative "<<name<<'\n';
    return true;
}
int main() {
    const V a{1,2,3,.1f,.2f,.3f}, b{4,5,6,.4f,.5f,.6f}, c{7,8,9,.7f,.8f,.9f};
    const V d{10,11,70,.1f,.3f,.5f}, e{12,13,71,.2f,.4f,.6f}, f{14,15,72,.3f,.5f,.7f};
    const V g{16,17,4,.4f,.6f,.8f}, h{18,19,5,.5f,.7f,.9f}, i{20,21,6,.6f,.8f,1.f};
    const std::vector<V> source{a,b,c,d,e,f,g,h,i};
    const auto originalSegments=split(source);
    if(originalSegments.size()!=3 || !valid(source,originalSegments)){
        std::cerr<<"FAIL positive exact renderer sequence\n";return 1;
    }
    std::cout<<"PASS positive exact renderer sequence segments="<<originalSegments.size()
             <<" triangles="<<source.size()/3<<'\n';

    auto removed=originalSegments;removed[0].vertices.erase(removed[0].vertices.begin(),removed[0].vertices.begin()+3);
    if(!negative("remove triangle",source,removed))return 1;

    auto duplicated=originalSegments;
    const std::vector<V> firstTriangle(duplicated[0].vertices.begin(),duplicated[0].vertices.begin()+3);
    duplicated[0].vertices.insert(duplicated[0].vertices.end(),firstTriangle.begin(),firstTriangle.end());
    if(!negative("duplicate triangle",source,duplicated))return 1;

    auto coordinate=originalSegments;coordinate[0].vertices[0].x+=1.f;
    if(!negative("modify coordinate",source,coordinate))return 1;

    auto color=originalSegments;color[0].vertices[0].r+=.1f;
    if(!negative("modify color",source,color))return 1;

    auto replacement=originalSegments;replacement[0].vertices[0]=g;
    if(!negative("replace triangle same count",source,replacement))return 1;

    auto vertexOrder=originalSegments;std::swap(vertexOrder[0].vertices[0],vertexOrder[0].vertices[1]);
    if(!negative("alter vertex order",source,vertexOrder))return 1;

    auto globalOrder=originalSegments;std::swap(globalOrder[0],globalOrder[1]);
    if(!negative("alter global triangle order",source,globalOrder))return 1;

    auto incomplete=originalSegments;incomplete[0].vertices.pop_back();
    if(!negative("incomplete segment",source,incomplete))return 1;

    auto lostSegment=originalSegments;lostSegment.erase(lostSegment.begin()+1);
    if(!negative("lose segment",source,lostSegment))return 1;

    auto duplicateSegment=originalSegments;duplicateSegment.insert(duplicateSegment.begin()+1,originalSegments[0]);
    if(!negative("duplicate segment",source,duplicateSegment))return 1;

    std::cout<<"PASS all renderer buffer identity tests\n";
    return 0;
}
