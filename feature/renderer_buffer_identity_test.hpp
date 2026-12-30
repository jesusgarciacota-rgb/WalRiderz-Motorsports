#pragma once
#include "chunk_identity_test.hpp"
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>
#include <vector>

namespace walriderz { namespace renderer_buffer_test {

template<class V>
struct Segment {
    int zBin{};
    std::vector<V> vertices;
};

// The renderer uploads these exact contiguous runs, preserving source triangle order.
template<class V>
std::vector<Segment<V>> buildSegments(const std::vector<V>& source,float binSize) {
    if(source.size()%3!=0)throw std::runtime_error("non-triangle renderer input");
    if(!(binSize>0.f))throw std::runtime_error("invalid renderer bin size");
    std::vector<Segment<V>> result;
    std::size_t begin=0;
    while(begin<source.size()){
        const float centroidZ=(source[begin].z+source[begin+1].z+source[begin+2].z)/3.f;
        const int bin=int(std::floor(centroidZ/binSize));
        std::size_t end=begin+3;
        while(end<source.size()){
            const float nextZ=(source[end].z+source[end+1].z+source[end+2].z)/3.f;
            if(int(std::floor(nextZ/binSize))!=bin)break;
            end+=3;
        }
        Segment<V> segment;
        segment.zBin=bin;
        segment.vertices.assign(source.begin()+begin,source.begin()+end);
        result.push_back(std::move(segment));
        begin=end;
    }
    return result;
}

template<class V, class SegmentRange>
bool sequenceIdentical(const std::vector<V>& original,const SegmentRange& segments) {
    if(original.size()%3!=0)return false;
    std::size_t expectedOffset=0;
    for(const auto& segment:segments){
        const auto& vertices=segment.vertices;
        if(vertices.empty()||vertices.size()%3!=0)return false;
        for(std::size_t i=0;i<vertices.size();i+=3){
            if(expectedOffset+3>original.size())return false;
            if(identity_test::key(vertices[i],vertices[i+1],vertices[i+2])!=
               identity_test::key(original[expectedOffset],original[expectedOffset+1],original[expectedOffset+2]))
                return false;
            expectedOffset+=3;
        }
    }
    return expectedOffset==original.size();
}

} } // namespace walriderz::renderer_buffer_test
