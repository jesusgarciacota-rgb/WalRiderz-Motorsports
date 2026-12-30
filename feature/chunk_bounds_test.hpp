#pragma once
#include <algorithm>
#include <stdexcept>

namespace walriderz { namespace chunk_bounds_test {

struct Bounds3 {
    float minX{}, minY{}, minZ{};
    float maxX{}, maxY{}, maxZ{};
};

template<class Range>
Bounds3 calculateBounds3(const Range& vertices) {
    if (vertices.empty()) throw std::invalid_argument("empty chunk bounds");
    const auto& first = vertices.front();
    Bounds3 bounds{first.x, first.y, first.z, first.x, first.y, first.z};
    for (const auto& vertex : vertices) {
        bounds.minX = std::min(bounds.minX, vertex.x);
        bounds.minY = std::min(bounds.minY, vertex.y);
        bounds.minZ = std::min(bounds.minZ, vertex.z);
        bounds.maxX = std::max(bounds.maxX, vertex.x);
        bounds.maxY = std::max(bounds.maxY, vertex.y);
        bounds.maxZ = std::max(bounds.maxZ, vertex.z);
    }
    return bounds;
}

} } // namespace walriderz::chunk_bounds_test
