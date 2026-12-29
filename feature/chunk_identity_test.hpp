#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <map>
#include <stdexcept>
#include <vector>

namespace walriderz { namespace identity_test {

template<class V>
using Triangle = std::array<std::uint32_t, 18>;

inline std::uint32_t bits(float value) {
    std::uint32_t result;
    static_assert(sizeof(result) == sizeof(value), "float32 required");
    std::memcpy(&result, &value, sizeof(result));
    return result;
}

template<class V>
Triangle<V> key(const V& a, const V& b, const V& c) {
    Triangle<V> result{};
    const V* vertices[3] = {&a, &b, &c};

    for (int i = 0; i < 3; ++i) {
        result[i * 6 + 0] = bits(vertices[i]->x);
        result[i * 6 + 1] = bits(vertices[i]->y);
        result[i * 6 + 2] = bits(vertices[i]->z);
        result[i * 6 + 3] = bits(vertices[i]->r);
        result[i * 6 + 4] = bits(vertices[i]->g);
        result[i * 6 + 5] = bits(vertices[i]->b);
    }
    return result;
}

template<class V>
std::map<Triangle<V>, std::size_t> bag(const std::vector<V>& vertices) {
    if (vertices.size() % 3 != 0)
        throw std::runtime_error("incomplete triangle list");

    std::map<Triangle<V>, std::size_t> result;
    for (std::size_t i = 0; i < vertices.size(); i += 3)
        ++result[key(vertices[i], vertices[i + 1], vertices[i + 2])];

    return result;
}

template<class V, class Chunk>
bool identical(const std::vector<V>& original, const std::vector<Chunk>& chunks) {
    const auto expected = bag(original);
    std::map<Triangle<V>, std::size_t> actual;

    for (const auto& chunk : chunks) {
        const auto& vertices = chunk.triangles;
        if (vertices.size() % 3 != 0)
            return false;

        for (std::size_t i = 0; i < vertices.size(); i += 3)
            ++actual[key(vertices[i], vertices[i + 1], vertices[i + 2])];
    }

    return expected == actual;
}

} } // namespace walriderz::identity_test
