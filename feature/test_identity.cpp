#include "chunk_identity_test.hpp"
#include <iostream>
#include <utility>
#include <vector>

struct V {
    float x, y, z, r, g, b;
};

struct C {
    std::vector<V> triangles;
};

int main() {
    using namespace walriderz::identity_test;

    const V a{1, 2, 3, .1f, .2f, .3f};
    const V b{4, 5, 6, .4f, .5f, .6f};
    const V c{7, 8, 9, .7f, .8f, .9f};
    const V d{10, 11, 12, .1f, .3f, .5f};
    const std::vector<V> source{a, b, c, a, c, d};

    C original;
    original.triangles = source;
    if (!identical(source, std::vector<C>{original}))
        return 1;
    std::cout << "PASS original identity\n";

    const auto reject = [&](const char* name, const std::vector<C>& chunks) {
        if (identical(source, chunks)) {
            std::cerr << "FAIL negative " << name << '\n';
            return false;
        }
        std::cout << "PASS negative " << name << '\n';
        return true;
    };

    C removed;
    removed.triangles = {a, b, c};
    if (!reject("remove", std::vector<C>{removed}))
        return 1;

    C extra;
    extra.triangles = {a, b, c};
    if (!reject("duplicate", std::vector<C>{original, extra}))
        return 1;

    auto coordinateMutation = source;
    coordinateMutation[0].x = 2.f;
    C coordinateChunk;
    coordinateChunk.triangles = coordinateMutation;
    if (!reject("coordinate", std::vector<C>{coordinateChunk}))
        return 1;

    auto colorMutation = source;
    colorMutation[0].r = .9f;
    C colorChunk;
    colorChunk.triangles = colorMutation;
    if (!reject("color", std::vector<C>{colorChunk}))
        return 1;

    auto replacement = source;
    replacement[3] = b;
    C replacementChunk;
    replacementChunk.triangles = replacement;
    if (!reject("replace same count", std::vector<C>{replacementChunk}))
        return 1;

    auto reordered = source;
    std::swap(reordered[0], reordered[1]);
    C reorderedChunk;
    reorderedChunk.triangles = reordered;
    if (!reject("vertex order", std::vector<C>{reorderedChunk}))
        return 1;

    C incomplete;
    incomplete.triangles = {a, b};
    if (!reject("incomplete chunk", std::vector<C>{incomplete}))
        return 1;

    return 0;
}
