#pragma once
#include "../track.hpp"
#include "terrain_chunks.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

// Purely visual geometry. The physics API and its constants are read-only.
namespace walriderz {
enum class VisualTrackDetail { Low, Medium, High };
struct VisualTrackMesh {
    std::vector<Vertex> vertices;
    std::vector<TerrainChunk<Vertex>> chunks;
    std::size_t originalTriangles{};
};

inline VisualTrackMesh makeVisualTrack(VisualTrackDetail detail = VisualTrackDetail::Low) {
    VisualTrackMesh result;
    const auto original = makeTrack();
    result.originalTriangles = original.size() / 3;
    if (original.empty()) return result;

    double start = original.front().z, end = original.front().z;
    for (const auto& v : original) {
        start = std::min(start, double(v.z));
        end = std::max(end, double(v.z));
    }
    if (!(end > start)) return result;

    // Smaller steps for curves; curbs change color at exactly 4 m boundaries.
    const double targetStep = detail == VisualTrackDetail::High ? 1.0 :
                              detail == VisualTrackDetail::Medium ? 2.0 : 4.0;
    const int sections = std::max(1, int(std::ceil((end - start) / targetStep)));
    const double step = (end - start) / sections;
    result.vertices.reserve(std::size_t(sections) * 14u * 6u);

    const auto vertex = [](double s, double lateral, float r, float g, float b, double lift) {
        return Vertex{float(center(s) + lateral), float(elevation(s, lateral) + lift),
                      float(s), r, g, b};
    };
    const auto strip = [&](double s0, double s1, double l0, double r0,
                           double l1, double r1, float red, float green, float blue,
                           double lift = 0.0) {
        if (r0 <= l0 || r1 <= l1) return;
        const auto a = vertex(s0, l0, red, green, blue, lift);
        const auto b = vertex(s0, r0, red, green, blue, lift);
        const auto c = vertex(s1, l1, red, green, blue, lift);
        const auto d = vertex(s1, r1, red, green, blue, lift);
        result.vertices.insert(result.vertices.end(), {a,c,b,b,c,d});
    };

    // The asphalt/gravel visual boundary is the physical road edge.
    // The outer gravel extent is decorative; its physical material remains
    // entirely controlled by track.hpp (grip), which is unchanged.
    const double gravelOuter = std::max(9.0, double(halfRoad) + 2.0);

    for (int k = 0; k < sections; ++k) {
        const double s0 = start + k * step;
        const double s1 = (k + 1 == sections) ? end : start + (k + 1) * step;
        const double h = double(halfRoad);

        // Every adjacent band shares exactly the same lateral boundaries.
        strip(s0,s1,-60.,-gravelOuter,-60.,-gravelOuter,.25f,.32f,.21f);
        strip(s0,s1,gravelOuter,60.,gravelOuter,60.,.25f,.32f,.21f);
        strip(s0,s1,-gravelOuter,-h,-gravelOuter,-h,.54f,.44f,.29f);
        strip(s0,s1,h,gravelOuter,h,gravelOuter,.54f,.44f,.29f);
        strip(s0,s1,-h,0.,-h,0.,1.0f,0.0f,1.0f);
        strip(s0,s1,0.,h,0.,h,1.0f,0.0f,1.0f);

        // Raised curb overlays are visual only; no collision or grip changes.
        const float red = .88f, white = .93f;
        const bool redSection = (int(std::floor(((s0+s1)*.5)/4.0)) & 1) == 0;
        const float cr = redSection ? red : white;
        const float cg = redSection ? .16f : .91f;
        const float cb = redSection ? .12f : .84f;
        const double curbWidth = std::min(.48, h * .20);
        strip(s0,s1,-h,-h+curbWidth,-h,-h+curbWidth,cr,cg,cb,.016);
        strip(s0,s1,h-curbWidth,h,h-curbWidth,h,cr,cg,cb,.016);
        // Thin inner white edge, visually distinct from the curb.
        strip(s0,s1,-h+curbWidth,-h+curbWidth+.07,
              -h+curbWidth,-h+curbWidth+.07,.94f,.92f,.80f,.019);
        strip(s0,s1,h-curbWidth-.07,h-curbWidth,
              h-curbWidth-.07,h-curbWidth,.94f,.92f,.80f,.019);
    }
    result.chunks = partitionTerrain(result.vertices, 64.f);
    return result;
}
} // namespace walriderz
