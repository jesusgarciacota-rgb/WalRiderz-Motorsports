#pragma once

#include "../track.hpp"
#include "terrain-chunks.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace walriderz {

// Niveles de detalle visual.
enum class VisualTrackDetail {
    Low,
    Medium,
    High
};

// Resultado de la geometría procedural.
struct VisualTrackMesh {
    std::vector<Vertex> vertices;
    std::vector<TerrainChunk<Vertex>> chunks;
    std::size_t originalTriangles{};
};

// Generador visual del circuito.
inline VisualTrackMesh makeVisualTrack(
    VisualTrackDetail detail = VisualTrackDetail::Low
) {
    VisualTrackMesh result;

    const auto original = makeTrack();

    result.originalTriangles = original.size() / 3;

    if (original.empty()) {
        return result;
    }

    // Límites longitudinales.
    double start = original.front().z;
    double end = original.front().z;

    for (const auto& v : original) {
        start = std::min(start, double(v.z));
        end = std::max(end, double(v.z));
    }

    if (!(end > start)) {
        return result;
    }

    // Calidad de geometría.
    const double targetStep =
        detail == VisualTrackDetail::High ? 1.0 :
        detail == VisualTrackDetail::Medium ? 2.0 : 4.0;

    const int sections = std::max(
        1,
        int(std::ceil((end - start) / targetStep))
    );

    const double step =
        (end - start) / double(sections);

    result.vertices.reserve(
        std::size_t(sections) * 18u * 6u
    );

    // Generación de vértices.
    // Conserva las coordenadas físicas originales.
    const auto vertex = [](
        double s,
        double lateral,
        float r,
        float g,
        float b,
        double lift
    ) -> Vertex {
        return Vertex{
            float(center(s) + lateral),
            float(elevation(s, lateral) + lift),
            float(s),
            r,
            g,
            b
        };
    };

    // Generación de franjas trianguladas.
    const auto strip = [&](
        double s0,
        double s1,
        double l0,
        double r0,
        double l1,
        double r1,
        float red,
        float green,
        float blue,
        double lift = 0.0
    ) {
        if (r0 <= l0 || r1 <= l1) {
            return;
        }

        const auto a = vertex(
            s0, l0, red, green, blue, lift
        );

        const auto b = vertex(
            s0, r0, red, green, blue, lift
        );

        const auto c = vertex(
            s1, l1, red, green, blue, lift
        );

        const auto d = vertex(
            s1, r1, red, green, blue, lift
        );

        result.vertices.insert(
            result.vertices.end(),
            {a, c, b, b, c, d}
        );
    };

    // Dimensiones visuales.
    const double h = double(halfRoad);

    const double gravelOuter = std::max(
        9.0,
        h + 2.0
    );

    // Extensión provisional del terreno.
    const double terrainOuter = 20.0;

    const double curbWidth = std::min(
        0.48,
        h * 0.20
    );

    const double lineWidth = 0.07;

    // Generación longitudinal.
    for (int k = 0; k < sections; ++k) {

        const double s0 =
            start + double(k) * step;

        const double s1 =
            (k + 1 == sections)
                ? end
                : start + double(k + 1) * step;

        // ==========================================
        // TERRENO IZQUIERDO
        // ==========================================

        // Dividido en tres franjas para representar
        // mejor las variaciones de elevación.

        const double leftA = -terrainOuter;
        const double leftB = -16.0;
        const double leftC = -12.0;
        const double leftD = -gravelOuter;

        strip(
            s0, s1,
            leftA, leftB,
            leftA, leftB,
            .25f, .32f, .21f
        );

        strip(
            s0, s1,
            leftB, leftC,
            leftB, leftC,
            .25f, .32f, .21f
        );

        strip(
            s0, s1,
            leftC, leftD,
            leftC, leftD,
            .25f, .32f, .21f
        );

        // ==========================================
        // TERRENO DERECHO
        // ==========================================

        const double rightA = gravelOuter;
        const double rightB = 12.0;
        const double rightC = 16.0;
        const double rightD = terrainOuter;

        strip(
            s0, s1,
            rightA, rightB,
            rightA, rightB,
            .25f, .32f, .21f
        );

        strip(
            s0, s1,
            rightB, rightC,
            rightB, rightC,
            .25f, .32f, .21f
        );

        strip(
            s0, s1,
            rightC, rightD,
            rightC, rightD,
            .25f, .32f, .21f
        );

        // ==========================================
        // GRAVA
        // ==========================================

        // Grava izquierda.
        strip(
            s0, s1,
            -gravelOuter, -h,
            -gravelOuter, -h,
            .54f, .44f, .29f
        );

        // Grava derecha.
        strip(
            s0, s1,
            h, gravelOuter,
            h, gravelOuter,
            .54f, .44f, .29f
        );

        // ==========================================
        // ASFALTO
        // ==========================================

        strip(
            s0, s1,
            -h, 0.0,
            -h, 0.0,
            .15f, .17f, .19f
        );

        strip(
            s0, s1,
            0.0, h,
            0.0, h,
            .15f, .17f, .19f
        );

        // ==========================================
        // BORDILLOS ROJOS Y BLANCOS
        // ==========================================

        const double middle =
            (s0 + s1) * 0.5;

        const bool redSection =
            (static_cast<int>(
                std::floor(middle / 4.0)
            ) & 1) == 0;

        const float curbRed =
            redSection ? .88f : .93f;

        const float curbGreen =
            redSection ? .16f : .91f;

        const float curbBlue =
            redSection ? .12f : .84f;

        // Bordillo izquierdo.
        strip(
            s0, s1,
            -h, -h + curbWidth,
            -h, -h + curbWidth,
            curbRed,
            curbGreen,
            curbBlue,
            .016
        );

        // Bordillo derecho.
        strip(
            s0, s1,
            h - curbWidth, h,
            h - curbWidth, h,
            curbRed,
            curbGreen,
            curbBlue,
            .016
        );

        // ==========================================
        // LÍNEAS INTERIORES
        // ==========================================

        strip(
            s0, s1,
            -h + curbWidth,
            -h + curbWidth + lineWidth,
            -h + curbWidth,
            -h + curbWidth + lineWidth,
            .94f, .92f, .80f,
            .019
        );

        strip(
            s0, s1,
            h - curbWidth - lineWidth,
            h - curbWidth,
            h - curbWidth - lineWidth,
            h - curbWidth,
            .94f, .92f, .80f,
            .019
        );
    }

    // División espacial en chunks de 64 metros.
    result.chunks = partitionTerrain(
        result.vertices,
        64.0f
    );

    return result;
}

} // namespace walriderz
