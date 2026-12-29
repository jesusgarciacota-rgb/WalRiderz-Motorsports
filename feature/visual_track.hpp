#pragma once


#include "../track.hpp"
#include "terrain-chunks.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace walriderz {

// --------------------------------------------------
// NIVELES DE DETALLE VISUAL
// --------------------------------------------------

enum class VisualTrackDetail {
    Low,
    Medium,
    High
};

// --------------------------------------------------
// RESULTADO DE GEOMETRIA PROCEDURAL
// --------------------------------------------------

struct VisualTrackMesh {

    std::vector<Vertex> vertices;

    std::vector<TerrainChunk<Vertex>> chunks;

    std::size_t originalTriangles{};
};

// --------------------------------------------------
// GENERADOR VISUAL DEL CIRCUITO
// --------------------------------------------------

inline VisualTrackMesh makeVisualTrack(
    VisualTrackDetail detail = VisualTrackDetail::Low
) {

    VisualTrackMesh result;

    // Conservar la geometria original como referencia.
    const auto original = makeTrack();

    result.originalTriangles = original.size() / 3;

    if (original.empty()) {
        return result;
    }

    // ----------------------------------------------
    // LIMITES LONGITUDINALES
    // ----------------------------------------------

    double start = original.front().z;
    double end = original.front().z;

    for (const auto& v : original) {

        start = std::min(start, double(v.z));

        end = std::max(end, double(v.z));
    }

    if (!(end > start)) {
        return result;
    }

    // ----------------------------------------------
    // CALIDAD DE GEOMETRIA
    // ----------------------------------------------

    const double targetStep =
        detail == VisualTrackDetail::High
            ? 1.0
            : detail == VisualTrackDetail::Medium
                ? 2.0
                : 4.0;

    const int sections = std::max(
        1,
        int(std::ceil((end - start) / targetStep))
    );

    const double step =
        (end - start) / double(sections);

    result.vertices.reserve(
        std::size_t(sections) * 10u * 6u
    );

    // ----------------------------------------------
    // GENERACION DE VERTICES
    // ----------------------------------------------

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

    // ----------------------------------------------
    // GENERACION DE FRANJAS
    // ----------------------------------------------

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
            {
                a, c, b,
                b, c, d
            }
        );
    };

    // ----------------------------------------------
    // DIMENSIONES VISUALES
    // ----------------------------------------------

    const double h = double(halfRoad);

    // Extension visual de la grava.
    const double gravelOuter = std::max(
        9.0,
        h + 2.0
    );

    // Extension lateral del terreno.
    // Limite visual provisional para evitar pliegues en curvas.
    const double terrainOuter = 20.0;

    // Bordillos visuales.
    const double curbWidth = std::min(
        0.48,
        h * 0.20
    );

    // ----------------------------------------------
    // GENERACION POR SEGMENTOS
    // ----------------------------------------------

    for (int k = 0; k < sections; ++k) {

        const double s0 =
            start + double(k) * step;

        const double s1 =
            (k + 1 == sections)
                ? end
                : start + double(k + 1) * step;

        // ------------------------------------------
        // TERRENO IZQUIERDO
        // ------------------------------------------

        //strip(
            //s0, s1,
            //-terrainOuter, -gravelOuter,
            //-terrainOuter, -gravelOuter,
            //0.25f, 0.32f, 0.21f
        //);

        // ------------------------------------------
        // TERRENO DERECHO
        // ------------------------------------------

        //strip(
            //s0, s1,
            //gravelOuter, terrainOuter,
            //gravelOuter, terrainOuter,
            //0.25f, 0.32f, 0.21f
        //);

        // ------------------------------------------
        // GRAVA IZQUIERDA
        // ------------------------------------------

        strip(
            s0, s1,
            -gravelOuter, -h,
            -gravelOuter, -h,
            0.54f, 0.44f, 0.29f
        );

        // ------------------------------------------
        // GRAVA DERECHA
        // ------------------------------------------

        strip(
            s0, s1,
            h, gravelOuter,
            h, gravelOuter,
            0.54f, 0.44f, 0.29f
        );

        // ------------------------------------------
        // ASFALTO OSCURO RESTAURADO
        // ------------------------------------------

        strip(
            s0, s1,
            -h, 0.0,
            -h, 0.0,
            0.15f, 0.17f, 0.19f
        );

        strip(
            s0, s1,
            0.0, h,
            0.0, h,
            0.15f, 0.17f, 0.19f
        );

        // ------------------------------------------
        // BORDILLOS ROJOS Y BLANCOS
        // ------------------------------------------

        const double middle =
            (s0 + s1) * 0.5;

        const bool redSection =
            (static_cast<int>(
                std::floor(middle / 4.0)
            ) & 1) == 0;

        const float curbRed =
            redSection ? 0.88f : 0.93f;

        const float curbGreen =
            redSection ? 0.16f : 0.91f;

        const float curbBlue =
            redSection ? 0.12f : 0.84f;

        // Bordillo izquierdo.
        strip(
            s0, s1,
            -h, -h + curbWidth,
            -h, -h + curbWidth,
            curbRed,
            curbGreen,
            curbBlue,
            0.016
        );

        // Bordillo derecho.
        strip(
            s0, s1,
            h - curbWidth, h,
            h - curbWidth, h,
            curbRed,
            curbGreen,
            curbBlue,
            0.016
        );

        // ------------------------------------------
        // LINEAS INTERIORES CLARAS
        // ------------------------------------------

        const double lineWidth = 0.07;

        // Linea izquierda.
        strip(
            s0, s1,
            -h + curbWidth,
            -h + curbWidth + lineWidth,
            -h + curbWidth,
            -h + curbWidth + lineWidth,
            0.94f, 0.92f, 0.80f,
            0.019
        );

        // Linea derecha.
        strip(
            s0, s1,
            h - curbWidth - lineWidth,
            h - curbWidth,
            h - curbWidth - lineWidth,
            h - curbWidth,
            0.94f, 0.92f, 0.80f,
            0.019
        );
    }

    // ----------------------------------------------
    // PARTICION EN CHUNKS
    // ----------------------------------------------

    result.chunks = partitionTerrain(
        result.vertices,
        64.0f
    );

    return result;
}

} // namespace walriderz
