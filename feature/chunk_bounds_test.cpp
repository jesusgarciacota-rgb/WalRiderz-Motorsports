#include "visual_track.hpp"
#include "chunk_bounds_test.hpp"
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace walriderz;
using Bounds = chunk_bounds_test::Bounds3;

static bool exactBounds(const std::vector<Vertex>& vertices, const Bounds& actual) {
    if (vertices.empty()) return false;
    float minX=vertices.front().x, minY=vertices.front().y, minZ=vertices.front().z;
    float maxX=minX, maxY=minY, maxZ=minZ;
    for (const auto& v : vertices) {
        minX = v.x < minX ? v.x : minX; minY = v.y < minY ? v.y : minY;
        minZ = v.z < minZ ? v.z : minZ; maxX = v.x > maxX ? v.x : maxX;
        maxY = v.y > maxY ? v.y : maxY; maxZ = v.z > maxZ ? v.z : maxZ;
        if (v.x < actual.minX || v.x > actual.maxX ||
            v.y < actual.minY || v.y > actual.maxY ||
            v.z < actual.minZ || v.z > actual.maxZ) return false;
    }
    return actual.minX==minX && actual.minY==minY && actual.minZ==minZ &&
           actual.maxX==maxX && actual.maxY==maxY && actual.maxZ==maxZ;
}

static bool reject(const char* label, const std::vector<Vertex>& vertices, Bounds bad) {
    if (exactBounds(vertices,bad)) {
        std::cerr << "FAIL negative 3D bounds " << label << '\n';
        return false;
    }
    std::cout << "PASS negative 3D bounds " << label << '\n';
    return true;
}

int main() {
    for (const auto quality : {VisualTrackDetail::Low,VisualTrackDetail::Medium,VisualTrackDetail::High}) {
        const auto mesh=makeVisualTrack(quality);
        if (mesh.chunks.empty()) throw std::runtime_error("no terrain chunks");
        std::size_t vertices=0;
        for (const auto& chunk : mesh.chunks) {
            const auto bounds=chunk_bounds_test::calculateBounds3(chunk.triangles);
            if (!exactBounds(chunk.triangles,bounds))
                throw std::runtime_error("3D bounds mismatch against chunk vertices");
            vertices+=chunk.triangles.size();
        }
        if (vertices!=mesh.vertices.size())
            throw std::runtime_error("chunk vertex total mismatch");
        std::cout << "PASS 3D bounds quality=" << int(quality)
                  << " chunks=" << mesh.chunks.size()
                  << " vertices_checked=" << vertices
                  << " axes=X,Y,Z exact_min_max=1\n";
        if (quality!=VisualTrackDetail::Low) continue;
        const auto sample=chunk_bounds_test::calculateBounds3(mesh.chunks.front().triangles);
        const auto& source=mesh.chunks.front().triangles;
        Bounds bad=sample; bad.minX-=1.f; if(!reject("min X too small",source,bad)) return 1;
        bad=sample; bad.maxX+=1.f; if(!reject("max X too large",source,bad)) return 1;
        bad=sample; bad.minY-=1.f; if(!reject("min Y too small",source,bad)) return 1;
        bad=sample; bad.maxY+=1.f; if(!reject("max Y too large",source,bad)) return 1;
        bad=sample; bad.minZ-=1.f; if(!reject("min Z too small",source,bad)) return 1;
        bad=sample; bad.maxZ+=1.f; if(!reject("max Z too large",source,bad)) return 1;
        bad=sample; bad.minX+=1.f; if(!reject("min X excludes vertices",source,bad)) return 1;
        bad=sample; bad.maxY-=1.f; if(!reject("max Y excludes vertices",source,bad)) return 1;
        bad=sample; bad.minZ+=1.f; if(!reject("min Z excludes vertices",source,bad)) return 1;
    }
    std::cout << "PASS all 3D chunk bounds tests\n";
    return 0;
}
