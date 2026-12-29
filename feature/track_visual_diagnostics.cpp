#include "visual_track.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>

// Diagnostico visual: no cambia ni corrige triangulos automaticamente.
int main() {
    using namespace walriderz;
    std::ofstream csv("qa_visual_triangles.csv", std::ios::trunc);
    if (!csv) { std::cerr << "No se pudo crear CSV\n"; return 2; }
    csv << "quality,triangle,issue,centroid_x,centroid_z,signed_xz_area,area_3d\n";
    bool fatal = false;
    for (auto quality : {VisualTrackDetail::Low, VisualTrackDetail::Medium, VisualTrackDetail::High}) {
        const auto mesh = makeVisualTrack(quality);
        const auto& v = mesh.vertices;
        if (v.empty() || v.size() % 3 != 0) {
            std::cerr << "Malla vacia o no triangular\n"; return 2;
        }
        std::size_t degenerate=0, inverted=0, nonfinite=0, elongated=0;
        int referenceWinding = 0;
        const char* label = quality == VisualTrackDetail::Low ? "Low" :
                            quality == VisualTrackDetail::Medium ? "Medium" : "High";
        for (std::size_t i=0;i<v.size();i+=3) {
            const auto& a=v[i]; const auto& b=v[i+1]; const auto& c=v[i+2];
            const double ux=double(b.x)-a.x, uy=double(b.y)-a.y, uz=double(b.z)-a.z;
            const double vx=double(c.x)-a.x, vy=double(c.y)-a.y, vz=double(c.z)-a.z;
            const double nx=uy*vz-uz*vy, ny=uz*vx-ux*vz, nz=ux*vy-uy*vx;
            const double area=0.5*std::hypot(std::hypot(nx,ny),nz);
            const double signedXZ=0.5*(ux*vz-uz*vx);
            const double cx=(double(a.x)+b.x+c.x)/3., cz=(double(a.z)+b.z+c.z)/3.;
            const bool finite=std::isfinite(area)&&std::isfinite(signedXZ)&&std::isfinite(cx)&&std::isfinite(cz);
            const double e0=std::hypot(std::hypot(ux,uy),uz);
            const double e1=std::hypot(std::hypot(vx,vy),vz);
            const double e2=std::hypot(std::hypot(double(c.x)-b.x,double(c.y)-b.y),double(c.z)-b.z);
            const double maxEdge=std::max({e0,e1,e2});
            const bool thin=finite && area>1.e-8 && maxEdge*maxEdge/(2.*area)>200.;
            auto emit=[&](const char* issue) {
                csv << label << ',' << i/3 << ',' << issue << ',' << std::setprecision(12)
                    << cx << ',' << cz << ',' << signedXZ << ',' << area << '\n';
            };
            if (!finite) { ++nonfinite;fatal=true;emit("nonfinite"); }
            else if (area<1.e-7) { ++degenerate;emit("degenerate"); }
            else {
                // En las bandas de pista el orden esperado es constante.
                // Un signo opuesto puede indicar pliegue en curva.
                if (std::abs(signedXZ)>1.e-7) {
                    const int sign = signedXZ > 0 ? 1 : -1;
                    if (referenceWinding == 0) referenceWinding = sign;
                    else if (sign != referenceWinding) { ++inverted;emit("opposite_xz_winding"); }
                }
                if (thin) { ++elongated;emit("elongated"); }
            }
        }
        std::cout << label << ": triangulos=" << v.size()/3
                  << ", original=" << mesh.originalTriangles
                  << ", degenerados=" << degenerate
                  << ", orientacion_negativa=" << inverted
                  << ", alargados=" << elongated
                  << ", no_finitos=" << nonfinite << '\n';
    }
    return fatal ? 1 : 0;
}
