#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <d3d11.h>
#include <DirectXMath.h>
#include <wrl/client.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <climits>
#include <iomanip>
#include <limits>
#include <set>
#include <iterator>
#include <utility>
#include <cwchar>
#include <fstream>
#include <locale>
#include <stdexcept>
#include <thread>
#include <vector>
#include "session.hpp"
#include "feature/visual_track.hpp"
#include "camera.hpp"
#include "prototype_vs.h"
#include "prototype_ps.h"

using Microsoft::WRL::ComPtr;
using namespace DirectX;
using walriderz::Vertex;
namespace {
void check(HRESULT hr) { if (FAILED(hr)) throw hr; }
bool focusLost=false;
LRESULT CALLBACK windowProc(HWND w,UINT m,WPARAM a,LPARAM b) {
    if(m==WM_KILLFOCUS)focusLost=true;
    if(m==WM_DESTROY){PostQuitMessage(0);return 0;}
    return DefWindowProcW(w,m,a,b);
}
bool held(int k){return (GetAsyncKeyState(k)&0x8000)!=0;}
std::vector<Vertex> makeProxy(){
    std::vector<Vertex> mesh;
    auto ellipsoid=[&](float ox,float oy,float oz,float x,float y,float z,float red,float green,float blue){
        auto p=[&](double a,double b){
            const float l=float(.70+.30*std::max(0.,std::sin(a)));
            return Vertex{ox+x*float(std::cos(a)*std::cos(b)),oy+y*float(std::sin(a)),
                          oz+z*float(std::cos(a)*std::sin(b)),red*l,green*l,blue*l};
        };
        for(int i=0;i<12;++i)for(int j=0;j<32;++j){
            const double a=i*XM_PI/12-XM_PIDIV2,b=j*XM_2PI/32,da=XM_PI/12,db=XM_2PI/32;
            const Vertex v=p(a,b),w=p(a+da,b),t=p(a,b+db),u=p(a+da,b+db);
            mesh.insert(mesh.end(),{v,t,w,t,u,w});
        }
    };
    ellipsoid(0,.63f,0,.98f,.44f,2.25f,.83f,.19f,.12f);
    ellipsoid(0,.98f,-.12f,.72f,.39f,1.14f,.14f,.22f,.28f);
    for(float x:{-.8f,.8f})for(float z:{-1.35f,1.28f})
        ellipsoid(x,.34f,z,.19f,.34f,.34f,.06f,.07f,.08f);
    return mesh;
}
// Only used for smoke capture C. Changes colors, never positions or physics.
std::vector<Vertex> makeDiagnosticColors(const std::vector<Vertex>& source){
    auto v=source;
    for(auto& p:v){
        const double lateral=std::abs(double(p.x)-walriderz::center(p.z));
        if(lateral>9.0){p.r=.12f;p.g=.85f;p.b=.25f;}            // terrain green
        else if(lateral>walriderz::halfRoad+0.001){p.r=1.f;p.g=.73f;p.b=.10f;} // gravel gold
        else if(p.r>.70f && p.g<.35f){p.r=1.f;p.g=.04f;p.b=.04f;} // red curb
        else if(p.r>.70f && p.g>.70f){p.r=1.f;p.g=1.f;p.b=1.f;} // white curb/line
        else {p.r=.12f;p.g=.15f;p.b=.22f;}                     // asphalt blue-gray
    }
    return v;
}
enum class QaVariant { A,B,C,D,E,F,HighlightA,HighlightB,Chunked };
struct Graphics {
    ComPtr<ID3D11Device> dev;ComPtr<ID3D11DeviceContext> ctx;ComPtr<IDXGISwapChain> swap;
    ComPtr<ID3D11RenderTargetView> color;ComPtr<ID3D11DepthStencilView> depth;
    ComPtr<ID3D11VertexShader> vs;ComPtr<ID3D11PixelShader> ps;ComPtr<ID3D11InputLayout> layout;
    ComPtr<ID3D11Buffer> track,originalTrack,flatTrack,highlightA,highlightB,proxy,constants;
    std::vector<Vertex> visualVertices,originalVertices;
    ComPtr<ID3D11RasterizerState> raster,wireRaster;
    UINT trackCount{},originalCount{},flatCount{},proxyCount{},width{},height{};
    struct GpuChunk {
        ComPtr<ID3D11Buffer> buffer;
        UINT vertices{};
        XMFLOAT3 lo{}, hi{};
    };
    std::vector<GpuChunk> gpuChunks;
    UINT trianglesTotal{}, chunksDrawn{}, trianglesDrawn{};
    static bool visible(const GpuChunk& c, FXMMATRIX viewProjection) {
        XMFLOAT4 corners[8]; unsigned n=0;
        for(unsigned x=0;x<2;++x)for(unsigned y=0;y<2;++y)for(unsigned z=0;z<2;++z){
            XMVECTOR p=XMVectorSet(x?c.hi.x:c.lo.x,y?c.hi.y:c.lo.y,z?c.hi.z:c.lo.z,1.f);
            XMStoreFloat4(&corners[n++],XMVector4Transform(p,viewProjection));
        }
        for(unsigned plane=0;plane<6;++plane){
            bool outside=true;
            for(const auto& p:corners){
                bool out=plane==0?p.x < -p.w:plane==1?p.x>p.w:
                         plane==2?p.y < -p.w:plane==3?p.y>p.w:
                         plane==4?p.z<0.f:p.z>p.w;
                if(!out){outside=false;break;}
            }
            if(outside)return false;
        }
        return true;
    }
    void prepareChunks(const std::vector<walriderz::TerrainChunk<Vertex>>& source){
        for(const auto& chunk:source){
            if(chunk.triangles.empty())continue;
            GpuChunk c;
            c.vertices=UINT(chunk.triangles.size());
            c.buffer=upload(chunk.triangles);
            c.lo={chunk.triangles[0].x,chunk.triangles[0].y,chunk.triangles[0].z};
            c.hi=c.lo;
            for(const auto& v:chunk.triangles){
                c.lo.x=std::min(c.lo.x,v.x);c.lo.y=std::min(c.lo.y,v.y);c.lo.z=std::min(c.lo.z,v.z);
                c.hi.x=std::max(c.hi.x,v.x);c.hi.y=std::max(c.hi.y,v.y);c.hi.z=std::max(c.hi.z,v.z);
            }
            trianglesTotal+=c.vertices/3;
            gpuChunks.push_back(std::move(c));
        }
    }
    void drawVisibleChunks(FXMMATRIX vp){
        chunksDrawn=0;trianglesDrawn=0;
        for(const auto& c:gpuChunks){
            if(!visible(c,vp))continue;
            draw(c.buffer.Get(),c.vertices,vp);
            ++chunksDrawn;trianglesDrawn+=c.vertices/3;
        }
    }

    ComPtr<ID3D11Buffer> upload(const std::vector<Vertex>& v){
        if(v.empty()||v.size()>UINT_MAX/sizeof(Vertex))throw std::runtime_error("vertex buffer size");
        D3D11_BUFFER_DESC b{};b.ByteWidth=UINT(sizeof(Vertex)*v.size());
        b.Usage=D3D11_USAGE_IMMUTABLE;b.BindFlags=D3D11_BIND_VERTEX_BUFFER;
        D3D11_SUBRESOURCE_DATA data{};data.pSysMem=v.data();
        ComPtr<ID3D11Buffer> buf;check(dev->CreateBuffer(&b,&data,buf.GetAddressOf()));return buf;
    }
    explicit Graphics(HWND window,bool qaWarp,bool qaSmoke){
        DXGI_SWAP_CHAIN_DESC d{};d.BufferDesc.Format=DXGI_FORMAT_R8G8B8A8_UNORM;
        d.SampleDesc.Count=1;d.BufferUsage=DXGI_USAGE_RENDER_TARGET_OUTPUT;
        d.BufferCount=2;d.OutputWindow=window;d.Windowed=TRUE;d.SwapEffect=DXGI_SWAP_EFFECT_DISCARD;
        const D3D_FEATURE_LEVEL f=D3D_FEATURE_LEVEL_11_0;
        check(D3D11CreateDeviceAndSwapChain(nullptr,qaWarp?D3D_DRIVER_TYPE_WARP:D3D_DRIVER_TYPE_HARDWARE,
              nullptr,0,&f,1,D3D11_SDK_VERSION,&d,swap.GetAddressOf(),dev.GetAddressOf(),nullptr,ctx.GetAddressOf()));
        check(dev->CreateVertexShader(g_vs,sizeof g_vs,nullptr,vs.GetAddressOf()));
        check(dev->CreatePixelShader(g_ps,sizeof g_ps,nullptr,ps.GetAddressOf()));
        const D3D11_INPUT_ELEMENT_DESC a[]={
            {"POSITION",0,DXGI_FORMAT_R32G32B32_FLOAT,0,UINT(offsetof(Vertex,x)),D3D11_INPUT_PER_VERTEX_DATA,0},
            {"COLOR",0,DXGI_FORMAT_R32G32B32_FLOAT,0,UINT(offsetof(Vertex,r)),D3D11_INPUT_PER_VERTEX_DATA,0}};
        check(dev->CreateInputLayout(a,2,g_vs,sizeof g_vs,layout.GetAddressOf()));
        D3D11_RASTERIZER_DESC rd{};rd.FillMode=D3D11_FILL_SOLID;rd.CullMode=D3D11_CULL_NONE;rd.DepthClipEnable=TRUE;
        check(dev->CreateRasterizerState(&rd,raster.GetAddressOf()));
        if(qaSmoke){rd.FillMode=D3D11_FILL_WIREFRAME;check(dev->CreateRasterizerState(&rd,wireRaster.GetAddressOf()));}
        D3D11_BUFFER_DESC cb{};cb.ByteWidth=sizeof(XMFLOAT4X4);cb.Usage=D3D11_USAGE_DEFAULT;
        cb.BindFlags=D3D11_BIND_CONSTANT_BUFFER;check(dev->CreateBuffer(&cb,nullptr,constants.GetAddressOf()));
        const auto visual=walriderz::makeVisualTrack(walriderz::VisualTrackDetail::Low);
        const auto& t=visual.vertices;
        prepareChunks(visual.chunks);
        if(qaSmoke)visualVertices=t;
        const auto p=makeProxy();trackCount=UINT(t.size());proxyCount=UINT(p.size());
        track=upload(t);proxy=upload(p);
        if(qaSmoke){
            const auto old=walriderz::makeTrack();originalVertices=old;originalCount=UINT(old.size());originalTrack=upload(old);
            const auto flat=makeDiagnosticColors(t);flatCount=UINT(flat.size());flatTrack=upload(flat);
        }
    }
    // Ray casting uses the identical view/projection and mesh vertices as QA A/B.
    void diagnose(const walriderz::CameraPose& pose){
        const int pixels[4][2]={{389,189},{402,193},{398,198},{383,201}};
        std::ofstream csv("qa_punta_triangulos.csv",std::ios::trunc);
        if(!csv)throw std::runtime_error("QA ray CSV");
        csv<<"mesh,pixel_x,pixel_y,hit,triangle_index,surface,ax,ay,az,bx,by,bz,cx,cy,cz,track_s,ray_distance,hit_height,neighbor_before_height,neighbor_after_height,neighbor_before_delta,neighbor_after_delta\n";
        const auto vec=[](walriderz::Point p){return XMVectorSet(float(p.x),float(p.y),float(p.z),1);};
        const auto view=XMMatrixLookAtLH(vec(pose.eye),vec(pose.aim),XMVectorSet(0,1,0,0));
        const auto proj=XMMatrixPerspectiveFovLH(XM_PI/3.f,960.f/540.f,.1f,1350.f);
        const auto inverse=XMMatrixInverse(nullptr,view*proj);
        auto coord=[](FXMVECTOR v,int k){return double(XMVectorGetByIndex(v,k));};
        const double ox=pose.eye.x,oy=pose.eye.y,oz=pose.eye.z;
        for(int mode=0;mode<2;++mode){
            const auto& mesh=mode?originalVertices:visualVertices;
            std::set<std::size_t> selected;
            for(const auto& px:pixels){
                const double nx=2.*(px[0]+.5)/960.-1.;
                const double ny=1.-2.*(px[1]+.5)/540.;
                const auto farPoint=XMVector3TransformCoord(XMVectorSet(float(nx),float(ny),1.f,1.f),inverse);
                double dx=coord(farPoint,0)-ox,dy=coord(farPoint,1)-oy,dz=coord(farPoint,2)-oz;
                const double len=std::sqrt(dx*dx+dy*dy+dz*dz);
                if(!(len>0.))throw std::runtime_error("QA ray direction");
                dx/=len;dy/=len;dz/=len;
                double best=std::numeric_limits<double>::infinity();
                std::size_t bestIndex=0;
                double bestU=0,bestV=0;
                for(std::size_t i=0;i+2<mesh.size();i+=3){
                    const auto& a=mesh[i];const auto& b=mesh[i+1];const auto& c=mesh[i+2];
                    const double e1x=b.x-a.x,e1y=b.y-a.y,e1z=b.z-a.z;
                    const double e2x=c.x-a.x,e2y=c.y-a.y,e2z=c.z-a.z;
                    const double hx=dy*e2z-dz*e2y,hy=dz*e2x-dx*e2z,hz=dx*e2y-dy*e2x;
                    const double det=e1x*hx+e1y*hy+e1z*hz;
                    if(std::abs(det)<1.e-10)continue;
                    const double inv=1./det,tx=ox-a.x,ty=oy-a.y,tz=oz-a.z;
                    const double u=(tx*hx+ty*hy+tz*hz)*inv;
                    if(u<0.||u>1.)continue;
                    const double qx=ty*e1z-tz*e1y,qy=tz*e1x-tx*e1z,qz=tx*e1y-ty*e1x;
                    const double v=(dx*qx+dy*qy+dz*qz)*inv;
                    if(v<0.||u+v>1.)continue;
                    const double t=(e2x*qx+e2y*qy+e2z*qz)*inv;
                    if(t>.1 && t<best && t<=1350.){best=t;bestIndex=i;bestU=u;bestV=v;}
                }
                csv<<(mode?"B_original":"A_actual")<<','<<px[0]<<','<<px[1]<<',';
                if(!std::isfinite(best)){csv<<"0,,,,,,,,,,,,,,,,,,,\n";continue;}
                selected.insert(bestIndex);
                const auto& a=mesh[bestIndex];const auto& b=mesh[bestIndex+1];const auto& c=mesh[bestIndex+2];
                const double hitX=ox+best*dx,hitY=oy+best*dy,hitZ=oz+best*dz;
                const double lateral=hitX-walriderz::center(hitZ);
                const double absl=std::abs(lateral);
                const char* surface=absl>9.0?"terreno":absl>walriderz::halfRoad?"grava":
                    ((a.r>.70f && a.g>.70f)||(a.r>.70f && a.g<.35f))?"bordillo_o_linea":"asfalto";
                const double before=walriderz::elevation(hitZ-4.,lateral);
                const double after=walriderz::elevation(hitZ+4.,lateral);
                csv<<"1,"<<bestIndex/3<<','<<surface<<','<<std::setprecision(12)
                   <<a.x<<','<<a.y<<','<<a.z<<','<<b.x<<','<<b.y<<','<<b.z<<','<<c.x<<','<<c.y<<','<<c.z<<','
                   <<hitZ<<','<<best<<','<<hitY<<','<<before<<','<<after<<','<<hitY-before<<','<<hitY-after<<'\n';
            }
            auto colored=mesh;
            for(auto index:selected)for(std::size_t j=0;j<3;++j){
                auto& v=colored[index+j];v.r=1.f;v.g=0.f;v.b=1.f;
            }
            if(mode)highlightB=upload(colored);else highlightA=upload(colored);
        }
        csv.close();if(!csv)throw std::runtime_error("QA ray CSV write");
    }
    void resize(UINT w,UINT h){
        if(width==w&&height==h)return;
        ctx->OMSetRenderTargets(0,nullptr,nullptr);color.Reset();depth.Reset();
        check(swap->ResizeBuffers(0,w,h,DXGI_FORMAT_UNKNOWN,0));
        ComPtr<ID3D11Texture2D> tex;check(swap->GetBuffer(0,IID_PPV_ARGS(tex.GetAddressOf())));
        check(dev->CreateRenderTargetView(tex.Get(),nullptr,color.GetAddressOf()));tex.Reset();
        D3D11_TEXTURE2D_DESC d{};d.Width=w;d.Height=h;d.MipLevels=1;d.ArraySize=1;
        d.Format=DXGI_FORMAT_D24_UNORM_S8_UINT;d.SampleDesc.Count=1;d.BindFlags=D3D11_BIND_DEPTH_STENCIL;
        check(dev->CreateTexture2D(&d,nullptr,tex.GetAddressOf()));
        check(dev->CreateDepthStencilView(tex.Get(),nullptr,depth.GetAddressOf()));width=w;height=h;
    }
    void draw(ID3D11Buffer* vb,UINT n,FXMMATRIX m){
        XMFLOAT4X4 data;XMStoreFloat4x4(&data,m);ctx->UpdateSubresource(constants.Get(),0,nullptr,&data,0,0);
        UINT stride=sizeof(Vertex),offset=0;ctx->IASetVertexBuffers(0,1,&vb,&stride,&offset);ctx->Draw(n,0);
    }
    void captureBmp(const char* filename){
        ComPtr<ID3D11Texture2D> back,staging;check(swap->GetBuffer(0,IID_PPV_ARGS(back.GetAddressOf())));
        D3D11_TEXTURE2D_DESC desc{};back->GetDesc(&desc);
        if(desc.Format!=DXGI_FORMAT_R8G8B8A8_UNORM)throw std::runtime_error("QA screenshot format");
        desc.Usage=D3D11_USAGE_STAGING;desc.BindFlags=0;desc.CPUAccessFlags=D3D11_CPU_ACCESS_READ;desc.MiscFlags=0;
        check(dev->CreateTexture2D(&desc,nullptr,staging.GetAddressOf()));ctx->CopyResource(staging.Get(),back.Get());
        D3D11_MAPPED_SUBRESOURCE mapped{};check(ctx->Map(staging.Get(),0,D3D11_MAP_READ,0,&mapped));
        try{
            BITMAPFILEHEADER file{};BITMAPINFOHEADER info{};const unsigned long bytes=desc.Width*desc.Height*4;
            file.bfType=0x4D42;file.bfOffBits=sizeof(file)+sizeof(info);file.bfSize=file.bfOffBits+bytes;
            info.biSize=sizeof(info);info.biWidth=LONG(desc.Width);info.biHeight=LONG(desc.Height);
            info.biPlanes=1;info.biBitCount=32;info.biCompression=BI_RGB;info.biSizeImage=bytes;
            std::ofstream out(filename,std::ios::binary|std::ios::trunc);
            out.write(reinterpret_cast<const char*>(&file),sizeof(file));
            out.write(reinterpret_cast<const char*>(&info),sizeof(info));
            std::vector<unsigned char> row(desc.Width*4);
            for(UINT y=desc.Height;y>0;--y){
                const auto* src=static_cast<const unsigned char*>(mapped.pData)+(y-1)*mapped.RowPitch;
                for(UINT x=0;x<desc.Width;++x){row[x*4]=src[x*4+2];row[x*4+1]=src[x*4+1];row[x*4+2]=src[x*4];row[x*4+3]=255;}
                out.write(reinterpret_cast<const char*>(row.data()),row.size());
            }
            if(!out)throw std::runtime_error("QA screenshot write");
        }catch(...){ctx->Unmap(staging.Get(),0);throw;}
        ctx->Unmap(staging.Get(),0);
    }
    XMFLOAT2 frame(const walriderz::Car& car,const walriderz::CameraPose& pose,bool vsync,
                   const walriderz::Suspension* suspension,bool capture=false,
                   QaVariant variant=QaVariant::A,const char* qaFile="qa_frame.bmp"){
        const bool flat=variant==QaVariant::C,wire=variant==QaVariant::D;
        const float bg[]={flat?.55f:.42f,flat?.08f:.60f,flat?.68f:.76f,1.f};
        ctx->ClearRenderTargetView(color.Get(),bg);ctx->ClearDepthStencilView(depth.Get(),D3D11_CLEAR_DEPTH,1,0);
        ID3D11RenderTargetView* cv=color.Get();ctx->OMSetRenderTargets(1,&cv,depth.Get());
        const D3D11_VIEWPORT vp{0,0,float(width),float(height),0,1};ctx->RSSetViewports(1,&vp);
        ctx->RSSetState(wire?wireRaster.Get():raster.Get());
        ctx->IASetInputLayout(layout.Get());ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        ctx->VSSetShader(vs.Get(),nullptr,0);ctx->PSSetShader(ps.Get(),nullptr,0);
        ID3D11Buffer* cb=constants.Get();ctx->VSSetConstantBuffers(0,1,&cb);
        const float sx=float(car.y),sz=float(car.x),yaw=float(car.yaw);
        const float sy=float(walriderz::elevation(car.x,car.y-walriderz::center(car.x)));
        const auto vec=[](walriderz::Point p){return XMVectorSet(float(p.x),float(p.y),float(p.z),1);};
        const auto view=XMMatrixLookAtLH(vec(pose.eye),vec(pose.aim),XMVectorSet(0,1,0,0));
        const float nearZ=variant==QaVariant::F?1.f:.1f;
        const float farZ=variant==QaVariant::E?5000.f:1350.f;
        const auto vpMatrix=view*XMMatrixPerspectiveFovLH((DirectX::XM_PI/3.0f),float(width)/height,nearZ,farZ);
        ID3D11Buffer* road=track.Get();UINT count=trackCount;
        if(variant==QaVariant::B){road=originalTrack.Get();count=originalCount;}
        if(flat){road=flatTrack.Get();count=flatCount;}
        if(variant==QaVariant::HighlightA){road=highlightA.Get();count=trackCount;}
        if(variant==QaVariant::HighlightB){road=highlightB.Get();count=originalCount;}
        if(variant==QaVariant::Chunked || !capture)drawVisibleChunks(vpMatrix);
        else draw(road,count,vpMatrix);
        const float bodyY=suspension?float(suspension->y):sy;
        const auto tilt=suspension?XMMatrixRotationX(float(-suspension->pitch))*XMMatrixRotationZ(float(suspension->roll)):XMMatrixIdentity();
        draw(proxy.Get(),proxyCount,tilt*XMMatrixRotationY(yaw)*XMMatrixTranslation(sx,bodyY,sz)*vpMatrix);
        const auto screen=XMVector3TransformCoord(XMVectorSet(sx,bodyY+.76f,sz,1),vpMatrix);
        if(capture)captureBmp(qaFile);
        check(swap->Present(vsync?1:0,0));
        return {(.5f+.5f*XMVectorGetX(screen))*width,(.5f-.5f*XMVectorGetY(screen))*height};
    }
};
}
int WINAPI wWinMain(HINSTANCE instance,HINSTANCE,PWSTR args,int show){
    const wchar_t* cls=L"WalRiderzMotorsportsNativeLab";
    WNDCLASSW wc{};wc.hInstance=instance;wc.lpfnWndProc=windowProc;wc.lpszClassName=cls;
    wc.hCursor=LoadCursorW(nullptr,IDC_ARROW);if(!RegisterClassW(&wc))return 1;
    HWND w=CreateWindowExW(0,cls,L"WalRiderz Motorsports - Laboratorio",WS_OVERLAPPEDWINDOW,
                           CW_USEDEFAULT,CW_USEDEFAULT,1280,760,nullptr,nullptr,instance,nullptr);
    if(!w)return 1;
    try{
        const bool qaSmoke=std::wcsstr(args,L"--qa-smoke")!=nullptr;
        const bool qaWarp=qaSmoke&&std::wcsstr(args,L"--qa-warp")!=nullptr;
        Graphics gfx(w,qaWarp,qaSmoke);walriderz::Session session;walriderz::Camera camera;walriderz::FocusGate gate;
        session.gravelSteerLimit=std::wcsstr(args,L"--limite-giro-grava")!=nullptr;
        session.wheelBrakeModulation=std::wcsstr(args,L"--freno-por-rueda")!=nullptr;
        session.frontBrakeRelief=std::wcsstr(args,L"--freno-delantero-correccion")!=nullptr;
        session.gradualReentry=std::wcsstr(args,L"--reentrada-gradual")!=nullptr;
        session.wheelGripEnabled=session.gradualReentry||session.frontBrakeRelief||session.wheelBrakeModulation||
                                 std::wcsstr(args,L"--agarre-ruedas")!=nullptr;
        session.suspensionEnabled=session.wheelGripEnabled||std::wcsstr(args,L"--suspension")!=nullptr;
        session.reset();
        const auto* spring=session.suspensionEnabled?&session.suspension:nullptr;
        const auto cameraPose=[&](){return camera.pose(session.car,
            spring?spring->cameraOffset:0.,spring?spring->y-walriderz::ground(session.car.y,session.car.x):0.);};
        const int fps=std::wcsstr(args,L"--fps=30")?30:std::wcsstr(args,L"--fps=60")?60:0;
        std::ofstream csv;
        if(std::wcsstr(args,L"--telemetria")){
            csv.open("walriderz_camera.csv",std::ios::out|std::ios::trunc);
            csv.imbue(std::locale::classic());csv.precision(10);if(!csv)throw std::runtime_error("CSV");
            csv<<"wall_s,race_s,cam_x,cam_y,cam_z,yaw_rad,pitch_rad,target_yaw_rad,car_px_x,car_px_y,width,height,ground_m,inside_body,terrain_occluded,car_forward_m,car_lateral_m,kmh,active,gas,brake,steer,finish,suspension,body_y_m,body_pitch_rad,body_roll_rad\n";
        }
        ShowWindow(w,show);
        if(qaSmoke){
            const auto trial=[&](int width,int height,bool capture=false){
                gfx.resize(UINT(width),UINT(height));const auto pose=cameraPose();
                const auto pixel=gfx.frame(session.car,pose,false,spring,capture);
                if(!std::isfinite(pixel.x)||!std::isfinite(pixel.y)||pixel.x<0||pixel.x>=width||pixel.y<0||pixel.y>=height)
                    throw std::runtime_error("QA projection");
            };
            for(int n=0;n<120;++n){
                session.step({1.,0.,0.});camera.step(session.car.yaw,walriderz::Car::dt);cameraPose();
                if(n%4==0)trial(n<60?960:800,n<60?540:600);
            }
            session.reset();camera.reset(session.car.yaw);
            // One immutable pose and one car state for all six captures.
            gfx.resize(960,540);
            const auto fixedPose=cameraPose();
            struct Shot{QaVariant variant;const char* filename;};
            const Shot shots[]={
                {QaVariant::A,"qa_A_actual.bmp"},{QaVariant::B,"qa_B_original.bmp"},
                {QaVariant::C,"qa_C_colores.bmp"},{QaVariant::D,"qa_D_wireframe.bmp"},
                {QaVariant::E,"qa_E_far5000.bmp"},{QaVariant::F,"qa_F_near1.bmp"}};
            for(const auto& shot:shots){
                const auto pixel=gfx.frame(session.car,fixedPose,false,spring,true,shot.variant,shot.filename);
                if(!std::isfinite(pixel.x)||!std::isfinite(pixel.y)||pixel.x<0||pixel.x>=960||pixel.y<0||pixel.y>=540)
                    throw std::runtime_error("QA projection variants");
            }
            gfx.diagnose(fixedPose);
            gfx.frame(session.car,fixedPose,false,spring,true,QaVariant::HighlightA,"qa_punta_A_resaltada.bmp");
            gfx.frame(session.car,fixedPose,false,spring,true,QaVariant::HighlightB,"qa_punta_B_resaltada.bmp");
            gfx.frame(session.car,fixedPose,false,spring,true,QaVariant::Chunked,"qa_A_chunks.bmp");
            std::ifstream aFile("qa_A_actual.bmp",std::ios::binary),bFile("qa_A_chunks.bmp",std::ios::binary);
            if(!aFile||!bFile)throw std::runtime_error("QA chunk screenshots missing");
            const std::vector<unsigned char> aBytes((std::istreambuf_iterator<char>(aFile)),std::istreambuf_iterator<char>());
            const std::vector<unsigned char> bBytes((std::istreambuf_iterator<char>(bFile)),std::istreambuf_iterator<char>());
            if(aBytes.size()!=bBytes.size()||aBytes.size()<54)throw std::runtime_error("QA BMP mismatch size");
            std::size_t different=0;
            for(std::size_t i=54;i<aBytes.size();++i)if(aBytes[i]!=bBytes[i])++different;
            std::ofstream metrics("qa_chunks.csv",std::ios::trunc);
            metrics<<"chunks_total,chunks_drawn,triangles_total,triangles_drawn,different_bytes,identical\n";
            metrics<<gfx.gpuChunks.size()<<','<<gfx.chunksDrawn<<','<<gfx.trianglesTotal<<','<<gfx.trianglesDrawn<<','<<different<<','<<(different==0?1:0)<<'\n';
            metrics.close();
            if(different)throw std::runtime_error("QA chunk rendering differs from reference");
            // Compatibility for existing consumers: identical to A, no extra render.
            // Copy A's captured file, without changing its pixels.
            if(!CopyFileA("qa_A_actual.bmp","qa_frame.bmp",FALSE))throw std::runtime_error("QA copy reference");
            std::ofstream report("qa_d3d11.txt",std::ios::out|std::ios::trunc);
            report<<"PASS: "<<(qaWarp?"WARP":"hardware")<<" D3D11, draw/present, buffer resize, six fixed-pose QA captures and finite projection.\n";
            report.close();if(!report)throw std::runtime_error("QA report");
            DestroyWindow(w);return 0;
        }
        using Clock=std::chrono::steady_clock;auto prev=Clock::now(),title=prev;const auto start=prev;
        double accumulator=0;bool resetWasDown=false,started=false;
        for(;;){
            MSG msg;while(PeekMessageW(&msg,nullptr,0,0,PM_REMOVE)){
                if(msg.message==WM_QUIT)return 0;TranslateMessage(&msg);DispatchMessageW(&msg);
            }
            RECT size{};GetClientRect(w,&size);
            const auto now=Clock::now();const double dt=std::min(.1,std::chrono::duration<double>(now-prev).count());prev=now;
            if(size.right<=0||size.bottom<=0){gate.allow(false,false);accumulator=0;Sleep(16);continue;}
            const bool active=GetForegroundWindow()==w;
            if(focusLost){gate.allow(false,false);focusLost=false;}
            if(active&&held(VK_ESCAPE)){DestroyWindow(w);continue;}
            const bool rawGas=active&&(held('W')||held(VK_UP));
            const bool rawBrake=active&&(held('S')||held(VK_DOWN)||held(VK_SPACE));
            const bool rawLeft=active&&(held('A')||held(VK_LEFT));
            const bool rawRight=active&&(held('D')||held(VK_RIGHT));
            const bool rawReset=active&&held('R');
            const bool allowed=gate.allow(active,rawGas||rawBrake||rawLeft||rawRight||rawReset);
            const bool reset=allowed&&rawReset;
            if(reset&&!resetWasDown){session.reset();camera.reset(session.car.yaw);accumulator=0;started=false;}
            resetWasDown=reset;
            const bool gas=allowed&&rawGas,brake=allowed&&rawBrake,left=allowed&&rawLeft,right=allowed&&rawRight;
            const double steer=double(right)-double(left);if(gas)started=true;
            accumulator+=dt;
            while(accumulator>=walriderz::Car::dt){
                if(started)session.step({double(gas),double(brake),steer});
                camera.step(session.car.yaw,walriderz::Car::dt);cameraPose();accumulator-=walriderz::Car::dt;
            }
            if(now-title>=std::chrono::milliseconds(150)){
                wchar_t text[220];swprintf_s(text,_countof(text),L"WalRiderz Motorsports - %ls | %.0f km/h | %.2f s | %ls | R: reiniciar",
                    session.done?L"META":L"Contrarreloj",session.car.u*3.6,
                    session.done?session.finishTime:session.elapsed,
                    session.lastGrip<.8?L"Grava":session.lastGrip<1.?L"Borde":L"Asfalto");
                SetWindowTextW(w,text);title=now;
            }
            const auto pose=cameraPose();gfx.resize(UINT(size.right),UINT(size.bottom));
            const auto pixel=gfx.frame(session.car,pose,fps==0,spring);
            if(csv.is_open()){
                csv<<std::chrono::duration<double>(now-start).count()<<','<<session.elapsed<<','<<pose.eye.x<<','<<pose.eye.y<<','<<pose.eye.z
                   <<','<<pose.yaw<<','<<pose.pitch<<','<<session.car.yaw<<','<<pixel.x<<','<<pixel.y<<','<<size.right<<','<<size.bottom
                   <<','<<pose.clearance<<','<<pose.body<<','<<pose.occluded<<','<<session.car.x<<','<<session.car.y<<','<<session.car.u*3.6
                   <<','<<active<<','<<gas<<','<<brake<<','<<steer<<','<<session.done<<','<<session.suspensionEnabled
                   <<','<<(spring?spring->y:walriderz::ground(session.car.y,session.car.x))
                   <<','<<(spring?spring->pitch:0.)<<','<<(spring?spring->roll:0.)<<'\n';
            }
            if(fps)std::this_thread::sleep_until(now+std::chrono::microseconds(1000000/fps));
        }
    }catch(HRESULT h){
        if(std::wcsstr(args,L"--qa-smoke")){
            std::ofstream log("qa_d3d11.txt",std::ios::app);log<<"FAIL: HRESULT 0x"<<std::hex<<static_cast<unsigned long>(h)<<'\n';
            DestroyWindow(w);return 1;
        }
        wchar_t text[220];swprintf_s(text,_countof(text),L"No se pudo iniciar o mantener Direct3D 11. Error 0x%08lX.",static_cast<unsigned long>(h));
        MessageBoxW(w,text,L"WalRiderz Motorsports",MB_OK|MB_ICONERROR);
    }catch(const std::exception& e){
        if(std::wcsstr(args,L"--qa-smoke")){
            std::ofstream log("qa_d3d11.txt",std::ios::app);log<<"FAIL: "<<e.what()<<'\n';DestroyWindow(w);return 1;
        }
        MessageBoxW(w,L"Error al preparar el prototipo.",L"WalRiderz Motorsports",MB_OK|MB_ICONERROR);
    }
    DestroyWindow(w);return 1;
}
