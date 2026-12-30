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
#include <array>
#include <iomanip>
#include <iterator>
#include <utility>
#include <string>
#include <cwchar>
#include <fstream>
#include <locale>
#include <map>
#include <stdexcept>
#include <thread>
#include <vector>
#include "session.hpp"
#include "feature/visual_track.hpp"
#include "feature/renderer_buffer_identity_test.hpp"
#include "feature/chunk_traceability_test.hpp"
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
enum class QaVariant { A,B,C,D,E,F,Chunked };
struct Graphics {
    ComPtr<ID3D11Device> dev;ComPtr<ID3D11DeviceContext> ctx;ComPtr<IDXGISwapChain> swap;
    ComPtr<ID3D11RenderTargetView> color;ComPtr<ID3D11DepthStencilView> depth;
    ComPtr<ID3D11VertexShader> vs;ComPtr<ID3D11PixelShader> ps;ComPtr<ID3D11InputLayout> layout;
    ComPtr<ID3D11Buffer> track,originalTrack,flatTrack,proxy,constants;
    ComPtr<ID3D11RasterizerState> raster,wireRaster;
    UINT trackCount{},originalCount{},flatCount{},proxyCount{},width{},height{};
    struct Chunk {
        ComPtr<ID3D11Buffer> vb;
        walriderz::ChunkKey key{};
        UINT count{},triangleCount{};
        XMFLOAT3 minimum{},maximum{};
        std::vector<std::size_t> originalTriangleIndices;
        std::array<UINT,6> surfaceTriangleCounts{};
    };
    std::vector<Chunk> chunks;
    std::vector<std::size_t> lastVisibleChunkIndices;
    UINT lastDrawnChunks{},lastDrawnBuffers{},lastDrawCalls{},lastDrawnTriangles{};
    UINT totalChunks{},totalRendererBuffers{},totalTriangles{};
    UINT64 totalVertexBufferBytes{},spatialChunkBufferBytes{},previousRendererVertexBufferBytes{};
    UINT previousRendererSegmentBuffers{};
    static bool inFrustum(const Chunk& c, FXMMATRIX vp) {
        // Conservative homogeneous clip-space AABB test; no distance cutoff.
        XMFLOAT4 p[8];int n=0;
        for(int x=0;x<2;++x)for(int y=0;y<2;++y)for(int z=0;z<2;++z){
            const XMVECTOR v=XMVectorSet(x?c.maximum.x:c.minimum.x,
                                         y?c.maximum.y:c.minimum.y,
                                         z?c.maximum.z:c.minimum.z,1.f);
            XMStoreFloat4(&p[n++],XMVector4Transform(v,vp));
        }
        for(int plane=0;plane<6;++plane){
            bool allOutside=true;
            for(const auto& q:p){
                const bool outside=plane==0?q.x < -q.w:
                    plane==1?q.x > q.w:
                    plane==2?q.y < -q.w:
                    plane==3?q.y > q.w:
                    plane==4?q.z < 0.f:q.z > q.w;
                if(!outside){allOutside=false;break;}
            }
            if(allOutside)return false;
        }
        return true;
    }
    static UINT surfaceIndex(const Vertex& v) {
        if(v.r>.9f && v.g<.3f) return 0;                  // red curb
        if(v.r>.9f && v.g>.7f && v.b>.65f) return 1;     // white curb/line
        if(v.r>.9f && v.g>.55f && v.g<.85f) return 2;   // yellow marking
        if(v.r>.45f && v.r<.65f && v.g>.35f) return 3;  // gravel
        if(v.r>.20f && v.g>.25f && v.b<.25f) return 4;  // terrain
        return 5;                                        // asphalt/other
    }
    void makeChunks(const std::vector<Vertex>& vertices,bool qaTrace) {
        if(vertices.size()%3)throw std::runtime_error("non-triangle geometry");
        totalTriangles=UINT(vertices.size()/3);

        // Reference-only accounting for the previous contiguous longitudinal buffers.
        // The reference segments are never submitted or uploaded by this renderer.
        const auto previousSegments=walriderz::renderer_buffer_test::buildSegments(vertices,64.f);
        previousRendererSegmentBuffers=UINT(previousSegments.size());
        for(const auto& segment:previousSegments)
            previousRendererVertexBufferBytes+=UINT64(segment.vertices.size())*sizeof(Vertex);

        // partitionTerrain is now the only source of active terrain buffers.
        const auto terrainChunks=walriderz::partitionTerrain(vertices,64.f);
        const auto trace=qaTrace
            ? walriderz::chunk_trace_test::buildTrace(vertices,terrainChunks,64.f)
            : std::vector<walriderz::chunk_trace_test::TriangleTrace<Vertex>>{};
        chunks.reserve(terrainChunks.size());
        std::size_t traceCursor=0;
        for(const auto& source:terrainChunks){
            if(source.triangles.empty()||source.triangles.size()%3)
                throw std::runtime_error("invalid spatial chunk triangle list");
            if(source.triangles.size()>UINT_MAX)
                throw std::runtime_error("spatial chunk vertex count overflow");
            Chunk chunk;
            chunk.key=source.key;
            chunk.count=UINT(source.triangles.size());
            chunk.triangleCount=chunk.count/3;
            const auto& first=source.triangles.front();
            chunk.minimum={first.x,first.y,first.z};
            chunk.maximum=chunk.minimum;
            for(std::size_t i=0;i<source.triangles.size();i+=3){
                ++chunk.surfaceTriangleCounts[surfaceIndex(source.triangles[i])];
                if(qaTrace)chunk.originalTriangleIndices.push_back(trace.at(traceCursor++).triangleIndex);
            }
            for(const auto& v:source.triangles){
                chunk.minimum.x=std::min(chunk.minimum.x,v.x);
                chunk.minimum.y=std::min(chunk.minimum.y,v.y);
                chunk.minimum.z=std::min(chunk.minimum.z,v.z);
                chunk.maximum.x=std::max(chunk.maximum.x,v.x);
                chunk.maximum.y=std::max(chunk.maximum.y,v.y);
                chunk.maximum.z=std::max(chunk.maximum.z,v.z);
            }
            // Direct spatial upload: the exact partitionTerrain triangle vector is used.
            chunk.vb=upload(source.triangles);
            spatialChunkBufferBytes+=UINT64(chunk.count)*sizeof(Vertex);
            chunks.push_back(std::move(chunk));
        }
        if(qaTrace&&traceCursor!=trace.size())
            throw std::runtime_error("spatial chunk provenance count mismatch");
        totalChunks=UINT(chunks.size());
    }
    void drawChunks(FXMMATRIX vp) {
        lastDrawnChunks=0;lastVisibleChunkIndices.clear();
        for(std::size_t i=0;i<chunks.size();++i){
            const auto& c=chunks[i];
            if(!inFrustum(c,vp))continue;
            draw(c.vb.Get(),c.count,vp);
            ++lastDrawnChunks;
            lastVisibleChunkIndices.push_back(i);
        }
    }
    void writeChunkFailure(const char* filename,int view,std::size_t differentPixels,
                           const walriderz::CameraPose& pose,double trackS) const {
        std::ofstream fail(filename,std::ios::trunc);
        if(!fail)throw std::runtime_error("QA failure report");
        fail<<"FAILED view="<<view<<" track_s="<<trackS<<" different_pixels="<<differentPixels
            <<" camera_eye="<<pose.eye.x<<','<<pose.eye.y<<','<<pose.eye.z
            <<" camera_aim="<<pose.aim.x<<','<<pose.aim.y<<','<<pose.aim.z
            <<" probable_cause=global submission order changed by XZ chunk grouping; geometry, shaders and rasterizer unchanged\n";
        for(const auto index:lastVisibleChunkIndices){
            const auto& c=chunks.at(index);
            fail<<"chunk_key=("<<c.key.x<<','<<c.key.z<<") bounds_min=("
                <<c.minimum.x<<','<<c.minimum.y<<','<<c.minimum.z<<") bounds_max=("
                <<c.maximum.x<<','<<c.maximum.y<<','<<c.maximum.z<<") triangles="<<c.triangleCount
                <<" surface_candidates(red_curb,white_curb_line,yellow_marking,gravel,terrain,asphalt_other)=";
            for(std::size_t s=0;s<c.surfaceTriangleCounts.size();++s)
                fail<<(s?",":"")<<c.surfaceTriangleCounts[s];
            fail<<" original_triangle_indices=";
            for(std::size_t t=0;t<c.originalTriangleIndices.size();++t)
                fail<<(t?",":"")<<c.originalTriangleIndices[t];
            fail<<'\n';
        }
    }

    ComPtr<ID3D11Buffer> upload(const std::vector<Vertex>& v){
        if(v.empty()||v.size()>UINT_MAX/sizeof(Vertex))throw std::runtime_error("vertex buffer size");
        D3D11_BUFFER_DESC b{};b.ByteWidth=UINT(sizeof(Vertex)*v.size());
        b.Usage=D3D11_USAGE_IMMUTABLE;b.BindFlags=D3D11_BIND_VERTEX_BUFFER;
        D3D11_SUBRESOURCE_DATA data{};data.pSysMem=v.data();
        ComPtr<ID3D11Buffer> buf;check(dev->CreateBuffer(&b,&data,buf.GetAddressOf()));
        totalVertexBufferBytes+=b.ByteWidth;
        return buf;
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
        const auto t=walriderz::makeVisualTrack(walriderz::VisualTrackDetail::Low).vertices;
        const auto p=makeProxy();trackCount=UINT(t.size());proxyCount=UINT(p.size());
        track=upload(t);proxy=upload(p);makeChunks(t,qaSmoke);
        if(qaSmoke){
            const auto old=walriderz::makeTrack();originalCount=UINT(old.size());originalTrack=upload(old);
            const auto flat=makeDiagnosticColors(t);flatCount=UINT(flat.size());flatTrack=upload(flat);
        }
        previousRendererVertexBufferBytes+=UINT64(trackCount+proxyCount)*sizeof(Vertex);
        if(qaSmoke)previousRendererVertexBufferBytes+=UINT64(originalCount+flatCount)*sizeof(Vertex);
        totalTriangles=UINT(trackCount/3+proxyCount/3);
        // Constants + retained full-track reference + proxy + spatial chunks + optional QA buffers.
        totalRendererBuffers=UINT(chunks.size()+3+(qaSmoke?2:0));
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
        ++lastDrawCalls;
        ++lastDrawnBuffers;
        lastDrawnTriangles+=n/3;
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
        lastDrawCalls=0;lastDrawnBuffers=0;lastDrawnTriangles=0;lastDrawnChunks=0;
        lastVisibleChunkIndices.clear();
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
        if(variant==QaVariant::Chunked || !capture)drawChunks(vpMatrix);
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
        // Optional performance display in window title, toggled with F3.
        // Default off; never changes the rendered scene.
        bool perfEnabled=false,perfKeyWasDown=false;
        double perfFrameMs=0.;
        std::ofstream csv;
        if(std::wcsstr(args,L"--telemetria")){
            csv.open("walriderz_camera.csv",std::ios::out|std::ios::trunc);
            csv.imbue(std::locale::classic());csv.precision(10);if(!csv)throw std::runtime_error("CSV");
            csv<<"wall_s,race_s,cam_x,cam_y,cam_z,yaw_rad,pitch_rad,target_yaw_rad,car_px_x,car_px_y,width,height,ground_m,inside_body,terrain_occluded,car_forward_m,car_lateral_m,kmh,active,gas,brake,steer,finish,suspension,body_y_m,body_pitch_rad,body_roll_rad\n";
        }
        ShowWindow(w,show);
        if(qaSmoke){
            if(perfEnabled)throw std::runtime_error("QA performance overlay must default off");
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
            // Compare baseline A against chunked rendering, same frozen pose.
            gfx.frame(session.car,fixedPose,false,spring,true,QaVariant::Chunked,"qa_A_chunks.bmp");
            std::ifstream baseline("qa_A_actual.bmp",std::ios::binary),chunked("qa_A_chunks.bmp",std::ios::binary);
            if(!baseline||!chunked)throw std::runtime_error("QA comparison files");
            std::vector<unsigned char> aa((std::istreambuf_iterator<char>(baseline)),std::istreambuf_iterator<char>());
            std::vector<unsigned char> bb((std::istreambuf_iterator<char>(chunked)),std::istreambuf_iterator<char>());
            if(aa.size()!=bb.size()||aa.size()<54)throw std::runtime_error("QA BMP dimensions");
            std::size_t mismatched=0;
            for(std::size_t i=54;i+3<aa.size();i+=4)
                if(aa[i]!=bb[i]||aa[i+1]!=bb[i+1]||aa[i+2]!=bb[i+2]||aa[i+3]!=bb[i+3])++mismatched;
            std::ofstream metrics("qa_chunks.csv",std::ios::trunc);
            metrics<<"chunks_total,chunks_drawn,buffers_total,buffers_drawn,draw_calls,triangles_total,triangles_drawn,spatial_vertex_buffer_bytes,total_vertex_buffer_bytes,previous_segment_buffers,previous_renderer_vertex_buffer_bytes,vertex_buffer_bytes_delta,different_pixels,comparison_pass\n";
            metrics<<gfx.totalChunks<<','<<gfx.lastDrawnChunks<<','<<gfx.totalRendererBuffers<<','
                   <<gfx.lastDrawnBuffers<<','<<gfx.lastDrawCalls<<','<<gfx.totalTriangles<<','
                   <<gfx.lastDrawnTriangles<<','<<gfx.spatialChunkBufferBytes<<','
                   <<gfx.totalVertexBufferBytes<<','<<gfx.previousRendererSegmentBuffers<<','
                   <<gfx.previousRendererVertexBufferBytes<<','
                   <<(static_cast<long long>(gfx.totalVertexBufferBytes)-static_cast<long long>(gfx.previousRendererVertexBufferBytes))
                   <<','<<mismatched<<','<<(mismatched==0?1:0)<<'\n';
            metrics.close();if(!metrics)throw std::runtime_error("QA chunk metrics");
            if(mismatched){
                gfx.writeChunkFailure("qa_chunks_failure.txt",0,mismatched,fixedPose,0.);
                throw std::runtime_error("QA chunk pixel mismatch: inspect failure report, CSV and BMPs");
            }
            // Eight independent fixed camera positions. Stop on first mismatch.
            std::ofstream multi("qa_chunks_8views.csv",std::ios::trunc);
            if(!multi)throw std::runtime_error("QA multi-view CSV");
            multi<<"view,track_s,car_x,car_y,car_yaw,eye_x,eye_y,eye_z,aim_x,aim_y,aim_z,chunks_total,chunks_drawn,buffers_drawn,draw_calls,triangles_total,triangles_drawn,spatial_vertex_buffer_bytes,total_vertex_buffer_bytes,different_pixels,identical\n";
            const double samples[]={0.,120.,280.,460.,700.,980.,1380.,1850.};
            for(int i=0;i<8;++i){
                session.reset();
                session.car.x=samples[i];
                session.car.y=walriderz::center(samples[i]);
                session.car.yaw=walriderz::heading(samples[i]);
                camera.reset(session.car.yaw);
                const auto viewPose=cameraPose();
                const std::string stem="qa_view_"+std::to_string(i+1);
                const std::string before=stem+"_full.bmp",after=stem+"_chunks.bmp";
                gfx.frame(session.car,viewPose,false,spring,true,QaVariant::A,before.c_str());
                gfx.frame(session.car,viewPose,false,spring,true,QaVariant::Chunked,after.c_str());
                std::ifstream a(before,std::ios::binary),b(after,std::ios::binary);
                if(!a||!b)throw std::runtime_error("QA multi-view capture missing");
                const std::vector<unsigned char> av((std::istreambuf_iterator<char>(a)),std::istreambuf_iterator<char>());
                const std::vector<unsigned char> bv((std::istreambuf_iterator<char>(b)),std::istreambuf_iterator<char>());
                if(av.size()!=bv.size()||av.size()<54)throw std::runtime_error("QA multi-view BMP size mismatch");
                std::size_t pixels=0;
                for(std::size_t j=54;j+3<av.size();j+=4){
                    if(av[j]!=bv[j]||av[j+1]!=bv[j+1]||av[j+2]!=bv[j+2]||av[j+3]!=bv[j+3])++pixels;
                }
                multi<<i+1<<','<<samples[i]<<','<<session.car.x<<','<<session.car.y<<','<<session.car.yaw<<','
                     <<viewPose.eye.x<<','<<viewPose.eye.y<<','<<viewPose.eye.z<<','
                     <<viewPose.aim.x<<','<<viewPose.aim.y<<','<<viewPose.aim.z<<','
                     <<gfx.chunks.size()<<','<<gfx.lastDrawnChunks<<','<<gfx.lastDrawnBuffers<<','
                     <<gfx.lastDrawCalls<<','<<gfx.totalTriangles<<','<<gfx.lastDrawnTriangles<<','
                     <<gfx.spatialChunkBufferBytes<<','<<gfx.totalVertexBufferBytes<<','
                     <<pixels<<','<<(pixels==0?1:0)<<'\n';
                multi.flush();
                if(!multi)throw std::runtime_error("QA multi-view CSV write");
                if(pixels){
                    gfx.writeChunkFailure("qa_chunks_failure.txt",i+1,pixels,viewPose,samples[i]);
                    std::ofstream detail("qa_chunks_failure.txt",std::ios::app);
                    detail<<"images="<<before<<','<<after
                          <<" surface_and_original_triangle_indices=listed_as_visible_chunk_candidates\n";
                    detail.close();
                    throw std::runtime_error("QA multi-view mismatch: see qa_chunks_failure.txt and BMPs");
                }
            }
            multi.close();
            session.reset();camera.reset(session.car.yaw);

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
            const auto now=Clock::now();const double rawDt=std::chrono::duration<double>(now-prev).count();const double dt=std::min(.1,rawDt);prev=now;
            if(size.right<=0||size.bottom<=0){gate.allow(false,false);accumulator=0;Sleep(16);continue;}
            const bool active=GetForegroundWindow()==w;
            const bool perfKeyDown=active&&held(VK_F3);
            if(perfKeyDown&&!perfKeyWasDown)perfEnabled=!perfEnabled;
            perfKeyWasDown=perfKeyDown;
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
            const auto pose=cameraPose();gfx.resize(UINT(size.right),UINT(size.bottom));
            const auto pixel=gfx.frame(session.car,pose,fps==0,spring);
            if(perfEnabled){
                const double measuredMs=rawDt*1000.;
                if(measuredMs>0.)perfFrameMs=perfFrameMs==0.?measuredMs:(.9*perfFrameMs+.1*measuredMs);
            }
            if(now-title>=std::chrono::milliseconds(150)){
                wchar_t text[300];
                if(perfEnabled){
                    const double fpsMeasured=perfFrameMs>0.?1000./perfFrameMs:0.;
                    swprintf_s(text,_countof(text),L"WalRiderz | FPS %.1f | frame %.2f ms | XZ chunks %u/%u | buffers %u/%u | Draw %u | triangles %u/%u | chunk VB %.2f MiB | all VB %.2f MiB | F3",
                        fpsMeasured,perfFrameMs,gfx.lastDrawnChunks,gfx.totalChunks,
                        gfx.lastDrawnBuffers,gfx.totalRendererBuffers,gfx.lastDrawCalls,
                        gfx.lastDrawnTriangles,gfx.totalTriangles,
                        double(gfx.spatialChunkBufferBytes)/(1024.0*1024.0),
                        double(gfx.totalVertexBufferBytes)/(1024.0*1024.0));
                }else{
                    swprintf_s(text,_countof(text),L"WalRiderz Motorsports - %ls | %.0f km/h | %.2f s | %ls | R: reiniciar",
                        session.done?L"META":L"Contrarreloj",session.car.u*3.6,
                        session.done?session.finishTime:session.elapsed,
                        session.lastGrip<.8?L"Grava":session.lastGrip<1.?L"Borde":L"Asfalto");
                }
                SetWindowTextW(w,text);title=now;
            }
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
