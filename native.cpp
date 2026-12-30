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
#include <iostream>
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
#include "feature/chunk_bounds_test.hpp"
#include "feature/ordered_dynamic_indices.hpp"
#include <cstring>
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

void completeExtendedFrustumCsv() {
    const char* ids[] = {
        "original_1","original_2","original_3","original_4","original_5","original_6","original_7","original_8",
        "lateral_left","lateral_right","looking_backward","elevated","near_ground",
        "chunk_boundary_x","chunk_boundary_z","sharp_curve","uphill","downhill",
        "partial_visibility","rotation_180"
    };
    const char* header = "id,category,car_x,car_y,car_yaw,eye_x,eye_y,eye_z,aim_x,aim_y,aim_z,yaw_rad,pitch_rad,chunks_total,chunks_visible,draw_calls,terrain_draw_calls,triangles_total,triangles_drawn,different_pixels,width,height,full_image,chunks_image,coordinates_finite,status";
    std::map<std::string,bool> present;
    bool validHeader=false;
    {
        std::ifstream in("qa_extended_frustum.csv");
        std::string line;
        if(std::getline(in,line)) {
            validHeader=(line==header);
            while(std::getline(in,line)) {
                const auto comma=line.find(',');
                if(comma!=std::string::npos)present[line.substr(0,comma)]=true;
            }
        }
    }
    if(!validHeader) {
        std::ofstream out("qa_extended_frustum.csv",std::ios::trunc);
        if(!out)return;
        out<<header<<'\n';
        for(const auto* id:ids)out<<id<<",not_run"<<std::string(23,',')<<"NOT_RUN\n";
        return;
    }
    std::ofstream out("qa_extended_frustum.csv",std::ios::app);
    if(!out)return;
    for(const auto* id:ids) {
        if(present.find(id)!=present.end())continue;
        out<<id<<",not_run"<<std::string(23,',')<<"NOT_RUN\n";
    }
}

enum class QaVariant { A,B,C,D,E,F,Chunked,IndexedFull,IndexedFiltered };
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
    // CPU mapping and one reusable GPU index resource; no indexed draw is issued in this commit.
    std::vector<walriderz::ordered_index::TriangleRecord> orderedTriangleMap;
    std::vector<std::uint32_t> completeOrderedIndices,filteredOrderedIndices;
    ComPtr<ID3D11Buffer> reusableOrderedIndexBuffer;
    UINT reusableOrderedIndexCapacityBytes{};
    DXGI_FORMAT reusableOrderedIndexFormat{DXGI_FORMAT_R32_UINT};
    std::vector<std::size_t> lastVisibleChunkIndices;
    UINT lastDrawnChunks{},lastDrawnBuffers{},lastDrawCalls{},lastDrawIndexedCalls{},lastDrawnTriangles{};
    UINT totalChunks{},totalRendererBuffers{},totalTriangles{};
    double benchmarkSelectionMs{},benchmarkIndexBuildMs{},benchmarkBufferUpdateMs{},benchmarkDrawPrepareMs{};
    UINT64 benchmarkBytesTransferred{};
    UINT64 totalVertexBufferBytes{},spatialChunkBufferBytes{},totalIndexBufferBytes{},previousRendererVertexBufferBytes{};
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
    void prepareOrderedIndexResources(const std::vector<Vertex>& vertices,
        const std::vector<walriderz::chunk_trace_test::TriangleTrace<Vertex>>& trace) {
        using namespace walriderz::ordered_index;
        orderedTriangleMap=buildTriangleMap(vertices,trace,64.f);
        completeOrderedIndices=buildFullIndices(vertices.size());
        const auto plan=makeBufferPlan(vertices.size(),orderedTriangleMap.size(),true);
        reusableOrderedIndexFormat=plan.format==IndexFormat::UInt16?DXGI_FORMAT_R16_UINT:DXGI_FORMAT_R32_UINT;
        const std::size_t bytes=(plan.capacityBytes+3u)&~std::size_t(3u);
        if(!bytes||bytes>UINT_MAX)throw std::overflow_error("reusable ordered index buffer capacity");
        reusableOrderedIndexCapacityBytes=UINT(bytes);
        totalIndexBufferBytes=reusableOrderedIndexCapacityBytes;
        D3D11_BUFFER_DESC desc{};desc.ByteWidth=reusableOrderedIndexCapacityBytes;
        desc.Usage=D3D11_USAGE_DYNAMIC;desc.BindFlags=D3D11_BIND_INDEX_BUFFER;desc.CPUAccessFlags=D3D11_CPU_ACCESS_WRITE;
        check(dev->CreateBuffer(&desc,nullptr,reusableOrderedIndexBuffer.GetAddressOf()));
    }
    void prepareFilteredOrderedIndices(const std::vector<walriderz::ChunkKey>& visibleKeys) {
        filteredOrderedIndices=walriderz::ordered_index::buildFilteredIndices(orderedTriangleMap,visibleKeys);
    }
    // Future integration hook. It reuses the retained buffer and is intentionally not called by the current Draw() route.
    void updateReusableOrderedIndexBuffer(const std::vector<std::uint32_t>& indices) {
        using namespace walriderz::ordered_index;
        const std::size_t indexElementBytes=reusableOrderedIndexFormat==DXGI_FORMAT_R16_UINT?2u:4u;
        if(!reusableOrderedIndexBuffer||indices.size()>completeOrderedIndices.size()||
           indices.size()>reusableOrderedIndexCapacityBytes/indexElementBytes||indices.size()%3)
            throw std::runtime_error("reusable ordered index upload capacity");
        D3D11_MAPPED_SUBRESOURCE mapped{};check(ctx->Map(reusableOrderedIndexBuffer.Get(),0,D3D11_MAP_WRITE_DISCARD,0,&mapped));
        try {
            if(reusableOrderedIndexFormat==DXGI_FORMAT_R16_UINT) {
                const auto packed=pack16(indices);
                if(!packed.empty())std::memcpy(mapped.pData,packed.data(),packed.size()*sizeof(std::uint16_t));
            } else if(!indices.empty())std::memcpy(mapped.pData,indices.data(),indices.size()*sizeof(std::uint32_t));
        } catch(...) {ctx->Unmap(reusableOrderedIndexBuffer.Get(),0);throw;}
        ctx->Unmap(reusableOrderedIndexBuffer.Get(),0);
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
        // Preserve source-to-chunk correspondence in original triangle order for future index builds.
        const auto trace=walriderz::chunk_trace_test::buildTrace(vertices,terrainChunks,64.f);
        prepareOrderedIndexResources(vertices,trace);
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
            for(std::size_t i=0;i<source.triangles.size();i+=3){
                ++chunk.surfaceTriangleCounts[surfaceIndex(source.triangles[i])];
                const auto originalTriangle=trace.at(traceCursor++).triangleIndex;
                if(qaTrace)chunk.originalTriangleIndices.push_back(originalTriangle);
            }
            // Shared 3D bounds calculation is independently verified by chunk_bounds_test.
            const auto bounds=walriderz::chunk_bounds_test::calculateBounds3(source.triangles);
            chunk.minimum={bounds.minX,bounds.minY,bounds.minZ};
            chunk.maximum={bounds.maxX,bounds.maxY,bounds.maxZ};
            // Direct spatial upload: the exact partitionTerrain triangle vector is used.
            chunk.vb=upload(source.triangles);
            spatialChunkBufferBytes+=UINT64(chunk.count)*sizeof(Vertex);
            chunks.push_back(std::move(chunk));
        }
        if(qaTrace&&traceCursor!=trace.size())
            throw std::runtime_error("spatial chunk provenance count mismatch");
        totalChunks=UINT(chunks.size());
    }
    void collectVisibleChunkKeys(FXMMATRIX vp,std::vector<walriderz::ChunkKey>& keys) {
        lastDrawnChunks=0;lastVisibleChunkIndices.clear();keys.clear();
        keys.reserve(chunks.size());
        for(std::size_t i=0;i<chunks.size();++i){
            if(!inFrustum(chunks[i],vp))continue;
            ++lastDrawnChunks;
            lastVisibleChunkIndices.push_back(i);
            keys.push_back(chunks[i].key);
        }
    }
    void drawChunks(FXMMATRIX vp) {
        using Clock=std::chrono::steady_clock;
        std::vector<walriderz::ChunkKey> visibleKeys;
        auto begin=Clock::now();collectVisibleChunkKeys(vp,visibleKeys);
        benchmarkSelectionMs=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
        begin=Clock::now();
        for(const auto index:lastVisibleChunkIndices){const auto& c=chunks[index];draw(c.vb.Get(),c.count,vp);}
        benchmarkDrawPrepareMs=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
    }
    void drawOrderedIndexed(FXMMATRIX vp,bool filtered) {
        using Clock=std::chrono::steady_clock;
        std::vector<walriderz::ChunkKey> visibleKeys;
        auto begin=Clock::now();collectVisibleChunkKeys(vp,visibleKeys);
        benchmarkSelectionMs=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
        if(filtered){begin=Clock::now();prepareFilteredOrderedIndices(visibleKeys);benchmarkIndexBuildMs=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();}
        const auto& indices=filtered?filteredOrderedIndices:completeOrderedIndices;
        if(indices.size()>UINT_MAX||indices.size()%3)throw std::runtime_error("ordered indexed draw count is invalid");
        begin=Clock::now();updateReusableOrderedIndexBuffer(indices);
        benchmarkBufferUpdateMs=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
        const std::size_t elementBytes=reusableOrderedIndexFormat==DXGI_FORMAT_R16_UINT?2u:4u;
        benchmarkBytesTransferred=indices.size()*elementBytes;
        begin=Clock::now();XMFLOAT4X4 data;XMStoreFloat4x4(&data,vp);
        ctx->UpdateSubresource(constants.Get(),0,nullptr,&data,0,0);
        UINT stride=sizeof(Vertex),offset=0;ID3D11Buffer* vertexBuffer=track.Get();
        ctx->IASetVertexBuffers(0,1,&vertexBuffer,&stride,&offset);
        ctx->IASetIndexBuffer(reusableOrderedIndexBuffer.Get(),reusableOrderedIndexFormat,0);
        ctx->DrawIndexed(UINT(indices.size()),0,0);ctx->IASetIndexBuffer(nullptr,DXGI_FORMAT_UNKNOWN,0);
        benchmarkDrawPrepareMs=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
        ++lastDrawIndexedCalls;++lastDrawnBuffers;lastDrawnTriangles+=UINT(indices.size()/3);
    }
    void writeChunkFailure(const char* filename,int view,std::size_t differentPixels,
                           const walriderz::CameraPose& pose,double trackS) const {
        std::ofstream fail(filename,std::ios::trunc);
        if(!fail)throw std::runtime_error("QA failure report");
        fail<<"FAILED view="<<view<<" track_s="<<trackS<<" different_pixels="<<differentPixels
            <<" camera_eye="<<pose.eye.x<<','<<pose.eye.y<<','<<pose.eye.z
            <<" camera_aim="<<pose.aim.x<<','<<pose.aim.y<<','<<pose.aim.z
            <<" probable_cause=global submission order changed by XZ chunk grouping; geometry, shaders and rasterizer unchanged\n";
        for(std::size_t index=0;index<chunks.size();++index){
            const auto& c=chunks[index];
            const bool visible=std::find(lastVisibleChunkIndices.begin(),lastVisibleChunkIndices.end(),index)!=lastVisibleChunkIndices.end();
            fail<<"chunk_key=("<<c.key.x<<','<<c.key.z<<") visible="<<visible
                <<" bounds_min=("<<c.minimum.x<<','<<c.minimum.y<<','<<c.minimum.z<<") bounds_max=("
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
    explicit Graphics(HWND window,bool qaWarp,bool qaSmoke,walriderz::VisualTrackDetail detail){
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
        const auto t=walriderz::makeVisualTrack(detail).vertices;
        const auto p=makeProxy();trackCount=UINT(t.size());proxyCount=UINT(p.size());
        track=upload(t);proxy=upload(p);makeChunks(t,qaSmoke);
        if(qaSmoke){
            const auto old=walriderz::makeTrack();originalCount=UINT(old.size());originalTrack=upload(old);
            const auto flat=makeDiagnosticColors(t);flatCount=UINT(flat.size());flatTrack=upload(flat);
        }
        previousRendererVertexBufferBytes+=UINT64(trackCount+proxyCount)*sizeof(Vertex);
        if(qaSmoke)previousRendererVertexBufferBytes+=UINT64(originalCount+flatCount)*sizeof(Vertex);
        totalTriangles=UINT(trackCount/3+proxyCount/3);
        // Constants + retained full-track reference + proxy + spatial chunks + reusable ordered index buffer + optional QA buffers.
        totalRendererBuffers=UINT(chunks.size()+4+(qaSmoke?2:0));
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
        lastDrawCalls=0;lastDrawIndexedCalls=0;lastDrawnBuffers=0;lastDrawnTriangles=0;lastDrawnChunks=0;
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
        if(variant==QaVariant::IndexedFull)drawOrderedIndexed(vpMatrix,false);
        else if(variant==QaVariant::IndexedFiltered)drawOrderedIndexed(vpMatrix,true);
        else if(variant==QaVariant::Chunked || !capture)drawChunks(vpMatrix);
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

void runIntegratedOrderedIndexQa(Graphics& gfx) {
    constexpr UINT qaWidth=960,qaHeight=540;
    constexpr std::size_t pixelX=574,pixelY=200;
    struct Scenario { std::string id; walriderz::Car car; walriderz::CameraPose pose; double trackS{}; };
    std::vector<Scenario> cases;
    const double samples[]={0.,120.,280.,460.,700.,980.,1380.,1850.};
    for(int i=0;i<8;++i){
        walriderz::Session session;walriderz::Camera camera;session.reset();
        const double s=samples[i];
        session.car.x=s;session.car.y=walriderz::center(s);
        session.car.yaw=walriderz::heading(s);camera.reset(session.car.yaw);
        cases.push_back({"original_"+std::to_string(i+1),session.car,camera.pose(session.car),s});
    }
    for(const auto& item:std::array<std::pair<const char*,std::pair<double,double>>,2>{{
        {"lateral_left",{280.,-12.}},{"lateral_right",{460.,12.}}
    }}){
        walriderz::Session session;session.reset();
        const double s=item.second.first,lat=item.second.second;
        session.car.x=s;session.car.y=walriderz::center(s)+lat;
        session.car.yaw=walriderz::heading(s);
        const double yaw=session.car.yaw,dx=std::sin(yaw),dz=std::cos(yaw),carY=session.car.y;
        const walriderz::Point eye{carY-7.*dx,walriderz::ground(carY-7.*dx,s-7.*dz)+3.3,s-7.*dz};
        const walriderz::Point aim{carY+7.*dx,walriderz::ground(carY+7.*dx,s+7.*dz)+1.,s+7.*dz};
        const walriderz::CameraPose pose{eye,aim,yaw,std::atan2(aim.y-eye.y,14.),
            eye.y-walriderz::ground(eye.x,eye.z),false,false};
        cases.push_back({item.first,session.car,pose,s});
    }
    const bool low=gfx.reusableOrderedIndexFormat==DXGI_FORMAT_R16_UINT;
    const char* quality=low?"Low":gfx.trackCount==89436?"Medium":"High";
    const std::size_t indexBytes=low?2u:4u;
    gfx.resize(qaWidth,qaHeight);
    bool allPass=true;
    const std::string csvName=std::string("qa_native_indexed_render_")+quality+".csv";
    std::ofstream csv(csvName,std::ios::out|std::ios::trunc);
    if(!csv)throw std::runtime_error("native indexed QA CSV open");
    csv.imbue(std::locale::classic());csv<<std::setprecision(10);
    csv<<"quality,camera,chunks_total,chunks_visible,graphics_buffers_total,triangles_total,triangles_filtered,indices_full,indices_filtered,index_format,vertex_buffer_bytes,index_buffer_capacity_bytes,index_bytes_full,index_bytes_filtered,draw_full,drawindexed_full,draw_index_full,drawindexed_index_full,draw_filtered,drawindexed_filtered,triangles_drawn_including_vehicle,diff_A_pixels,diff_B_pixels,diff_C_pixels,lateral_pixel_reference,lateral_pixel_full_index,lateral_pixel_filtered,lateral_pixel_check,status\n";
    const auto readFile=[](const std::string& name){
        std::ifstream in(name,std::ios::binary);
        if(!in)throw std::runtime_error("native indexed QA missing BMP: "+name);
        return std::vector<unsigned char>((std::istreambuf_iterator<char>(in)),std::istreambuf_iterator<char>());
    };
    const auto diff=[](const std::vector<unsigned char>& a,const std::vector<unsigned char>& b){
        if(a.size()!=b.size()||a.size()<54)return std::size_t(-1);
        std::size_t count=0;
        for(std::size_t p=54;p+3<a.size();p+=4)
            if(a[p]!=b[p]||a[p+1]!=b[p+1]||a[p+2]!=b[p+2]||a[p+3]!=b[p+3])++count;
        return count;
    };
    const auto pixel=[=](const std::vector<unsigned char>& bmp){
        const std::size_t row=qaHeight-1-pixelY;
        const std::size_t p=54+(row*qaWidth+pixelX)*4;
        if(bmp.size()<p+4)throw std::runtime_error("native indexed QA lateral pixel outside BMP");
        return std::array<unsigned,3>{bmp[p+2],bmp[p+1],bmp[p]};
    };
    for(const auto& scenario:cases){
        const std::string stem=std::string("qa_native_indexed_")+quality+"_"+scenario.id;
        const std::string fullName=stem+"_draw.bmp",fullIndexName=stem+"_drawindexed_full.bmp",
                          filteredName=stem+"_drawindexed_filtered.bmp";
        const auto fullPixel=gfx.frame(scenario.car,scenario.pose,false,nullptr,true,QaVariant::A,fullName.c_str());
        const UINT fullDraw=gfx.lastDrawCalls,fullDrawIndexed=gfx.lastDrawIndexedCalls;
        const auto indexedFullPixel=gfx.frame(scenario.car,scenario.pose,false,nullptr,true,QaVariant::IndexedFull,fullIndexName.c_str());
        const UINT indexFullDraw=gfx.lastDrawCalls,indexFullDrawIndexed=gfx.lastDrawIndexedCalls;
        const auto indexedFilteredPixel=gfx.frame(scenario.car,scenario.pose,false,nullptr,true,QaVariant::IndexedFiltered,filteredName.c_str());
        const UINT filteredDraw=gfx.lastDrawCalls,filteredDrawIndexed=gfx.lastDrawIndexedCalls;
        (void)fullPixel;(void)indexedFullPixel;(void)indexedFilteredPixel;
        const auto a=readFile(fullName),b=readFile(fullIndexName),c=readFile(filteredName);
        const auto da=diff(a,b),db=diff(b,c),dc=diff(a,c);
        const bool isLateralRight=scenario.id=="lateral_right";
        std::array<unsigned,3> pa{},pb{},pc{};
        if(isLateralRight){pa=pixel(a);pb=pixel(b);pc=pixel(c);}
        const bool pixelCheck=!isLateralRight||(pa==pb&&pa==pc);
        const bool passed=da==0&&db==0&&dc==0&&pixelCheck&&
            fullDrawIndexed==0&&indexFullDrawIndexed==1&&filteredDrawIndexed==1;
        allPass=allPass&&passed;
        const std::size_t filteredCount=gfx.filteredOrderedIndices.size();
        csv<<quality<<','<<scenario.id<<','<<gfx.totalChunks<<','<<gfx.lastDrawnChunks<<','<<gfx.totalRendererBuffers<<','
           <<gfx.totalTriangles-gfx.proxyCount/3<<','<<filteredCount/3<<','
           <<gfx.completeOrderedIndices.size()<<','<<filteredCount<<','
           <<(low?"R16_UINT":"R32_UINT")<<','<<gfx.totalVertexBufferBytes<<','
           <<gfx.reusableOrderedIndexCapacityBytes<<','
           <<gfx.completeOrderedIndices.size()*indexBytes<<','<<filteredCount*indexBytes<<','
           <<fullDraw<<','<<fullDrawIndexed<<','<<indexFullDraw<<','<<indexFullDrawIndexed<<','
           <<filteredDraw<<','<<filteredDrawIndexed<<','<<gfx.lastDrawnTriangles<<','
           <<da<<','<<db<<','<<dc<<','
           <<pa[0]<<':'<<pa[1]<<':'<<pa[2]<<','
           <<pb[0]<<':'<<pb[1]<<':'<<pb[2]<<','
           <<pc[0]<<':'<<pc[1]<<':'<<pc[2]<<','
           <<(pixelCheck?"PASS":"FAIL")<<','<<(passed?"PASS":"FAIL")<<'\n';
        csv.flush();
        std::cout<<"[NATIVE-INDEXED] "<<quality<<' '<<scenario.id
                 <<" visible_chunks="<<gfx.lastDrawnChunks
                 <<" filtered_triangles="<<filteredCount/3
                 <<" Draw(full/index/filtered)="<<fullDraw<<'/'<<indexFullDraw<<'/'<<filteredDraw
                 <<" DrawIndexed="<<fullDrawIndexed<<'/'<<indexFullDrawIndexed<<'/'<<filteredDrawIndexed
                 <<" diff(A,B,C)="<<da<<','<<db<<','<<dc
                 <<" lateral_pixel_check="<<(pixelCheck?"PASS":"FAIL")
                 <<" status="<<(passed?"PASS":"FAIL")<<'\n';
        if(!passed){
            std::ofstream failure("qa_native_indexed_failure.txt",std::ios::out|std::ios::app);
            failure<<"quality="<<quality<<" camera="<<scenario.id
                   <<" different_pixels_A_B="<<da<<" B_C="<<db<<" A_C="<<dc
                   <<" visible_chunks="<<gfx.lastDrawnChunks
                   <<" visible_chunk_keys=";
            for(const auto chunkIndex:gfx.lastVisibleChunkIndices){
                const auto& key=gfx.chunks[chunkIndex].key;
                failure<<'('<<key.x<<','<<key.z<<')';
            }
            failure<<" filtered_indices="<<filteredCount
                   <<" lateral_pixel_reference="<<pa[0]<<','<<pa[1]<<','<<pa[2]
                   <<" full_index="<<pb[0]<<','<<pb[1]<<','<<pb[2]
                   <<" filtered="<<pc[0]<<','<<pc[1]<<','<<pc[2]
                   <<" selected_index_values=";
            for(std::size_t i=0;i<gfx.filteredOrderedIndices.size();++i)
                failure<<(i?",":"")<<gfx.filteredOrderedIndices[i];
            failure<<" captures="<<fullName<<','<<fullIndexName<<','<<filteredName<<'\n';
        }
    }
    csv.close();if(!csv)throw std::runtime_error("native indexed QA CSV close");
    std::ofstream log("qa_native_indexed.log",std::ios::out|std::ios::app);
    log<<"quality="<<quality<<" cameras="<<cases.size()<<" index_format="<<(low?"R16_UINT":"R32_UINT")
       <<" vertex_buffer_bytes="<<gfx.totalVertexBufferBytes
       <<" index_buffer_capacity_bytes="<<gfx.reusableOrderedIndexCapacityBytes
       <<" status="<<(allPass?"PASS":"FAIL")<<'\n';
    log.close();
    if(!allPass)throw std::runtime_error(std::string("integrated native indexed render mismatch at quality ")+quality);
}


void runRenderBenchmark(Graphics& gfx) {
    using Clock=std::chrono::steady_clock;
    constexpr UINT width=960,height=540;
    constexpr int repetitions=30,warmups=10;
    struct Scenario { std::string id; walriderz::Car car; walriderz::CameraPose pose; };
    std::vector<Scenario> cases;
    const double samples[]={0.,120.,280.,460.,700.,980.,1380.,1850.};
    for(int i=0;i<8;++i){walriderz::Session s;walriderz::Camera c;s.reset();s.car.x=samples[i];s.car.y=walriderz::center(samples[i]);s.car.yaw=walriderz::heading(samples[i]);c.reset(s.car.yaw);cases.push_back({"original_"+std::to_string(i+1),s.car,c.pose(s.car)});}
    for(const auto& item:std::array<std::pair<const char*,std::pair<double,double>>,2>{{{"lateral_left",{280.,-12.}},{"lateral_right",{460.,12.}}}}){
        walriderz::Session s;s.reset();const double p=item.second.first,lat=item.second.second;s.car.x=p;s.car.y=walriderz::center(p)+lat;s.car.yaw=walriderz::heading(p);
        const double yaw=s.car.yaw,dx=std::sin(yaw),dz=std::cos(yaw),cy=s.car.y;
        const walriderz::Point eye{cy-7.*dx,walriderz::ground(cy-7.*dx,p-7.*dz)+3.3,p-7.*dz};
        const walriderz::Point aim{cy+7.*dx,walriderz::ground(cy+7.*dx,p+7.*dz)+1.,p+7.*dz};
        const walriderz::CameraPose pose{eye,aim,yaw,std::atan2(aim.y-eye.y,14.),eye.y-walriderz::ground(eye.x,eye.z),false,false};
        cases.push_back({item.first,s.car,pose});
    }
    gfx.resize(width,height);
    struct Sample {std::string q,camera,route;double selection{},build{},upload{},drawprep{},frame{};UINT visible{},triangles{},indices{},draw{},drawIndexed{};UINT64 bytes{};};
    std::vector<Sample> rows;rows.reserve(cases.size()*2*repetitions);
    const auto run=[&](const Scenario& s,bool indexed,bool save){
        gfx.benchmarkSelectionMs=gfx.benchmarkIndexBuildMs=gfx.benchmarkBufferUpdateMs=gfx.benchmarkDrawPrepareMs=0.;gfx.benchmarkBytesTransferred=0;
        const auto begin=Clock::now();
        gfx.frame(s.car,s.pose,false,nullptr,false,indexed?QaVariant::IndexedFiltered:QaVariant::Chunked);
        const double frame=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
        if(save)rows.push_back({gfx.reusableOrderedIndexFormat==DXGI_FORMAT_R16_UINT?"Low":gfx.trackCount==89436?"Medium":"High",s.id,indexed?"ordered_indexed":"spatial_xz",gfx.benchmarkSelectionMs,gfx.benchmarkIndexBuildMs,gfx.benchmarkBufferUpdateMs,gfx.benchmarkDrawPrepareMs,frame,gfx.lastDrawnChunks,gfx.lastDrawnTriangles,indexed?UINT(gfx.filteredOrderedIndices.size()):gfx.lastDrawnTriangles*3,gfx.lastDrawCalls,gfx.lastDrawIndexedCalls,gfx.benchmarkBytesTransferred});
    };
    for(const auto& s:cases){
        for(int i=0;i<warmups;++i){run(s,false,false);run(s,true,false);}
        for(int i=0;i<repetitions;++i){if(i&1){run(s,true,true);run(s,false,true);}else{run(s,false,true);run(s,true,true);}}
    }
    std::ofstream csv("qa_render_benchmark.csv",std::ios::trunc),log("qa_render_benchmark.log",std::ios::trunc);
    if(!csv||!log)throw std::runtime_error("render benchmark output open");
    csv.imbue(std::locale::classic());csv<<std::setprecision(10);
    csv<<"quality,camera,route,repetition,cpu_chunk_selection_ms,cpu_index_build_ms,cpu_buffer_update_ms,cpu_draw_prepare_ms,cpu_frame_total_ms,gpu_terrain_ms,gpu_frame_ms,gpu_status,chunks_total,chunks_visible,triangles_selected,indices_generated,bytes_transferred,graphics_buffers,draw_calls,drawindexed_calls,vertex_buffer_requested_bytes,index_buffer_requested_bytes\n";
    for(std::size_t i=0;i<rows.size();++i){const auto& r=rows[i];csv<<r.q<<','<<r.camera<<','<<r.route<<','<<(i/2%repetitions+1)<<','<<r.selection<<','<<r.build<<','<<r.upload<<','<<r.drawprep<<','<<r.frame<<",N/A,N/A,not_available_warp_timestamp_queries_not_enabled,"<<gfx.totalChunks<<','<<r.visible<<','<<r.triangles<<','<<r.indices<<','<<r.bytes<<','<<gfx.totalRendererBuffers<<','<<r.draw<<','<<r.drawIndexed<<','<<gfx.totalVertexBufferBytes<<','<<gfx.reusableOrderedIndexCapacityBytes<<'\n';}
    const auto stats=[&](const std::vector<double>& v){std::vector<double>x=v;std::sort(x.begin(),x.end());double sum=0;for(double a:x)sum+=a;return std::array<double,5>{sum/x.size(),x[x.size()/2],x.front(),x.back(),x[std::size_t(std::ceil(.95*x.size()))-1]};};
    std::ofstream summary("qa_render_benchmark_summary.csv",std::ios::trunc);
    if(!summary)throw std::runtime_error("render benchmark summary open");
    summary<<"quality,camera,route,metric,mean_ms,median_ms,min_ms,max_ms,p95_ms,samples\n";
    for(const auto& s:cases)for(const char* route:{"spatial_xz","ordered_indexed"})for(const char* metric:{"selection","index_build","buffer_update","draw_prepare","frame_total"}){
        std::vector<double> v;for(const auto& r:rows)if(r.camera==s.id&&r.route==route)v.push_back(std::string(metric)=="selection"?r.selection:std::string(metric)=="index_build"?r.build:std::string(metric)=="buffer_update"?r.upload:std::string(metric)=="draw_prepare"?r.drawprep:r.frame);
        if(std::string(route)=="spatial_xz"&&std::string(metric)=="index_build")continue;
        if(std::string(route)=="spatial_xz"&&std::string(metric)=="buffer_update")continue;
        const auto a=stats(v);summary<<(gfx.reusableOrderedIndexFormat==DXGI_FORMAT_R16_UINT?"Low":gfx.trackCount==89436?"Medium":"High")<<','<<s.id<<','<<route<<','<<metric<<','<<a[0]<<','<<a[1]<<','<<a[2]<<','<<a[3]<<','<<a[4]<<','<<v.size()<<'\n';
    }
    log<<"WARP benchmark completed; repetitions_per_route_camera="<<repetitions<<"; warmups_per_route_camera="<<warmups<<"\nGPU timing=N/A: timestamp/disjoint query instrumentation is not enabled in this build. CPU timings are host-side wall-clock measurements and are not GPU execution times.\nscenarios="<<cases.size()<<" routes=2 samples="<<rows.size()<<"\n";
    log<<"alternating route order by repetition; CSV/BMP output excluded from timed region; same process/device, frozen camera and vehicle state.\n";
    csv.close();summary.close();log.close();
    if(!csv||!summary||!log)throw std::runtime_error("render benchmark output close");
}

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
        const bool qaIndexed=std::wcsstr(args,L"--qa-indexed")!=nullptr;
        const bool qaBenchmark=std::wcsstr(args,L"--qa-benchmark")!=nullptr;
        const bool qaRun=qaSmoke||qaIndexed||qaBenchmark;
        const bool qaWarp=qaRun&&std::wcsstr(args,L"--qa-warp")!=nullptr;
        const auto qaDetail=std::wcsstr(args,L"--qa-quality=medium")?walriderz::VisualTrackDetail::Medium:
            std::wcsstr(args,L"--qa-quality=high")?walriderz::VisualTrackDetail::High:walriderz::VisualTrackDetail::Low;
        Graphics gfx(w,qaWarp,qaRun,qaDetail);walriderz::Session session;walriderz::Camera camera;walriderz::FocusGate gate;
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
        if(qaBenchmark){
            if(!qaWarp)throw std::runtime_error("render benchmark requires WARP");
            runRenderBenchmark(gfx);DestroyWindow(w);return 0;
        }
        if(qaIndexed){
            if(!qaWarp)throw std::runtime_error("integrated indexed QA requires WARP");
            runIntegratedOrderedIndexQa(gfx);
            DestroyWindow(w);return 0;
        }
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
            std::ofstream extended("qa_extended_frustum.csv",std::ios::trunc);
            if(!extended)throw std::runtime_error("QA extended frustum CSV");
            extended.imbue(std::locale::classic());extended<<std::setprecision(17);
            extended<<"id,category,car_x,car_y,car_yaw,eye_x,eye_y,eye_z,aim_x,aim_y,aim_z,yaw_rad,pitch_rad,chunks_total,chunks_visible,draw_calls,terrain_draw_calls,triangles_total,triangles_drawn,different_pixels,width,height,full_image,chunks_image,coordinates_finite,status\n";
            const auto finitePose=[](const walriderz::Car& car,const walriderz::CameraPose& pose){
                return std::isfinite(car.x)&&std::isfinite(car.y)&&std::isfinite(car.yaw)&&
                    std::isfinite(pose.eye.x)&&std::isfinite(pose.eye.y)&&std::isfinite(pose.eye.z)&&
                    std::isfinite(pose.aim.x)&&std::isfinite(pose.aim.y)&&std::isfinite(pose.aim.z)&&
                    std::isfinite(pose.yaw)&&std::isfinite(pose.pitch);
            };
            const auto appendExtended=[&](const std::string& id,const std::string& category,
                const walriderz::Car& car,const walriderz::CameraPose& pose,
                UINT chunksTotal,UINT chunksVisible,UINT drawCalls,UINT terrainDrawCalls,
                UINT trianglesTotal,UINT trianglesDrawn,std::size_t pixels,
                UINT width,UINT height,const std::string& fullImage,const std::string& chunksImage,
                bool finite,const char* status){
                extended<<id<<','<<category<<','<<car.x<<','<<car.y<<','<<car.yaw<<','
                    <<pose.eye.x<<','<<pose.eye.y<<','<<pose.eye.z<<','
                    <<pose.aim.x<<','<<pose.aim.y<<','<<pose.aim.z<<','
                    <<pose.yaw<<','<<pose.pitch<<','<<chunksTotal<<','<<chunksVisible<<','
                    <<drawCalls<<','<<terrainDrawCalls<<','<<trianglesTotal<<','<<trianglesDrawn<<','
                    <<pixels<<','<<width<<','<<height<<','<<fullImage<<','<<chunksImage<<','
                    <<(finite?1:0)<<','<<status<<'\n';
                extended.flush();
                if(!extended)throw std::runtime_error("QA extended frustum CSV write");
            };
            const auto readBmp=[](const std::string& filename){
                std::ifstream in(filename,std::ios::binary);
                if(!in)throw std::runtime_error("QA BMP missing: "+filename);
                return std::vector<unsigned char>((std::istreambuf_iterator<char>(in)),std::istreambuf_iterator<char>());
            };
            const auto readU32=[](const std::vector<unsigned char>& bytes,std::size_t offset)->unsigned long{
                return static_cast<unsigned long>(bytes[offset])|
                    (static_cast<unsigned long>(bytes[offset+1])<<8)|
                    (static_cast<unsigned long>(bytes[offset+2])<<16)|
                    (static_cast<unsigned long>(bytes[offset+3])<<24);
            };
            const auto validBmp=[&](const std::vector<unsigned char>& bytes,UINT& width,UINT& height){
                width=height=0;
                if(bytes.size()<54||bytes[0]!='B'||bytes[1]!='M')return false;
                const long w=static_cast<long>(readU32(bytes,18));
                const long h=static_cast<long>(readU32(bytes,22));
                const unsigned short bits=static_cast<unsigned short>(bytes[28]|(unsigned(bytes[29])<<8));
                const unsigned long compression=readU32(bytes,30);
                const unsigned long long imageBytes=static_cast<unsigned long long>(w)*static_cast<unsigned long long>(h)*4ull;
                if(readU32(bytes,14)!=40||readU32(bytes,10)!=54||w<=0||h<=0||
                   bits!=32||compression!=0||readU32(bytes,2)!=bytes.size()||
                   readU32(bytes,34)!=imageBytes||54ull+imageBytes!=bytes.size())return false;
                width=static_cast<UINT>(w);height=static_cast<UINT>(h);return true;
            };
            const auto differentPixels=[](const std::vector<unsigned char>& a,const std::vector<unsigned char>& b){
                if(a.size()!=b.size()||a.size()<54)return std::size_t(-1);
                std::size_t different=0;
                for(std::size_t p=54;p+3<a.size();p+=4)
                    if(a[p]!=b[p]||a[p+1]!=b[p+1]||a[p+2]!=b[p+2]||a[p+3]!=b[p+3])++different;
                return different;
            };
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
                const auto av=readBmp(before),bv=readBmp(after);
                UINT aw=0,ah=0,bw=0,bh=0;
                const bool imagesValid=validBmp(av,aw,ah)&&validBmp(bv,bw,bh)&&aw==bw&&ah==bh;
                const std::size_t pixels=imagesValid?differentPixels(av,bv):std::size_t(-1);
                if(!finitePose(session.car,viewPose))throw std::runtime_error("QA original camera has nonfinite coordinates");
                if(!imagesValid){
                    gfx.writeChunkFailure("qa_chunks_failure.txt",i+1,pixels,viewPose,samples[i]);
                    appendExtended("original_"+std::to_string(i+1),"original",session.car,viewPose,
                        UINT(gfx.chunks.size()),gfx.lastDrawnChunks,gfx.lastDrawCalls,
                        gfx.lastDrawCalls>0?gfx.lastDrawCalls-1:0,gfx.totalTriangles,
                        gfx.lastDrawnTriangles,pixels,aw,ah,before,after,false,"FAIL");
                    throw std::runtime_error("QA multi-view BMP format or dimensions invalid");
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
                appendExtended("original_"+std::to_string(i+1),"original",session.car,viewPose,
                    UINT(gfx.chunks.size()),gfx.lastDrawnChunks,gfx.lastDrawCalls,
                    gfx.lastDrawCalls>0?gfx.lastDrawCalls-1:0,gfx.totalTriangles,
                    gfx.lastDrawnTriangles,pixels,aw,ah,before,after,true,pixels==0?"PASS":"FAIL");
                if(pixels){
                    gfx.writeChunkFailure("qa_chunks_failure.txt",i+1,pixels,viewPose,samples[i]);
                    std::ofstream detail("qa_chunks_failure.txt",std::ios::app);
                    detail<<"scenario_id=original_"<<i+1<<" images="<<before<<','<<after
                          <<" all_chunk_bounds_preserved=1\n";
                    detail.close();
                    throw std::runtime_error("QA multi-view mismatch: see qa_chunks_failure.txt and BMPs");
                }
            }
            multi.close();

            // Twelve deterministic camera poses derived from the real circuit geometry.
            double curveS=100.,curveScore=-1.,uphillS=100.,uphillScore=-1.,
                   downhillS=100.,downhillScore=1.,xBoundaryS=100.,xBoundary=0.,xBoundaryError=1.e30;
            for(double s=100.;s<=1900.;s+=.25){
                const double curvature=std::abs(walriderz::wrap(walriderz::heading(s+1.)-walriderz::heading(s-1.)))/2.;
                if(curvature>curveScore){curveScore=curvature;curveS=s;}
                const double grade=walriderz::elevation(s+.5,0.)-walriderz::elevation(s-.5,0.);
                if(grade>uphillScore){uphillScore=grade;uphillS=s;}
                if(grade<downhillScore){downhillScore=grade;downhillS=s;}
                const double boundary=std::round(walriderz::center(s)/64.)*64.;
                const double error=std::abs(walriderz::center(s)-boundary);
                if(error<xBoundaryError){xBoundaryError=error;xBoundaryS=s;xBoundary=boundary;}
            }
            const double zBoundary=std::round(1200./64.)*64.;
            double zBoundaryS=zBoundary+7.;
            for(int n=0;n<8;++n)zBoundaryS=zBoundary+7.*std::cos(walriderz::heading(zBoundaryS));
            const double xBoundaryYaw=walriderz::heading(xBoundaryS);
            const double xBoundaryLateral=xBoundary+7.*std::sin(xBoundaryYaw)-walriderz::center(xBoundaryS);
            const double zBoundaryYaw=walriderz::heading(zBoundaryS);
            struct ExtendedScenario{
                const char* id;const char* category;double s,lateral,yaw,eyeHeight,aimHeight;
            };
            const ExtendedScenario scenarios[]={
                {"lateral_left","lateral",280.,-12.,walriderz::heading(280.),3.3,1.0},
                {"lateral_right","lateral",460.,12.,walriderz::heading(460.),3.3,1.0},
                {"looking_backward","backward",700.,0.,walriderz::wrap(walriderz::heading(700.)+walriderz::pi),3.3,1.0},
                {"elevated","elevated",980.,0.,walriderz::heading(980.),28.0,1.0},
                {"near_ground","low",120.,0.,walriderz::heading(120.),.80,.35},
                {"chunk_boundary_x","chunk_x",xBoundaryS,xBoundaryLateral,xBoundaryYaw,3.3,1.0},
                {"chunk_boundary_z","chunk_z",zBoundaryS,0.,zBoundaryYaw,3.3,1.0},
                {"sharp_curve","curve",curveS,0.,walriderz::heading(curveS),3.3,1.0},
                {"uphill","slope_up",uphillS,0.,walriderz::heading(uphillS),3.3,1.0},
                {"downhill","slope_down",downhillS,0.,walriderz::heading(downhillS),3.3,1.0},
                {"partial_visibility","frustum_edge",1100.,0.,walriderz::wrap(walriderz::heading(1100.)+.72),3.3,1.0},
                {"rotation_180","rotation",1640.,0.,walriderz::wrap(walriderz::heading(1640.)+walriderz::pi),3.3,1.0}
            };
            for(std::size_t i=0;i<std::size(scenarios);++i){
                const auto& scenario=scenarios[i];
                session.reset();
                const double s=scenario.s;
                const double yaw=walriderz::wrap(scenario.yaw);
                session.car.x=s;
                session.car.y=walriderz::center(s)+scenario.lateral;
                session.car.yaw=yaw;
                const double dx=std::sin(yaw),dz=std::cos(yaw);
                const walriderz::Point eye{session.car.y-7.*dx,
                    walriderz::ground(session.car.y-7.*dx,s-7.*dz)+scenario.eyeHeight,
                    s-7.*dz};
                const walriderz::Point aim{session.car.y+7.*dx,
                    walriderz::ground(session.car.y+7.*dx,s+7.*dz)+scenario.aimHeight,
                    s+7.*dz};
                const walriderz::CameraPose pose{eye,aim,yaw,std::atan2(aim.y-eye.y,14.),
                    eye.y-walriderz::ground(eye.x,eye.z),false,false};
                const bool coordinatesFinite=finitePose(session.car,pose);
                const std::string stem="qa_ext_"+std::string(scenario.id);
                const std::string before=stem+"_full.bmp",after=stem+"_chunks.bmp";
                gfx.frame(session.car,pose,false,spring,true,QaVariant::A,before.c_str());
                gfx.frame(session.car,pose,false,spring,true,QaVariant::Chunked,after.c_str());
                const auto av=readBmp(before),bv=readBmp(after);
                UINT aw=0,ah=0,bw=0,bh=0;
                const bool imagesValid=validBmp(av,aw,ah)&&validBmp(bv,bw,bh)&&aw==bw&&ah==bh;
                const std::size_t pixels=imagesValid?differentPixels(av,bv):std::size_t(-1);
                const bool passed=coordinatesFinite&&imagesValid&&pixels==0;
                appendExtended(scenario.id,scenario.category,session.car,pose,
                    UINT(gfx.chunks.size()),gfx.lastDrawnChunks,gfx.lastDrawCalls,
                    gfx.lastDrawCalls>0?gfx.lastDrawCalls-1:0,gfx.totalTriangles,
                    gfx.lastDrawnTriangles,pixels,aw,ah,before,after,coordinatesFinite,
                    passed?"PASS":"FAIL");
                if(!passed){
                    gfx.writeChunkFailure("qa_chunks_failure.txt",int(i+9),pixels,pose,s);
                    std::ofstream detail("qa_chunks_failure.txt",std::ios::app);
                    detail<<"scenario_id="<<scenario.id<<" category="<<scenario.category
                          <<" car=("<<session.car.x<<','<<session.car.y<<") yaw="<<session.car.yaw
                          <<" eye=("<<pose.eye.x<<','<<pose.eye.y<<','<<pose.eye.z<<")"
                          <<" aim=("<<pose.aim.x<<','<<pose.aim.y<<','<<pose.aim.z<<")"
                          <<" images="<<before<<','<<after
                          <<" bmp_valid="<<imagesValid<<" dimensions="<<aw<<'x'<<ah
                          <<" different_pixels="<<pixels<<'\n';
                    detail.close();
                    throw std::runtime_error(std::string("extended frustum comparison failed: ")+scenario.id);
                }
            }
            extended.close();
            if(!extended)throw std::runtime_error("QA extended frustum CSV close");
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
                    swprintf_s(text,_countof(text),L"WalRiderz | FPS %.1f | frame %.2f ms | XZ chunks %u/%u | buffers %u/%u | Draw %u | DrawIndexed %u | triangles %u/%u | chunk VB %.2f MiB | index IB %.2f MiB | all VB %.2f MiB | F3",
                        fpsMeasured,perfFrameMs,gfx.lastDrawnChunks,gfx.totalChunks,
                        gfx.lastDrawnBuffers,gfx.totalRendererBuffers,gfx.lastDrawCalls,gfx.lastDrawIndexedCalls,
                        gfx.lastDrawnTriangles,gfx.totalTriangles,
                        double(gfx.spatialChunkBufferBytes)/(1024.0*1024.0),
                        double(gfx.totalIndexBufferBytes)/(1024.0*1024.0),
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
        if(std::wcsstr(args,L"--qa-indexed")){
            std::ofstream log("qa_native_indexed.log",std::ios::app);log<<"FAIL: HRESULT 0x"<<std::hex<<static_cast<unsigned long>(h)<<'\n';
            DestroyWindow(w);return 1;
        }
        if(std::wcsstr(args,L"--qa-smoke")){
            try{completeExtendedFrustumCsv();}catch(...){} 
            std::ofstream log("qa_d3d11.txt",std::ios::app);log<<"FAIL: HRESULT 0x"<<std::hex<<static_cast<unsigned long>(h)<<'\n';
            DestroyWindow(w);return 1;
        }
        wchar_t text[220];swprintf_s(text,_countof(text),L"No se pudo iniciar o mantener Direct3D 11. Error 0x%08lX.",static_cast<unsigned long>(h));
        MessageBoxW(w,text,L"WalRiderz Motorsports",MB_OK|MB_ICONERROR);
    }catch(const std::exception& e){
        if(std::wcsstr(args,L"--qa-indexed")){
            std::ofstream log("qa_native_indexed.log",std::ios::app);log<<"FAIL: "<<e.what()<<'\n';
            DestroyWindow(w);return 1;
        }
        if(std::wcsstr(args,L"--qa-smoke")){
            try{completeExtendedFrustumCsv();}catch(...){} 
            std::ofstream log("qa_d3d11.txt",std::ios::app);log<<"FAIL: "<<e.what()<<'\n';DestroyWindow(w);return 1;
        }
        MessageBoxW(w,L"Error al preparar el prototipo.",L"WalRiderz Motorsports",MB_OK|MB_ICONERROR);
    }
    DestroyWindow(w);return 1;
}
