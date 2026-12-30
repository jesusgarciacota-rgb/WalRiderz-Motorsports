#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <d3d11.h>
#include <DirectXMath.h>
#include <wrl/client.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>
#include "visual_track.hpp"
#include "chunk_traceability_test.hpp"
#include "../camera.hpp"
#include "../session.hpp"
#include "../prototype_vs.h"
#include "../prototype_ps.h"

using Microsoft::WRL::ComPtr;
using namespace DirectX;
using walriderz::Vertex;
namespace {
constexpr UINT W=960,H=540;
constexpr float CHUNK_SIZE=64.f;
constexpr std::size_t PIXEL_X=574,PIXEL_Y=200;
using Clock=std::chrono::steady_clock;
void check(HRESULT hr,const char* what){if(FAILED(hr))throw std::runtime_error(std::string(what)+" HRESULT="+std::to_string(static_cast<unsigned long>(hr)));}
struct Bounds { XMFLOAT3 lo{},hi{}; };
struct Frame { std::vector<unsigned char> rgba; };
struct Scenario { std::string id; walriderz::CameraPose pose; walriderz::Car car; };
struct GpuSample { double ms{}; bool valid{}; };

bool outsidePlane(const XMFLOAT4& p,int plane){
    switch(plane){
        case 0:return p.x < -p.w;
        case 1:return p.x > p.w;
        case 2:return p.y < -p.w;
        case 3:return p.y > p.w;
        case 4:return p.z < 0.f;
        default:return p.z > p.w;
    }
}
bool inFrustum(const Bounds& b,FXMMATRIX vp){
    XMFLOAT4 p[8];int n=0;
    for(int x=0;x<2;++x)for(int y=0;y<2;++y)for(int z=0;z<2;++z){
        const auto v=XMVectorSet(x?b.hi.x:b.lo.x,y?b.hi.y:b.lo.y,z?b.hi.z:b.lo.z,1.f);
        XMStoreFloat4(&p[n++],XMVector4Transform(v,vp));
    }
    for(int plane=0;plane<6;++plane){
        bool allOutside=true;
        for(const auto& q:p)if(!outsidePlane(q,plane)){allOutside=false;break;}
        if(allOutside)return false;
    }
    return true;
}
bool sameVertex(const Vertex&a,const Vertex&b){
    return a.x==b.x&&a.y==b.y&&a.z==b.z&&a.r==b.r&&a.g==b.g&&a.b==b.b;
}
std::size_t diffPixels(const Frame&a,const Frame&b){
    if(a.rgba.size()!=b.rgba.size())return std::numeric_limits<std::size_t>::max();
    std::size_t n=0;
    for(std::size_t p=0;p+3<a.rgba.size();p+=4)
        if(a.rgba[p]!=b.rgba[p]||a.rgba[p+1]!=b.rgba[p+1]||
           a.rgba[p+2]!=b.rgba[p+2])++n;
    return n;
}
void writeBmp(const std::string& name,const Frame& f){
    BITMAPFILEHEADER fh{};BITMAPINFOHEADER ih{};
    const DWORD bytes=DWORD(W*H*4);
    fh.bfType=0x4d42;fh.bfOffBits=sizeof(fh)+sizeof(ih);fh.bfSize=fh.bfOffBits+bytes;
    ih.biSize=sizeof(ih);ih.biWidth=LONG(W);ih.biHeight=LONG(H);
    ih.biPlanes=1;ih.biBitCount=32;ih.biCompression=BI_RGB;ih.biSizeImage=bytes;
    std::ofstream out(name,std::ios::binary|std::ios::trunc);
    if(!out)throw std::runtime_error("cannot open BMP "+name);
    out.write(reinterpret_cast<const char*>(&fh),sizeof(fh));
    out.write(reinterpret_cast<const char*>(&ih),sizeof(ih));
    std::vector<unsigned char> row(W*4);
    for(UINT y=H;y>0;--y){
        const auto* src=f.rgba.data()+std::size_t(y-1)*W*4;
        for(UINT x=0;x<W;++x){
            row[x*4]=src[x*4+2];row[x*4+1]=src[x*4+1];
            row[x*4+2]=src[x*4];row[x*4+3]=255;
        }
        out.write(reinterpret_cast<const char*>(row.data()),std::streamsize(row.size()));
    }
    if(!out)throw std::runtime_error("BMP write failed "+name);
}
std::vector<Scenario> scenarios(){
    std::vector<Scenario> out;
    const double samples[]={0.,120.,280.,460.,700.,980.,1380.,1850.};
    for(int i=0;i<8;++i){
        walriderz::Session session;walriderz::Camera camera;
        session.reset();const double s=samples[i];
        session.car.x=s;session.car.y=walriderz::center(s);
        session.car.yaw=walriderz::heading(s);camera.reset(session.car.yaw);
        out.push_back({"original_"+std::to_string(i+1),camera.pose(session.car),session.car});
    }
    for(const auto& item:std::array<std::pair<const char*,std::pair<double,double>>,2>{{
        {"lateral_left",{280.,-12.}},{"lateral_right",{460.,12.}}
    }}){
        const double s=item.second.first,lat=item.second.second;
        walriderz::Session session;session.reset();
        session.car.x=s;session.car.y=walriderz::center(s)+lat;
        session.car.yaw=walriderz::heading(s);
        const double yaw=session.car.yaw,dx=std::sin(yaw),dz=std::cos(yaw);
        const double carY=session.car.y;
        const walriderz::Point eye{carY-7.*dx,walriderz::ground(carY-7.*dx,s-7.*dz)+3.3,s-7.*dz};
        const walriderz::Point aim{carY+7.*dx,walriderz::ground(carY+7.*dx,s+7.*dz)+1.,s+7.*dz};
        const walriderz::CameraPose pose{eye,aim,yaw,std::atan2(aim.y-eye.y,14.),
            eye.y-walriderz::ground(eye.x,eye.z),false,false};
        out.push_back({item.first,pose,session.car});
    }
    return out;
}
struct IndexBuild {
    std::vector<std::uint32_t> full;
    std::vector<Bounds> bounds;
    std::vector<walriderz::ChunkKey> triangleKeys;
};
IndexBuild buildIndices(const walriderz::VisualTrackMesh& mesh){
    if(mesh.vertices.empty()||mesh.vertices.size()%3)throw std::runtime_error("source mesh is not a triangle list");
    IndexBuild out;
    out.full.resize(mesh.vertices.size());
    for(std::size_t i=0;i<out.full.size();++i)out.full[i]=static_cast<std::uint32_t>(i);
    out.bounds.reserve(mesh.chunks.size());
    for(const auto& c:mesh.chunks){
        if(c.triangles.empty()||c.triangles.size()%3)throw std::runtime_error("invalid partition chunk");
        float minY=c.triangles.front().y,maxY=minY;
        for(const auto& v:c.triangles){minY=(std::min)(minY,v.y);maxY=(std::max)(maxY,v.y);}
        out.bounds.push_back({{c.minX,minY,c.minZ},{c.maxX,maxY,c.maxZ}});
    }
    out.triangleKeys.reserve(mesh.vertices.size()/3);
    for(std::size_t i=0;i<mesh.vertices.size();i+=3){
        const auto& a=mesh.vertices[i];const auto& b=mesh.vertices[i+1];const auto& c=mesh.vertices[i+2];
        out.triangleKeys.push_back(walriderz::chunk_trace_test::keyFor(a,b,c,CHUNK_SIZE));
    }
    return out;
}
std::vector<std::uint32_t> buildFiltered(const IndexBuild& data,const walriderz::VisualTrackMesh& mesh,FXMMATRIX vp,std::size_t& visibleChunks){
    std::map<walriderz::ChunkKey,bool> visible;
    visibleChunks=0;
    for(std::size_t i=0;i<mesh.chunks.size();++i){
        const bool yes=inFrustum(data.bounds[i],vp);
        visible[mesh.chunks[i].key]=yes;
        if(yes)++visibleChunks;
    }
    std::vector<std::uint32_t> filtered;
    filtered.reserve(data.full.size());
    for(std::size_t tri=0;tri<data.triangleKeys.size();++tri){
        const auto found=visible.find(data.triangleKeys[tri]);
        if(found==visible.end())throw std::runtime_error("triangle has no spatial chunk");
        if(found->second){
            const auto first=static_cast<std::uint32_t>(tri*3);
            filtered.push_back(first);filtered.push_back(first+1);filtered.push_back(first+2);
        }
    }
    return filtered;
}
bool validOrderedIndices(const std::vector<std::uint32_t>& indices,std::size_t vertexCount,
                         const std::vector<std::uint32_t>& expected){
    if(indices.size()%3||indices.size()!=expected.size())return false;
    for(std::size_t i=0;i<indices.size();++i)
        if(indices[i]>=vertexCount||indices[i]!=expected[i])return false;
    return true;
}
bool reject(const std::vector<std::uint32_t>& bad,std::size_t vertexCount,const std::vector<std::uint32_t>& expected){
    return !validOrderedIndices(bad,vertexCount,expected);
}
bool validSpatialKeys(const std::vector<walriderz::ChunkKey>& keys,const std::vector<walriderz::ChunkKey>& expected){
    if(keys.size()!=expected.size())return false;
    for(std::size_t i=0;i<keys.size();++i)
        if(keys[i].x!=expected[i].x||keys[i].z!=expected[i].z)return false;
    return true;
}
void runNegativeTests(const std::vector<std::uint32_t>& full,std::size_t vertexCount,
                      const std::vector<walriderz::ChunkKey>& triangleKeys){
    auto bad=full;bad[0]=static_cast<std::uint32_t>(vertexCount);
    if(!reject(bad,vertexCount,full))throw std::runtime_error("negative out-of-range index not rejected");
    std::cout<<"PASS negative out_of_range_index\n";
    bad=full;bad.pop_back();
    if(!reject(bad,vertexCount,full))throw std::runtime_error("negative incomplete triangle not rejected");
    std::cout<<"PASS negative incomplete_triangle\n";
    bad=full;bad[3]=bad[0];bad[4]=bad[1];bad[5]=bad[2];
    if(!reject(bad,vertexCount,full))throw std::runtime_error("negative duplicate triangle not rejected");
    std::cout<<"PASS negative duplicate_triangle\n";
    bad=full;bad.erase(bad.begin(),bad.begin()+3);
    if(!reject(bad,vertexCount,full))throw std::runtime_error("negative missing triangle not rejected");
    std::cout<<"PASS negative missing_triangle\n";
    bad=full;std::swap(bad[0],bad[3]);
    if(!reject(bad,vertexCount,full))throw std::runtime_error("negative global order not rejected");
    std::cout<<"PASS negative global_order\n";
    auto badKeys=triangleKeys;badKeys[0].x+=1;
    if(validSpatialKeys(badKeys,triangleKeys))throw std::runtime_error("negative spatial chunk association not rejected");
    std::cout<<"PASS negative spatial_index_association\n";
}
class WarpRenderer {
    ComPtr<ID3D11Device> dev;ComPtr<ID3D11DeviceContext> ctx;
    ComPtr<ID3D11Texture2D> color,depth,staging;
    ComPtr<ID3D11RenderTargetView> rtv;ComPtr<ID3D11DepthStencilView> dsv;
    ComPtr<ID3D11VertexShader> vs;ComPtr<ID3D11PixelShader> ps;
    ComPtr<ID3D11InputLayout> layout;ComPtr<ID3D11RasterizerState> raster;
    ComPtr<ID3D11Buffer> constants,vertices,fullIndices,dynamicIndices;
    ComPtr<ID3D11Query> disjoint,start,end;
    DXGI_FORMAT indexFormat=DXGI_FORMAT_R32_UINT;
    UINT indexBytes=4;
    std::size_t vertexCount{};
    void createBuffer(const void* data,UINT bytes,UINT bind, D3D11_USAGE usage,UINT cpu,
                      ComPtr<ID3D11Buffer>& target){
        D3D11_BUFFER_DESC d{};d.ByteWidth=bytes;d.Usage=usage;d.BindFlags=bind;d.CPUAccessFlags=cpu;
        D3D11_SUBRESOURCE_DATA init{};init.pSysMem=data;
        check(dev->CreateBuffer(&d,data?&init:nullptr,target.GetAddressOf()),"CreateBuffer");
    }
    void bind(FXMMATRIX vp){
        ID3D11RenderTargetView* rt=rtv.Get();ctx->OMSetRenderTargets(1,&rt,dsv.Get());
        const D3D11_VIEWPORT viewport{0,0,float(W),float(H),0,1};ctx->RSSetViewports(1,&viewport);
        ctx->RSSetState(raster.Get());ctx->IASetInputLayout(layout.Get());
        ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        ctx->VSSetShader(vs.Get(),nullptr,0);ctx->PSSetShader(ps.Get(),nullptr,0);
        XMFLOAT4X4 matrix{};XMStoreFloat4x4(&matrix,vp);
        ctx->UpdateSubresource(constants.Get(),0,nullptr,&matrix,0,0);
        ID3D11Buffer* cb=constants.Get();ctx->VSSetConstantBuffers(0,1,&cb);
        UINT stride=sizeof(Vertex),offset=0;ID3D11Buffer* vb=vertices.Get();
        ctx->IASetVertexBuffers(0,1,&vb,&stride,&offset);
    }
    Frame read(){
        ctx->OMSetRenderTargets(0,nullptr,nullptr);ctx->CopyResource(staging.Get(),color.Get());
        D3D11_MAPPED_SUBRESOURCE m{};check(ctx->Map(staging.Get(),0,D3D11_MAP_READ,0,&m),"Map staging");
        Frame f;f.rgba.resize(std::size_t(W)*H*4);
        const auto* src=static_cast<const unsigned char*>(m.pData);
        for(UINT y=0;y<H;++y)std::memcpy(f.rgba.data()+std::size_t(y)*W*4,src+std::size_t(y)*m.RowPitch,W*4);
        ctx->Unmap(staging.Get(),0);return f;
    }
    GpuSample finishGpuTimer(){
        ctx->End(end.Get());ctx->End(disjoint.Get());ctx->Flush();
        D3D11_QUERY_DATA_TIMESTAMP_DISJOINT d{};UINT64 a=0,b=0;
        while(ctx->GetData(disjoint.Get(),&d,sizeof(d),0)==S_FALSE)Sleep(0);
        while(ctx->GetData(start.Get(),&a,sizeof(a),0)==S_FALSE)Sleep(0);
        while(ctx->GetData(end.Get(),&b,sizeof(b),0)==S_FALSE)Sleep(0);
        if(d.Disjoint||!d.Frequency||b<a)return {};
        return {double(b-a)*1000.0/double(d.Frequency),true};
    }
public:
    WarpRenderer(const std::vector<Vertex>& mesh,const std::vector<std::uint32_t>& full,bool low){
        const D3D_FEATURE_LEVEL fl=D3D_FEATURE_LEVEL_11_0;
        check(D3D11CreateDevice(nullptr,D3D_DRIVER_TYPE_WARP,nullptr,0,&fl,1,D3D11_SDK_VERSION,
            dev.GetAddressOf(),nullptr,ctx.GetAddressOf()),"D3D11 WARP device");
        check(dev->CreateVertexShader(g_vs,sizeof(g_vs),nullptr,vs.GetAddressOf()),"vertex shader");
        check(dev->CreatePixelShader(g_ps,sizeof(g_ps),nullptr,ps.GetAddressOf()),"pixel shader");
        const D3D11_INPUT_ELEMENT_DESC elements[]={
            {"POSITION",0,DXGI_FORMAT_R32G32B32_FLOAT,0,UINT(offsetof(Vertex,x)),D3D11_INPUT_PER_VERTEX_DATA,0},
            {"COLOR",0,DXGI_FORMAT_R32G32B32_FLOAT,0,UINT(offsetof(Vertex,r)),D3D11_INPUT_PER_VERTEX_DATA,0}};
        check(dev->CreateInputLayout(elements,2,g_vs,sizeof(g_vs),layout.GetAddressOf()),"input layout");
        D3D11_RASTERIZER_DESC rd{};rd.FillMode=D3D11_FILL_SOLID;rd.CullMode=D3D11_CULL_NONE;rd.DepthClipEnable=TRUE;
        check(dev->CreateRasterizerState(&rd,raster.GetAddressOf()),"rasterizer");
        D3D11_BUFFER_DESC cb{};cb.ByteWidth=sizeof(XMFLOAT4X4);cb.Usage=D3D11_USAGE_DEFAULT;cb.BindFlags=D3D11_BIND_CONSTANT_BUFFER;
        check(dev->CreateBuffer(&cb,nullptr,constants.GetAddressOf()),"constant buffer");
        D3D11_TEXTURE2D_DESC td{};td.Width=W;td.Height=H;td.MipLevels=1;td.ArraySize=1;td.SampleDesc.Count=1;
        td.Format=DXGI_FORMAT_R8G8B8A8_UNORM;td.Usage=D3D11_USAGE_DEFAULT;td.BindFlags=D3D11_BIND_RENDER_TARGET;
        check(dev->CreateTexture2D(&td,nullptr,color.GetAddressOf()),"color target");
        check(dev->CreateRenderTargetView(color.Get(),nullptr,rtv.GetAddressOf()),"RTV");
        td.Format=DXGI_FORMAT_D24_UNORM_S8_UINT;td.BindFlags=D3D11_BIND_DEPTH_STENCIL;
        check(dev->CreateTexture2D(&td,nullptr,depth.GetAddressOf()),"D24 depth");
        check(dev->CreateDepthStencilView(depth.Get(),nullptr,dsv.GetAddressOf()),"DSV");
        td.Format=DXGI_FORMAT_R8G8B8A8_UNORM;td.Usage=D3D11_USAGE_STAGING;td.BindFlags=0;td.CPUAccessFlags=D3D11_CPU_ACCESS_READ;
        check(dev->CreateTexture2D(&td,nullptr,staging.GetAddressOf()),"staging");
        D3D11_QUERY_DESC q{};q.Query=D3D11_QUERY_TIMESTAMP_DISJOINT;check(dev->CreateQuery(&q,disjoint.GetAddressOf()),"query disjoint");
        q.Query=D3D11_QUERY_TIMESTAMP;check(dev->CreateQuery(&q,start.GetAddressOf()),"query start");
        check(dev->CreateQuery(&q,end.GetAddressOf()),"query end");
        vertexCount=mesh.size();
        if(vertexCount>UINT_MAX/sizeof(Vertex))throw std::runtime_error("vertex buffer overflow");
        createBuffer(mesh.data(),UINT(mesh.size()*sizeof(Vertex)),D3D11_BIND_VERTEX_BUFFER,D3D11_USAGE_IMMUTABLE,0,vertices);
        indexFormat=low?DXGI_FORMAT_R16_UINT:DXGI_FORMAT_R32_UINT;indexBytes=low?2u:4u;
        std::vector<std::uint16_t> shortIndices;
        const void* fullData=full.data();
        if(low){
            shortIndices.reserve(full.size());
            for(const auto i:full){if(i>UINT16_MAX)throw std::runtime_error("R16 index truncation");shortIndices.push_back(static_cast<std::uint16_t>(i));}
            fullData=shortIndices.data();
        }
        const UINT fullBytes=UINT(full.size()*indexBytes);
        createBuffer(fullData,fullBytes,D3D11_BIND_INDEX_BUFFER,D3D11_USAGE_IMMUTABLE,0,fullIndices);
        createBuffer(nullptr,fullBytes,D3D11_BIND_INDEX_BUFFER,D3D11_USAGE_DYNAMIC,D3D11_CPU_ACCESS_WRITE,dynamicIndices);
    }
    Frame render(FXMMATRIX vp,int mode,const std::vector<std::uint32_t>& filtered,GpuSample& gpu,double& uploadMs,std::size_t& bytesUploaded){
        const float clear[4]={.42f,.60f,.76f,1.f};
        ctx->ClearRenderTargetView(rtv.Get(),clear);ctx->ClearDepthStencilView(dsv.Get(),D3D11_CLEAR_DEPTH,1.f,0);
        bind(vp);
        if(mode==0){
            ctx->Begin(disjoint.Get());ctx->End(start.Get());
            ctx->Draw(UINT(vertexCount),0);
        }else if(mode==1){
            ctx->Begin(disjoint.Get());ctx->End(start.Get());
            ctx->IASetIndexBuffer(fullIndices.Get(),indexFormat,0);
            ctx->DrawIndexed(UINT(vertexCount),0,0);
        }else{
            const auto begin=Clock::now();
            D3D11_MAPPED_SUBRESOURCE mapped{};
            check(ctx->Map(dynamicIndices.Get(),0,D3D11_MAP_WRITE_DISCARD,0,&mapped),"Map dynamic index buffer");
            if(indexBytes==2){
                auto* dst=static_cast<std::uint16_t*>(mapped.pData);
                for(std::size_t i=0;i<filtered.size();++i){
                    if(filtered[i]>UINT16_MAX)throw std::runtime_error("filtered R16 index truncation");
                    dst[i]=static_cast<std::uint16_t>(filtered[i]);
                }
            }else if(!filtered.empty())std::memcpy(mapped.pData,filtered.data(),filtered.size()*sizeof(std::uint32_t));
            ctx->Unmap(dynamicIndices.Get(),0);
            uploadMs=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
            if(filtered.size()>vertexCount)throw std::runtime_error("filtered index count exceeds dynamic buffer capacity");
            bytesUploaded=filtered.size()*indexBytes;
            ctx->Begin(disjoint.Get());ctx->End(start.Get());
            ctx->IASetIndexBuffer(dynamicIndices.Get(),indexFormat,0);
            ctx->DrawIndexed(UINT(filtered.size()),0,0);
        }
        gpu=finishGpuTimer();return read();
    }
    UINT indexByteWidth(std::size_t count)const{return UINT(count*indexBytes);}
    UINT indexElementBytes()const{return indexBytes;}
};
template<class IndexT> void checkFormatCapacity(const std::vector<std::uint32_t>& full){
    for(const auto i:full)if(i>static_cast<std::uint64_t>((std::numeric_limits<IndexT>::max)()))
        throw std::runtime_error("index format cannot represent full vertex range");
}
template<class IndexT> std::vector<IndexT> convertIndices(const std::vector<std::uint32_t>& src){
    std::vector<IndexT> out;out.reserve(src.size());
    for(auto i:src){if(i>static_cast<std::uint64_t>((std::numeric_limits<IndexT>::max)()))throw std::runtime_error("index truncation");out.push_back(static_cast<IndexT>(i));}
    return out;
}
DirectX::XMMATRIX matrixFor(const Scenario& s){
    const auto vec=[](walriderz::Point p){return XMVectorSet(float(p.x),float(p.y),float(p.z),1.f);};
    const auto view=XMMatrixLookAtLH(vec(s.pose.eye),vec(s.pose.aim),XMVectorSet(0,1,0,0));
    return view*XMMatrixPerspectiveFovLH(XM_PI/3.f,float(W)/float(H),.1f,1350.f);
}
}
int main(){
    try{
        std::ofstream csv("qa_dynamic_index_order.csv",std::ios::trunc);
        if(!csv)throw std::runtime_error("cannot open dynamic index CSV");
        csv<<"quality,camera,chunks_total,chunks_visible,triangles_total,triangles_selected,indices_full,indices_filtered,index_format,index_bytes_full,index_bytes_filtered,drawindexed_calls,build_cpu_ms,upload_cpu_ms,gpu_ms_full,gpu_ms_filtered,gpu_timing,bytes_uploaded,vertex_buffer_bytes,index_buffer_bytes_requested,all_buffer_bytes_requested,diff_A_pixels,diff_B_pixels,diff_C_pixels,lateral_reference_r,lateral_reference_g,lateral_reference_b,lateral_full_r,lateral_full_g,lateral_full_b,lateral_filtered_r,lateral_filtered_g,lateral_filtered_b,lateral_pixel_check,status\n";
        bool allPass=true;
        const auto cases=scenarios();
        for(const auto quality:{walriderz::VisualTrackDetail::Low,walriderz::VisualTrackDetail::Medium,walriderz::VisualTrackDetail::High}){
            const auto mesh=walriderz::makeVisualTrack(quality);
            if(mesh.vertices.size()!=std::size_t(quality==walriderz::VisualTrackDetail::Low?44718:quality==walriderz::VisualTrackDetail::Medium?89436:178872))
                throw std::runtime_error("unexpected vertex count for quality");
            const auto trace=walriderz::chunk_trace_test::buildTrace(mesh.vertices,mesh.chunks,CHUNK_SIZE);
            if(!walriderz::chunk_trace_test::validateTrace(mesh.vertices,trace,CHUNK_SIZE))
                throw std::runtime_error("spatial trace identity failed");
            const auto data=buildIndices(mesh);
            if(data.full.size()!=mesh.vertices.size()||mesh.vertices.size()%3)
                throw std::runtime_error("full index count mismatch");
            for(std::size_t i=0;i<data.full.size();++i)
                if(data.full[i]!=i)throw std::runtime_error("full index order mismatch");
            if(quality==walriderz::VisualTrackDetail::Low)runNegativeTests(data.full,mesh.vertices.size(),data.triangleKeys);
            const bool low=quality==walriderz::VisualTrackDetail::Low;
            if(low)checkFormatCapacity<std::uint16_t>(data.full);else checkFormatCapacity<std::uint32_t>(data.full);
            const auto qname=low?"Low":quality==walriderz::VisualTrackDetail::Medium?"Medium":"High";
            WarpRenderer renderer(mesh.vertices,data.full,low);
            const std::size_t vertexBytes=mesh.vertices.size()*sizeof(Vertex);
            const std::size_t fullIndexBytes=data.full.size()*(low?2u:4u);
            bool qualityPass=true;
            for(const auto& scenario:cases){
                const auto vp=matrixFor(scenario);
                std::size_t visibleChunks=0;
                const auto buildStart=Clock::now();
                const auto filtered=buildFiltered(data,mesh,vp,visibleChunks);
                const double buildMs=std::chrono::duration<double,std::milli>(Clock::now()-buildStart).count();
                std::vector<std::uint32_t> expected;
                expected.reserve(filtered.size());
                for(std::size_t t=0;t<data.triangleKeys.size();++t){
                    bool visible=false;
                    for(std::size_t c=0;c<mesh.chunks.size();++c)
                        if(mesh.chunks[c].key.x==data.triangleKeys[t].x&&mesh.chunks[c].key.z==data.triangleKeys[t].z){
                            visible=inFrustum(data.bounds[c],vp);break;
                        }
                    if(visible){const auto first=static_cast<std::uint32_t>(t*3);expected.insert(expected.end(),{first,first+1,first+2});}
                }
                if(!validOrderedIndices(filtered,mesh.vertices.size(),expected))
                    throw std::runtime_error("filtered indices are not exact visible-triangle subsequence");
                double uploadMs=0.;std::size_t bytesUploaded=0;GpuSample gpuA{},gpuB{},gpuC{};
                const auto original=renderer.render(vp,0,filtered,gpuA,uploadMs,bytesUploaded);
                const auto full=renderer.render(vp,1,filtered,gpuB,uploadMs,bytesUploaded);
                const auto selected=renderer.render(vp,2,filtered,gpuC,uploadMs,bytesUploaded);
                const auto da=diffPixels(original,full),db=diffPixels(full,selected),dc=diffPixels(original,selected);
                const std::string stem=std::string("qa_dynamic_")+qname+"_"+scenario.id;
                writeBmp(stem+"_original.bmp",original);writeBmp(stem+"_full_index.bmp",full);writeBmp(stem+"_filtered_index.bmp",selected);
                std::array<unsigned,3> pixelReference{},pixelFull{},pixelFiltered{};
                if(scenario.id=="lateral_right"){
                    const auto readPixel=[](const Frame& frame){
                        const auto off=(PIXEL_Y*W+PIXEL_X)*4;
                        return std::array<unsigned,3>{frame.rgba[off],frame.rgba[off+1],frame.rgba[off+2]};
                    };
                    pixelReference=readPixel(original);
                    pixelFull=readPixel(full);
                    pixelFiltered=readPixel(selected);
                }
                const bool historicalLowPixel= !low ||
                    pixelReference==std::array<unsigned,3>{38,43,48};
                const bool pixelExpected=scenario.id!="lateral_right"||
                    (pixelReference==pixelFull&&pixelReference==pixelFiltered&&historicalLowPixel);
                const bool passed=da==0&&db==0&&dc==0&&pixelExpected;
                qualityPass=qualityPass&&passed;
                const auto fmt=low?"R16_UINT":"R32_UINT";
                const std::size_t filteredBytes=filtered.size()*(low?2u:4u);
                const bool gpuValid=gpuA.valid&&gpuB.valid&&gpuC.valid;
                const double gpuFull=gpuB.valid?gpuB.ms:0.,gpuFiltered=gpuC.valid?gpuC.ms:0.;
                csv<<qname<<','<<scenario.id<<','<<mesh.chunks.size()<<','<<visibleChunks<<','
                   <<data.triangleKeys.size()<<','<<filtered.size()/3<<','<<data.full.size()<<','<<filtered.size()<<','
                   <<fmt<<','<<fullIndexBytes<<','<<filteredBytes<<",2,"<<std::fixed<<std::setprecision(6)
                   <<buildMs<<','<<uploadMs<<','<<gpuFull<<','<<gpuFiltered<<','
                   <<(gpuValid?"MEASURED":"UNAVAILABLE")<<','<<bytesUploaded<<','
                   <<vertexBytes<<','<<(2*fullIndexBytes)<<','
                   <<(vertexBytes+2*fullIndexBytes)<<','
                   <<da<<','<<db<<','<<dc<<','
                   <<pixelReference[0]<<','<<pixelReference[1]<<','<<pixelReference[2]<<','
                   <<pixelFull[0]<<','<<pixelFull[1]<<','<<pixelFull[2]<<','
                   <<pixelFiltered[0]<<','<<pixelFiltered[1]<<','<<pixelFiltered[2]<<','
                   <<(pixelExpected?"PASS":"FAIL")<<','<<(passed?"PASS":"FAIL")<<'\n';
                csv.flush();
                std::cout<<qname<<' '<<scenario.id<<" visible_chunks="<<visibleChunks
                         <<" selected_triangles="<<filtered.size()/3
                         <<" diff(A,B,C)="<<da<<','<<db<<','<<dc
                         <<" GPU="<<(gpuValid?"measured":"unavailable")
                         <<" lateral_pixel_reference="<<pixelReference[0]<<','<<pixelReference[1]<<','<<pixelReference[2]
                         <<" lateral_pixel_full="<<pixelFull[0]<<','<<pixelFull[1]<<','<<pixelFull[2]
                         <<" lateral_pixel_filtered="<<pixelFiltered[0]<<','<<pixelFiltered[1]<<','<<pixelFiltered[2]
                         <<" pixel_check="<<(pixelExpected?"PASS":"FAIL")
                         <<" status="<<(passed?"PASS":"FAIL")<<'\n';
                if(!passed)allPass=false;
                if(scenario.id=="lateral_right"&&!pixelExpected)allPass=false;
            }
            if(mesh.chunks.size()!=61)throw std::runtime_error("expected 61 XZ chunks");
            std::cout<<"PASS geometry quality="<<qname<<" vertices="<<mesh.vertices.size()
                     <<" chunks="<<mesh.chunks.size()<<" index_format="<<(low?"R16_UINT":"R32_UINT")<<'\n';
            if(!qualityPass)allPass=false;
        }
        csv.close();if(!csv)throw std::runtime_error("CSV close failed");
        if(!allPass)throw std::runtime_error("one or more full-frame comparisons differ");
        std::cout<<"PASS dynamic index order experiment: all 30 camera/quality cases, 0 differing pixels.\n";
        return 0;
    }catch(const std::exception& e){
        std::cerr<<"FAIL dynamic index order experiment: "<<e.what()<<'\n';
        return 1;
    }
}
