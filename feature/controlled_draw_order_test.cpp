#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <d3d11.h>
#include <DirectXMath.h>
#include <wrl/client.h>
#include <algorithm>
#include <array>
#include <cstddef>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
#include "visual_track.hpp"
#include "../camera.hpp"
#include "../prototype_vs.h"
#include "../prototype_ps.h"

using Microsoft::WRL::ComPtr;
using namespace DirectX;
using walriderz::Vertex;
namespace {
constexpr UINT W=960,H=540,PX=574,PY=200;
constexpr std::size_t ASPHALT=7296,CURB=7300;
constexpr std::array<unsigned char,3> REF_A{38,43,48},REF_C{224,41,31};
void check(HRESULT h,const char* s){if(FAILED(h))throw std::runtime_error(s);}
struct Color{unsigned char r{},g{},b{};};
bool equal(Color a,Color b){return a.r==b.r&&a.g==b.g&&a.b==b.b;}
struct Test{const char* name;int order;int draws;bool control;};
struct Frame{Color pixel;std::vector<unsigned char> rgba;};
class Diagnostic{
    ComPtr<ID3D11Device> dev;ComPtr<ID3D11DeviceContext> ctx;
    ComPtr<ID3D11Texture2D> target,depth,staging;
    ComPtr<ID3D11RenderTargetView> rtv;ComPtr<ID3D11DepthStencilView> dsv;
    ComPtr<ID3D11VertexShader> vs;ComPtr<ID3D11PixelShader> ps;
    ComPtr<ID3D11InputLayout> layout;ComPtr<ID3D11RasterizerState> raster;
    ComPtr<ID3D11Buffer> constants,oneAB,oneBA;
    std::array<ComPtr<ID3D11Buffer>,2> single;
    XMFLOAT4X4 wvp{};
    ComPtr<ID3D11Buffer> buffer(const std::vector<Vertex>& v){
        D3D11_BUFFER_DESC d{};d.ByteWidth=UINT(v.size()*sizeof(Vertex));
        d.Usage=D3D11_USAGE_IMMUTABLE;d.BindFlags=D3D11_BIND_VERTEX_BUFFER;
        D3D11_SUBRESOURCE_DATA init{};init.pSysMem=v.data();
        ComPtr<ID3D11Buffer> b;check(dev->CreateBuffer(&d,&init,b.GetAddressOf()),"vertex buffer");return b;
    }
    void bind(){
        ID3D11RenderTargetView* r=rtv.Get();ctx->OMSetRenderTargets(1,&r,dsv.Get());
        const D3D11_VIEWPORT vp{0,0,float(W),float(H),0,1};ctx->RSSetViewports(1,&vp);
        ctx->RSSetState(raster.Get());ctx->IASetInputLayout(layout.Get());
        ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        ctx->VSSetShader(vs.Get(),nullptr,0);ctx->PSSetShader(ps.Get(),nullptr,0);
        ID3D11Buffer* cb=constants.Get();ctx->VSSetConstantBuffers(0,1,&cb);
        ctx->UpdateSubresource(constants.Get(),0,nullptr,&wvp,0,0);
    }
    void draw(ID3D11Buffer* b){
        UINT stride=sizeof(Vertex),offset=0;ctx->IASetVertexBuffers(0,1,&b,&stride,&offset);ctx->Draw(3,0);
    }
    Frame read(){
        ctx->OMSetRenderTargets(0,nullptr,nullptr);
        ctx->CopyResource(staging.Get(),target.Get());
        D3D11_MAPPED_SUBRESOURCE m{};check(ctx->Map(staging.Get(),0,D3D11_MAP_READ,0,&m),"map staging");
        Frame f;f.rgba.resize(std::size_t(W)*H*4);
        const auto* src=static_cast<const unsigned char*>(m.pData);
        for(UINT y=0;y<H;++y)std::copy_n(src+std::size_t(y)*m.RowPitch,W*4,f.rgba.data()+std::size_t(y)*W*4);
        const auto* p=f.rgba.data()+(std::size_t(PY)*W+PX)*4;f.pixel={p[0],p[1],p[2]};
        ctx->Unmap(staging.Get(),0);return f;
    }
public:
    Diagnostic(){
        const D3D_FEATURE_LEVEL fl=D3D_FEATURE_LEVEL_11_0;
        check(D3D11CreateDevice(nullptr,D3D_DRIVER_TYPE_WARP,nullptr,0,&fl,1,D3D11_SDK_VERSION,
              dev.GetAddressOf(),nullptr,ctx.GetAddressOf()),"create WARP device");
        check(dev->CreateVertexShader(g_vs,sizeof(g_vs),nullptr,vs.GetAddressOf()),"vertex shader");
        check(dev->CreatePixelShader(g_ps,sizeof(g_ps),nullptr,ps.GetAddressOf()),"pixel shader");
        const D3D11_INPUT_ELEMENT_DESC e[]={
            {"POSITION",0,DXGI_FORMAT_R32G32B32_FLOAT,0,UINT(offsetof(Vertex,x)),D3D11_INPUT_PER_VERTEX_DATA,0},
            {"COLOR",0,DXGI_FORMAT_R32G32B32_FLOAT,0,UINT(offsetof(Vertex,r)),D3D11_INPUT_PER_VERTEX_DATA,0}};
        check(dev->CreateInputLayout(e,2,g_vs,sizeof(g_vs),layout.GetAddressOf()),"input layout");
        D3D11_RASTERIZER_DESC rd{};rd.FillMode=D3D11_FILL_SOLID;rd.CullMode=D3D11_CULL_NONE;rd.DepthClipEnable=TRUE;
        check(dev->CreateRasterizerState(&rd,raster.GetAddressOf()),"raster state");
        D3D11_BUFFER_DESC cb{};cb.ByteWidth=sizeof(XMFLOAT4X4);cb.Usage=D3D11_USAGE_DEFAULT;cb.BindFlags=D3D11_BIND_CONSTANT_BUFFER;
        check(dev->CreateBuffer(&cb,nullptr,constants.GetAddressOf()),"constant buffer");
        D3D11_TEXTURE2D_DESC td{};td.Width=W;td.Height=H;td.MipLevels=1;td.ArraySize=1;td.SampleDesc.Count=1;
        td.Format=DXGI_FORMAT_R8G8B8A8_UNORM;td.Usage=D3D11_USAGE_DEFAULT;td.BindFlags=D3D11_BIND_RENDER_TARGET;
        check(dev->CreateTexture2D(&td,nullptr,target.GetAddressOf()),"color target");
        check(dev->CreateRenderTargetView(target.Get(),nullptr,rtv.GetAddressOf()),"RTV");
        td.Format=DXGI_FORMAT_D24_UNORM_S8_UINT;td.BindFlags=D3D11_BIND_DEPTH_STENCIL;
        check(dev->CreateTexture2D(&td,nullptr,depth.GetAddressOf()),"D24 depth");
        check(dev->CreateDepthStencilView(depth.Get(),nullptr,dsv.GetAddressOf()),"DSV");
        td.Format=DXGI_FORMAT_R8G8B8A8_UNORM;td.Usage=D3D11_USAGE_STAGING;td.BindFlags=0;td.CPUAccessFlags=D3D11_CPU_ACCESS_READ;
        check(dev->CreateTexture2D(&td,nullptr,staging.GetAddressOf()),"staging target");

        const auto mesh=walriderz::makeVisualTrack(walriderz::VisualTrackDetail::Low).vertices;
        if((CURB*3+2)>=mesh.size()||(ASPHALT*3+2)>=mesh.size())throw std::runtime_error("triangle index outside makeVisualTrack");
        std::vector<Vertex> a(mesh.begin()+ASPHALT*3,mesh.begin()+ASPHALT*3+3);
        std::vector<Vertex> c(mesh.begin()+CURB*3,mesh.begin()+CURB*3+3);
        single[0]=buffer(a);single[1]=buffer(c);
        std::vector<Vertex> ab=a;ab.insert(ab.end(),c.begin(),c.end());oneAB=buffer(ab);
        std::vector<Vertex> ba=c;ba.insert(ba.end(),a.begin(),a.end());oneBA=buffer(ba);

        // Exact lateral_right scenario construction used by the frustum test.
        const double s=460.,lat=12.,yaw=walriderz::heading(s),dx=std::sin(yaw),dz=std::cos(yaw);
        const double carY=walriderz::center(s)+lat;
        const walriderz::Point eye{carY-7.*dx,walriderz::ground(carY-7.*dx,s-7.*dz)+3.3,s-7.*dz};
        const walriderz::Point aim{carY+7.*dx,walriderz::ground(carY+7.*dx,s+7.*dz)+1.,s+7.*dz};
        const auto view=XMMatrixLookAtLH(XMVectorSet(float(eye.x),float(eye.y),float(eye.z),1),
            XMVectorSet(float(aim.x),float(aim.y),float(aim.z),1),XMVectorSet(0,1,0,0));
        const auto projection=XMMatrixPerspectiveFovLH(XM_PI/3.f,float(W)/float(H),.1f,1350.f);
        XMStoreFloat4x4(&wvp,view*projection);
    }
    Frame render(const Test& t){
        const float clear[4]={.42f,.60f,.76f,1.f};
        ctx->ClearRenderTargetView(rtv.Get(),clear);
        ctx->ClearDepthStencilView(dsv.Get(),D3D11_CLEAR_DEPTH,1.f,0);
        bind();
        if(t.control)draw(single[t.order].Get());
        else if(t.draws==1){
            ID3D11Buffer* b=t.order==0?oneAB.Get():oneBA.Get();
            UINT stride=sizeof(Vertex),offset=0;ctx->IASetVertexBuffers(0,1,&b,&stride,&offset);ctx->Draw(6,0);
        }else if(t.order==0){draw(single[0].Get());draw(single[1].Get());}
        else{draw(single[1].Get());draw(single[0].Get());}
        ctx->Flush();return read();
    }
    void bmp(const std::string& file,const std::vector<unsigned char>& rgba){
        BITMAPFILEHEADER fh{};BITMAPINFOHEADER ih{};const DWORD n=W*H*4;
        fh.bfType=0x4d42;fh.bfOffBits=sizeof(fh)+sizeof(ih);fh.bfSize=fh.bfOffBits+n;
        ih.biSize=sizeof(ih);ih.biWidth=W;ih.biHeight=H;ih.biPlanes=1;ih.biBitCount=32;ih.biCompression=BI_RGB;ih.biSizeImage=n;
        std::ofstream out(file,std::ios::binary|std::ios::trunc);
        out.write(reinterpret_cast<const char*>(&fh),sizeof(fh));out.write(reinterpret_cast<const char*>(&ih),sizeof(ih));
        std::vector<unsigned char> row(W*4);
        for(UINT y=H;y>0;--y){const auto* p=rgba.data()+std::size_t(y-1)*W*4;
            for(UINT x=0;x<W;++x){row[x*4]=p[x*4+2];row[x*4+1]=p[x*4+1];row[x*4+2]=p[x*4];row[x*4+3]=255;}
            out.write(reinterpret_cast<const char*>(row.data()),row.size());}
        if(!out)throw std::runtime_error("BMP write: "+file);
    }
};
}
int main(){
    try{
        std::cout<<"[DRAW-ORDER] WARP 960x540 pixel=(574,200)\n";
        Diagnostic d;
        const Test tests[]={{"A",0,1,false},{"B",1,1,false},{"C",0,2,false},{"D",1,2,false},
                            {"control_7296",0,1,true},{"control_7300",1,1,true}};
        std::ofstream csv("qa_controlled_draw_order.csv",std::ios::trunc);
        if(!csv)throw std::runtime_error("CSV open");
        csv<<"variant,repeat,triangle_order,draw_calls,rgb_r,rgb_g,rgb_b,diff_asphalt_ref,diff_curb_ref,deterministic,status\n";
        bool allStable=true;
        for(const auto& t:tests){
            Color first{};bool initialized=false,stable=true;Frame last;
            for(int n=1;n<=10;++n){
                last=d.render(t);
                if(!initialized){first=last.pixel;initialized=true;}else if(!equal(first,last.pixel))stable=false;
                const bool da=last.pixel.r!=REF_A[0]||last.pixel.g!=REF_A[1]||last.pixel.b!=REF_A[2];
                const bool dc=last.pixel.r!=REF_C[0]||last.pixel.g!=REF_C[1]||last.pixel.b!=REF_C[2];
                const std::string order=t.control?(t.order==0?"7296":"7300"):(t.order==0?"7296>7300":"7300>7296");
                csv<<t.name<<','<<n<<','<<order<<','<<(t.control?1:t.draws)<<','
                   <<unsigned(last.pixel.r)<<','<<unsigned(last.pixel.g)<<','<<unsigned(last.pixel.b)<<','
                   <<da<<','<<dc<<','<<stable<<','<<(stable?"PASS":"NONDETERMINISTIC")<<'\n';
                csv.flush();
            }
            const std::string name=std::string("qa_draw_order_")+t.name+".bmp";d.bmp(name,last.rgba);
            allStable=allStable&&stable;
            std::cout<<t.name<<" RGB="<<unsigned(last.pixel.r)<<','<<unsigned(last.pixel.g)<<','<<unsigned(last.pixel.b)
                     <<" deterministic="<<(stable?"PASS":"FAIL")<<" "<<name<<'\n';
        }
        csv.close();if(!csv)throw std::runtime_error("CSV close");
        if(!allStable)throw std::runtime_error("non-deterministic WARP pixel values");
        std::cout<<"[DRAW-ORDER] PASS: 60 real WARP samples, CSV and six BMPs.\n";return 0;
    }catch(const std::exception& e){std::cerr<<"[DRAW-ORDER] FAIL: "<<e.what()<<'\n';return 1;}
}
