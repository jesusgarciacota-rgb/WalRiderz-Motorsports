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

void check(HRESULT h) {
    if (FAILED(h)) throw h;
}

extern bool focusLost;

LRESULT CALLBACK windowProc(
    HWND w,
    UINT m,
    WPARAM a,
    LPARAM b
) {
    if (m == WM_KILLFOCUS)
        focusLost = true;

    if (m == WM_DESTROY) {
        PostQuitMessage(0);
        return 0;
    }

    return DefWindowProcW(w, m, a, b);
}

bool focusLost = false;

bool held(int k) {
    return (GetAsyncKeyState(k) & 0x8000) != 0;
}

// --------------------------------------------------
// GEOMETRIA PROVISIONAL DEL VEHICULO
// --------------------------------------------------

std::vector<Vertex> makeProxy() {

    std::vector<Vertex> mesh;

    auto ellipsoid = [&](float ox, float oy, float oz,
                     float x, float y, float z,
                     float red, float green, float blue) {
        float ox,
        float oy,
        float oz,
        float x,
        float y,
        float z,
        float red,
        float green,
        float blue
    ) {

        auto p = [&](double a, double b) {

            const float l = float(
                .70 + .30 * std::max(0., std::sin(a))
            );

            return Vertex{
                ox + x * float(std::cos(a) * std::cos(b)),
                oy + y * float(std::sin(a)),
                oz + z * float(std::cos(a) * std::sin(b)),
                red * l,
                green * l,
                blue * l
            };
        };

        for (int i = 0; i < 12; ++i) {
            for (int j = 0; j < 32; ++j) {

                const double a =
                    i * XM_PI / 12 - XM_PIDIV2;

                const double b =
                    j * XM_2PI / 32;

                const double da = XM_PI / 12;
                const double db = XM_2PI / 32;

                const Vertex v = p(a, b);
                const Vertex w = p(a + da, b);
                const Vertex t = p(a, b + db);
                const Vertex u = p(a + da, b + db);

                mesh.insert(
                    mesh.end(),
                    {v, t, w, t, u, w}
                );
            }
        }
    };

    ellipsoid(
        0, .63f, 0,
        .98f, .44f, 2.25f,
        .83f, .19f, .12f
    );

    ellipsoid(
        0, .98f, -.12f,
        .72f, .39f, 1.14f,
        .14f, .22f, .28f
    );

    for (float x : {-.8f, .8f}) {
        for (float z : {-1.35f, 1.28f}) {

            ellipsoid(
                x, .34f, z,
                .19f, .34f, .34f,
                .06f, .07f, .08f
            );
        }
    }

    return mesh;
}

// --------------------------------------------------
// RENDERIZADOR DIRECT3D 11
// --------------------------------------------------

struct Graphics {

    ComPtr<ID3D11Device> dev;
    ComPtr<ID3D11DeviceContext> ctx;
    ComPtr<IDXGISwapChain> swap;

    ComPtr<ID3D11RenderTargetView> color;
    ComPtr<ID3D11DepthStencilView> depth;

    ComPtr<ID3D11VertexShader> vs;
    ComPtr<ID3D11PixelShader> ps;
    ComPtr<ID3D11InputLayout> layout;

    ComPtr<ID3D11Buffer> track;
    ComPtr<ID3D11Buffer> proxy;
    ComPtr<ID3D11Buffer> constants;

    ComPtr<ID3D11RasterizerState> raster;

    UINT trackCount{};
    UINT proxyCount{};
    UINT width{};
    UINT height{};

    // ----------------------------------------------
    // CREAR BUFFER DE VERTICES
    // ----------------------------------------------

    ComPtr<ID3D11Buffer> upload(
        const std::vector<Vertex>& v
    ) {

        D3D11_BUFFER_DESC b{};

        b.ByteWidth = UINT(
            sizeof(Vertex) * v.size()
        );

        b.Usage = D3D11_USAGE_IMMUTABLE;
        b.BindFlags = D3D11_BIND_VERTEX_BUFFER;

        D3D11_SUBRESOURCE_DATA data{};
        data.pSysMem = v.data();

        ComPtr<ID3D11Buffer> buf;

        check(
            dev->CreateBuffer(
                &b,
                &data,
                buf.GetAddressOf()
            )
        );

        return buf;
    }

    // ----------------------------------------------
    // INICIALIZACION GRAFICA
    // ----------------------------------------------

    explicit Graphics(HWND window, bool qaWarp) {

        DXGI_SWAP_CHAIN_DESC d{};

        d.BufferDesc.Format =
            DXGI_FORMAT_R8G8B8A8_UNORM;

        d.SampleDesc.Count = 1;

        d.BufferUsage =
            DXGI_USAGE_RENDER_TARGET_OUTPUT;

        d.BufferCount = 2;
        d.OutputWindow = window;
        d.Windowed = TRUE;
        d.SwapEffect = DXGI_SWAP_EFFECT_DISCARD;

        const D3D_FEATURE_LEVEL f =
            D3D_FEATURE_LEVEL_11_0;

        check(
            D3D11CreateDeviceAndSwapChain(
                nullptr,
                qaWarp
                    ? D3D_DRIVER_TYPE_WARP
                    : D3D_DRIVER_TYPE_HARDWARE,
                nullptr,
                0,
                &f,
                1,
                D3D11_SDK_VERSION,
                &d,
                swap.GetAddressOf(),
                dev.GetAddressOf(),
                nullptr,
                ctx.GetAddressOf()
            )
        );

        check(
            dev->CreateVertexShader(
                g_vs,
                sizeof g_vs,
                nullptr,
                vs.GetAddressOf()
            )
        );

        check(
            dev->CreatePixelShader(
                g_ps,
                sizeof g_ps,
                nullptr,
                ps.GetAddressOf()
            )
        );

        const D3D11_INPUT_ELEMENT_DESC a[] = {

            {
                "POSITION",
                0,
                DXGI_FORMAT_R32G32B32_FLOAT,
                0,
                UINT(offsetof(Vertex, x)),
                D3D11_INPUT_PER_VERTEX_DATA,
                0
            },

            {
                "COLOR",
                0,
                DXGI_FORMAT_R32G32B32_FLOAT,
                0,
                UINT(offsetof(Vertex, r)),
                D3D11_INPUT_PER_VERTEX_DATA,
                0
            }
        };

        check(
            dev->CreateInputLayout(
                a,
                2,
                g_vs,
                sizeof g_vs,
                layout.GetAddressOf()
            )
        );

        D3D11_RASTERIZER_DESC rd{};

        rd.FillMode = D3D11_FILL_SOLID;
        rd.CullMode = D3D11_CULL_NONE;
        rd.DepthClipEnable = TRUE;

        check(
            dev->CreateRasterizerState(
                &rd,
                raster.GetAddressOf()
            )
        );

        D3D11_BUFFER_DESC cb{};

        cb.ByteWidth = sizeof(XMFLOAT4X4);
        cb.Usage = D3D11_USAGE_DEFAULT;

        cb.BindFlags =
            D3D11_BIND_CONSTANT_BUFFER;

        check(
            dev->CreateBuffer(
                &cb,
                nullptr,
                constants.GetAddressOf()
            )
        );

        // ------------------------------------------
        // NUEVA GEOMETRIA PROCEDURAL
        // ------------------------------------------

        const auto visualTrack =
            walriderz::makeVisualTrack(
                walriderz::VisualTrackDetail::Low
            );

        const auto& t = visualTrack.vertices;

        const auto p = makeProxy();

        trackCount = UINT(t.size());
        proxyCount = UINT(p.size());

        track = upload(t);
        proxy = upload(p);

        // Los chunks ya se generan en visualTrack.
        // Su renderizado independiente queda pendiente.
    }

    // ----------------------------------------------
    // REDIMENSIONAR VENTANA
    // ----------------------------------------------

    void resize(UINT w, UINT h) {

        if (width == w && height == h)
            return;

        ctx->OMSetRenderTargets(
            0,
            nullptr,
            nullptr
        );

        color.Reset();
        depth.Reset();

        check(
            swap->ResizeBuffers(
                0,
                w,
                h,
                DXGI_FORMAT_UNKNOWN,
                0
            )
        );

        ComPtr<ID3D11Texture2D> tex;

        check(
            swap->GetBuffer(
                0,
                IID_PPV_ARGS(tex.GetAddressOf())
            )
        );

        check(
            dev->CreateRenderTargetView(
                tex.Get(),
                nullptr,
                color.GetAddressOf()
            )
        );

        tex.Reset();

        D3D11_TEXTURE2D_DESC d{};

        d.Width = w;
        d.Height = h;
        d.MipLevels = 1;
        d.ArraySize = 1;

        d.Format =
            DXGI_FORMAT_D24_UNORM_S8_UINT;

        d.SampleDesc.Count = 1;

        d.BindFlags =
            D3D11_BIND_DEPTH_STENCIL;

        check(
            dev->CreateTexture2D(
                &d,
                nullptr,
                tex.GetAddressOf()
            )
        );

        check(
            dev->CreateDepthStencilView(
                tex.Get(),
                nullptr,
                depth.GetAddressOf()
            )
        );

        width = w;
        height = h;
    }

    // ----------------------------------------------
    // DIBUJAR GEOMETRIA
    // ----------------------------------------------

    void draw(
        ID3D11Buffer* vb,
        UINT n,
        FXMMATRIX m
    ) {

        XMFLOAT4X4 data;

        XMStoreFloat4x4(&data, m);

        ctx->UpdateSubresource(
            constants.Get(),
            0,
            nullptr,
            &data,
            0,
            0
        );

        UINT stride = sizeof(Vertex);
        UINT offset = 0;

        ctx->IASetVertexBuffers(
            0,
            1,
            &vb,
            &stride,
            &offset
        );

        ctx->Draw(n, 0);
    }

    // ----------------------------------------------
    // CAPTURA BMP PARA GITHUB ACTIONS
    // ----------------------------------------------

    void captureBmp(const char* filename) {

        ComPtr<ID3D11Texture2D> back;
        ComPtr<ID3D11Texture2D> staging;

        check(
            swap->GetBuffer(
                0,
                IID_PPV_ARGS(back.GetAddressOf())
            )
        );

        D3D11_TEXTURE2D_DESC desc{};

        back->GetDesc(&desc);

        if (
            desc.Format !=
            DXGI_FORMAT_R8G8B8A8_UNORM
        ) {
            throw std::runtime_error(
                "QA screenshot format"
            );
        }

        desc.Usage = D3D11_USAGE_STAGING;
        desc.BindFlags = 0;

        desc.CPUAccessFlags =
            D3D11_CPU_ACCESS_READ;

        desc.MiscFlags = 0;

        check(
            dev->CreateTexture2D(
                &desc,
                nullptr,
                staging.GetAddressOf()
            )
        );

        ctx->CopyResource(
            staging.Get(),
            back.Get()
        );

        D3D11_MAPPED_SUBRESOURCE mapped{};

        check(
            ctx->Map(
                staging.Get(),
                0,
                D3D11_MAP_READ,
                0,
                &mapped
            )
        );

        try {

            BITMAPFILEHEADER file{};
            BITMAPINFOHEADER info{};

            const unsigned long bytes =
                desc.Width * desc.Height * 4;

            file.bfType = 0x4D42;

            file.bfOffBits =
                sizeof(file) + sizeof(info);

            file.bfSize =
                file.bfOffBits + bytes;

            info.biSize = sizeof(info);

            info.biWidth =
                LONG(desc.Width);

            info.biHeight =
                LONG(desc.Height);

            info.biPlanes = 1;
            info.biBitCount = 32;

            info.biCompression = BI_RGB;
            info.biSizeImage = bytes;

            std::ofstream out(
                filename,
                std::ios::binary |
                std::ios::trunc
            );

            out.write(
                reinterpret_cast<const char*>(&file),
                sizeof(file)
            );

            out.write(
                reinterpret_cast<const char*>(&info),
                sizeof(info)
            );

            std::vector<unsigned char> row(
                desc.Width * 4
            );

            for (
                UINT y = desc.Height;
                y > 0;
                --y
            ) {

                const auto* src =
                    static_cast<const unsigned char*>(
                        mapped.pData
                    ) + (y - 1) * mapped.RowPitch;

                for (
                    UINT x = 0;
                    x < desc.Width;
                    ++x
                ) {

                    row[x * 4] =
                        src[x * 4 + 2];

                    row[x * 4 + 1] =
                        src[x * 4 + 1];

                    row[x * 4 + 2] =
                        src[x * 4];

                    row[x * 4 + 3] = 255;
                }

                out.write(
                    reinterpret_cast<const char*>(
                        row.data()
                    ),
                    row.size()
                );
            }

            if (!out) {
                throw std::runtime_error(
                    "QA screenshot write"
                );
            }

        } catch (...) {

            ctx->Unmap(
                staging.Get(),
                0
            );

            throw;
        }

        ctx->Unmap(
            staging.Get(),
            0
        );
    }

    // ----------------------------------------------
    // RENDERIZAR FOTOGRAMA
    // ----------------------------------------------

    XMFLOAT2 frame(
        const walriderz::Car& car,
        const walriderz::CameraPose& pose,
        bool vsync,
        const walriderz::Suspension* suspension,
        bool capture = false
    ) {

        const float bg[] = {
            .42f,
            .60f,
            .76f,
            1
        };

        ctx->ClearRenderTargetView(
            color.Get(),
            bg
        );

        ctx->ClearDepthStencilView(
            depth.Get(),
            D3D11_CLEAR_DEPTH,
            1,
            0
        );

        ID3D11RenderTargetView* cv =
            color.Get();

        ctx->OMSetRenderTargets(
            1,
            &cv,
            depth.Get()
        );

        const D3D11_VIEWPORT vp{
            0,
            0,
            float(width),
            float(height),
            0,
            1
        };

        ctx->RSSetViewports(1, &vp);
        ctx->RSSetState(raster.Get());

        ctx->IASetInputLayout(
            layout.Get()
        );

        ctx->IASetPrimitiveTopology(
            D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST
        );

        ctx->VSSetShader(
            vs.Get(),
            nullptr,
            0
        );

        ctx->PSSetShader(
            ps.Get(),
            nullptr,
            0
        );

        ID3D11Buffer* cb =
            constants.Get();

        ctx->VSSetConstantBuffers(
            0,
            1,
            &cb
        );

        const float sx = float(car.y);
        const float sz = float(car.x);
        const float yaw = float(car.yaw);

        const float sy = float(
            walriderz::elevation(
                car.x,
                car.y - walriderz::center(car.x)
            )
        );

        const auto vec = [](walriderz::Point p) {

            return XMVectorSet(
                float(p.x),
                float(p.y),
                float(p.z),
                1
            );
        };

        const auto view =
            XMMatrixLookAtLH(
                vec(pose.eye),
                vec(pose.aim),
                XMVectorSet(0, 1, 0, 0)
            );

        // ------------------------------------------
        // PROYECCION CORREGIDA
        // ------------------------------------------

        const auto vpMatrix =
            view * XMMatrixPerspectiveFovLH(
                DirectX::XM_PI / 3.0f,
                float(width) / height,
                .1f,
                1350.f
            );

        // Dibujar pista y terreno.
        draw(
            track.Get(),
            trackCount,
            vpMatrix
        );

        const float bodyY =
            suspension
                ? float(suspension->y)
                : sy;

        const auto tilt =
            suspension
                ? XMMatrixRotationX(
                    float(-suspension->pitch)
                  ) *
                  XMMatrixRotationZ(
                    float(suspension->roll)
                  )
                : XMMatrixIdentity();

        // Dibujar coche.
        draw(
            proxy.Get(),
            proxyCount,
            tilt *
            XMMatrixRotationY(yaw) *
            XMMatrixTranslation(
                sx,
                bodyY,
                sz
            ) *
            vpMatrix
        );

        const auto screen =
            XMVector3TransformCoord(
                XMVectorSet(
                    sx,
                    bodyY + .76f,
                    sz,
                    1
                ),
                vpMatrix
            );

        if (capture) {
            captureBmp("qa_frame.bmp");
        }

        check(
            swap->Present(
                vsync ? 1 : 0,
                0
            )
        );

        return {
            (.5f + .5f * XMVectorGetX(screen))
                * width,

            (.5f - .5f * XMVectorGetY(screen))
                * height
        };
    }
};

} // namespace

// --------------------------------------------------
// APLICACION PRINCIPAL
// --------------------------------------------------

int WINAPI wWinMain(
    HINSTANCE instance,
    HINSTANCE,
    PWSTR args,
    int show
) {

    const wchar_t* cls =
        L"WalRiderzMotorsportsNativeLab";

    WNDCLASSW wc{};

    wc.hInstance = instance;
    wc.lpfnWndProc = windowProc;
    wc.lpszClassName = cls;

    wc.hCursor =
        LoadCursorW(nullptr, IDC_ARROW);

    if (!RegisterClassW(&wc))
        return 1;

    HWND w = CreateWindowExW(
        0,
        cls,
        L"WalRiderz Motorsports - Laboratorio",
        WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT,
        CW_USEDEFAULT,
        1280,
        760,
        nullptr,
        nullptr,
        instance,
        nullptr
    );

    if (!w)
        return 1;

    try {

        const bool qaSmoke =
            std::wcsstr(
                args,
                L"--qa-smoke"
            ) != nullptr;

        const bool qaWarp =
            qaSmoke &&
            std::wcsstr(
                args,
                L"--qa-warp"
            ) != nullptr;

        Graphics gfx(w, qaWarp);

        walriderz::Session session;
        walriderz::Camera camera;
        walriderz::FocusGate gate;

        // ------------------------------------------
        // OPCIONES EXPERIMENTALES
        // ------------------------------------------

        session.gravelSteerLimit =
            std::wcsstr(
                args,
                L"--limite-giro-grava"
            ) != nullptr;

        session.wheelBrakeModulation =
            std::wcsstr(
                args,
                L"--freno-por-rueda"
            ) != nullptr;

        session.frontBrakeRelief =
            std::wcsstr(
                args,
                L"--freno-delantero-correccion"
            ) != nullptr;

        session.gradualReentry =
            std::wcsstr(
                args,
                L"--reentrada-gradual"
            ) != nullptr;

        session.wheelGripEnabled =
            session.gradualReentry ||
            session.frontBrakeRelief ||
            session.wheelBrakeModulation ||
            std::wcsstr(
                args,
                L"--agarre-ruedas"
            ) != nullptr;

        session.suspensionEnabled =
            session.wheelGripEnabled ||
            std::wcsstr(
                args,
                L"--suspension"
            ) != nullptr;

        session.reset();

        const auto* spring =
            session.suspensionEnabled
                ? &session.suspension
                : nullptr;

        const auto cameraPose = [&]() {

            return camera.pose(
                session.car,

                spring
                    ? spring->cameraOffset
                    : 0.,

                spring
                    ? spring->y -
                      walriderz::ground(
                          session.car.y,
                          session.car.x
                      )
                    : 0.
            );
        };

        const int fps =
            std::wcsstr(args, L"--fps=30")
                ? 30
                : std::wcsstr(args, L"--fps=60")
                    ? 60
                    : 0;

        // ------------------------------------------
        // TELEMETRIA
        // ------------------------------------------

        std::ofstream csv;

        if (
            std::wcsstr(
                args,
                L"--telemetria"
            )
        ) {

            csv.open(
                "walriderz_camera.csv",
                std::ios::out |
                std::ios::trunc
            );

            csv.imbue(
                std::locale::classic()
            );

            csv.precision(10);

            if (!csv){
            throw std::runtime_error("CSV");
            }
            csv <<
                "wall_s,race_s,cam_x,cam_y,cam_z,"
                "yaw_rad,pitch_rad,target_yaw_rad,"
                "car_px_x,car_px_y,width,height,"
                "ground_m,inside_body,terrain_occluded,"
                "car_forward_m,car_lateral_m,kmh,"
                "active,gas,brake,steer,finish,"
                "suspension,body_y_m,body_pitch_rad,"
                "body_roll_rad\n";
        }

        ShowWindow(w, show);

        // ------------------------------------------
        // PRUEBA GRAFICA GITHUB ACTIONS
        // ------------------------------------------

        if (qaSmoke) {

            const auto trial = [&](int width,
                       int height,
                       bool capture = false) {

                gfx.resize(
                    UINT(width),
                    UINT(height)
                );

                const auto pose =
                    cameraPose();

                const auto pixel =
                    gfx.frame(
                        session.car,
                        pose,
                        false,
                        spring,
                        capture
                    );

                if (
                    !std::isfinite(pixel.x) ||
                    !std::isfinite(pixel.y) ||
                    pixel.x < 0 ||
                    pixel.x >= width ||
                    pixel.y < 0 ||
                    pixel.y >= height
                ) {

                    throw std::runtime_error(
                        "QA projection"
                    );
                }
            };

            for (int n = 0; n < 120; ++n) {

                session.step({
                    1.,
                    0.,
                    0.
                });

                camera.step(
                    session.car.yaw,
                    walriderz::Car::dt
                );

                cameraPose();

                if (n % 4 == 0) {

                    trial(
                        n < 60 ? 960 : 800,
                        n < 60 ? 540 : 600
                    );
                }
            }

            session.reset();

            camera.reset(
                session.car.yaw
            );

            trial(
                960,
                540,
                true
            );

            std::ofstream report(
                "qa_d3d11.txt",
                std::ios::out |
                std::ios::trunc
            );

            report
                << "PASS: "
                << (qaWarp ? "WARP" : "hardware")
                << " D3D11, draw/present, "
                << "buffer resize, reset frame, "
                << "screenshot and finite "
                << "in-frame projection.\n";

            report.close();

            if (!report) {
                throw std::runtime_error(
                    "QA report"
                );
            }

            DestroyWindow(w);

            return 0;
        }

        // ------------------------------------------
        // BUCLE PRINCIPAL
        // ------------------------------------------

        using Clock =
            std::chrono::steady_clock;

        auto prev = Clock::now();
        auto title = prev;

        const auto start = prev;

        double accumulator = 0;

        bool resetWasDown = false;
        bool started = false;

        for (;;) {

            MSG msg;

            while (
                PeekMessageW(
                    &msg,
                    nullptr,
                    0,
                    0,
                    PM_REMOVE
                )
            ) {

                if (msg.message == WM_QUIT)
                    return 0;

                TranslateMessage(&msg);
                DispatchMessageW(&msg);
            }

            RECT size{};

            GetClientRect(
                w,
                &size
            );

            const auto now =
                Clock::now();

            const double dt =
                std::min(
                    .1,
                    std::chrono::duration<double>(
                        now - prev
                    ).count()
                );

            prev = now;

            if (
                size.right <= 0 ||
                size.bottom <= 0
            ) {

                gate.allow(false, false);

                accumulator = 0;

                Sleep(16);

                continue;
            }

            const bool active =
                GetForegroundWindow() == w;

            if (focusLost) {

                gate.allow(
                    false,
                    false
                );

                focusLost = false;
            }

            if (
                active &&
                held(VK_ESCAPE)
            ) {

                DestroyWindow(w);
                continue;
            }

            const bool rawGas =
                active &&
                (
                    held('W') ||
                    held(VK_UP)
                );

            const bool rawBrake =
                active &&
                (
                    held('S') ||
                    held(VK_DOWN) ||
                    held(VK_SPACE)
                );

            const bool rawLeft =
                active &&
                (
                    held('A') ||
                    held(VK_LEFT)
                );

            const bool rawRight =
                active &&
                (
                    held('D') ||
                    held(VK_RIGHT)
                );

            const bool rawReset =
                active &&
                held('R');

            const bool allowed =
                gate.allow(
                    active,
                    rawGas ||
                    rawBrake ||
                    rawLeft ||
                    rawRight ||
                    rawReset
                );

            const bool reset =
                allowed &&
                rawReset;

            if (
                reset &&
                !resetWasDown
            ) {

                session.reset();

                camera.reset(
                    session.car.yaw
                );

                accumulator = 0;
                started = false;
            }

            resetWasDown = reset;

            const bool gas =
                allowed &&
                rawGas;

            const bool brake =
                allowed &&
                rawBrake;

            const bool left =
                allowed &&
                rawLeft;

            const bool right =
                allowed &&
                rawRight;

            const double steer =
                double(right) -
                double(left);

            if (gas)
                started = true;

            // --------------------------------------
            // FISICA A PASO FIJO: 120 HZ
            // --------------------------------------

            accumulator += dt;

            while (
                accumulator >=
                walriderz::Car::dt
            ) {

                if (started) {

                    session.step({
                        double(gas),
                        double(brake),
                        steer
                    });
                }

                camera.step(
                    session.car.yaw,
                    walriderz::Car::dt
                );

                cameraPose();

                accumulator -=
                    walriderz::Car::dt;
            }

            // --------------------------------------
            // TITULO DE VENTANA
            // --------------------------------------

            if (
                now - title >=
                std::chrono::milliseconds(150)
            ) {

                wchar_t text[220];

                swprintf_s(
                    text,
                    _countof(text),

                    L"WalRiderz Motorsports - "
                    L"%ls | %.0f km/h | %.2f s | "
                    L"%ls | R: reiniciar",

                    session.done
                        ? L"META"
                        : L"Contrarreloj",

                    session.car.u * 3.6,

                    session.done
                        ? session.finishTime
                        : session.elapsed,

                    session.lastGrip < .8
                        ? L"Grava"
                        : session.lastGrip < 1.
                            ? L"Borde"
                            : L"Asfalto"
                );

                SetWindowTextW(
                    w,
                    text
                );

                title = now;
            }

            // --------------------------------------
            // RENDERIZADO
            // --------------------------------------

            const auto pose =
                cameraPose();

            gfx.resize(
                UINT(size.right),
                UINT(size.bottom)
            );

            const auto pixel =
                gfx.frame(
                    session.car,
                    pose,
                    fps == 0,
                    spring
                );

            // --------------------------------------
            // REGISTRO DE TELEMETRIA
            // --------------------------------------

            if (csv.is_open()) {

                csv
                    << std::chrono::duration<double>(
                        now - start
                    ).count()

                    << ',' << session.elapsed

                    << ',' << pose.eye.x
                    << ',' << pose.eye.y
                    << ',' << pose.eye.z

                    << ',' << pose.yaw
                    << ',' << pose.pitch

                    << ',' << session.car.yaw

                    << ',' << pixel.x
                    << ',' << pixel.y

                    << ',' << size.right
                    << ',' << size.bottom

                    << ',' << pose.clearance
                    << ',' << pose.body
                    << ',' << pose.occluded

                    << ',' << session.car.x
                    << ',' << session.car.y

                    << ',' << session.car.u * 3.6

                    << ',' << active
                    << ',' << gas
                    << ',' << brake
                    << ',' << steer

                    << ',' << session.done
                    << ',' << session.suspensionEnabled

                    << ',' <<
                    (
                        spring
                            ? spring->y
                            : walriderz::ground(
                                session.car.y,
                                session.car.x
                            )
                    )

                    << ',' <<
                    (
                        spring
                            ? spring->pitch
                            : 0.
                    )

                    << ',' <<
                    (
                        spring
                            ? spring->roll
                            : 0.
                    )

                    << '\n';
            }

            // --------------------------------------
            // LIMITE OPCIONAL DE FPS
            // --------------------------------------

            if (fps) {

                std::this_thread::sleep_until(
                    now +
                    std::chrono::microseconds(
                        1000000 / fps
                    )
                );
            }
        }

    } catch (HRESULT h) {

        if (
            std::wcsstr(
                args,
                L"--qa-smoke"
            )
        ) {

            std::ofstream log(
                "qa_d3d11.txt",
                std::ios::app
            );

            log
                << "FAIL: HRESULT 0x"
                << std::hex
                << static_cast<unsigned long>(h)
                << '\n';

            DestroyWindow(w);

            return 1;
        }

        wchar_t text[220];

        swprintf_s(
            text,
            _countof(text),

            L"No se pudo iniciar o mantener "
            L"Direct3D 11. Error 0x%08lX.",

            static_cast<unsigned long>(h)
        );

        MessageBoxW(
            w,
            text,
            L"WalRiderz Motorsports",
            MB_OK | MB_ICONERROR
        );

    } catch (const std::exception& e) {

        if (
            std::wcsstr(
                args,
                L"--qa-smoke"
            )
        ) {

            std::ofstream log(
                "qa_d3d11.txt",
                std::ios::app
            );

            log
                << "FAIL: "
                << e.what()
                << '\n';

            DestroyWindow(w);

            return 1;
        }

        MessageBoxW(
            w,
            L"Error al preparar el prototipo.",
            L"WalRiderz Motorsports",
            MB_OK | MB_ICONERROR
        );
    }

    DestroyWindow(w);

    return 1;
}
