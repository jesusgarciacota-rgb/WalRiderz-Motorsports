cbuffer Frame : register(b0) { row_major float4x4 worldViewProjection; };
struct Input { float3 position: POSITION; float3 color: COLOR; };
struct Pixel { float4 position: SV_POSITION; float3 color: COLOR; };
Pixel vsMain(Input v) { Pixel o; o.position=mul(float4(v.position,1),worldViewProjection); o.color=v.color; return o; }
float4 psMain(Pixel p): SV_TARGET { return float4(p.color,1); }
