// GPU resolve of linear Cycles pass data to sRGB RGBA8 with Y-flip.

struct PushConstants
{
    float* srcPixels;
    uint width;
    uint height;
    uint flipY;
    uint components;
};

[[vk::push_constant]] PushConstants push;
[[vk::binding(0, 0)]] RWTexture2D<float4> outImage;

float3 linearToSrgbExact(float3 c)
{
    float3 x = clamp(c, float3(0.0f), float3(1.0f));
    float3 lo = x * 12.92f;
    float3 hi = 1.055f * pow(max(x, float3(1e-7f)), 1.0f / 2.4f) - 0.055f;
    return float3(
        x.r <= 0.0031308f ? lo.r : hi.r,
        x.g <= 0.0031308f ? lo.g : hi.g,
        x.b <= 0.0031308f ? lo.b : hi.b
    );
}

[numthreads(16, 16, 1)]
void computeMain(uint3 dtid : SV_DispatchThreadID)
{
    uint2 px = dtid.xy;
    if (px.x >= push.width || px.y >= push.height)
    {
        return;
    }

    uint srcY = (push.flipY != 0) ? (push.height - 1u - px.y) : px.y;
    uint index = (srcY * push.width + px.x) * push.components;
    float first = push.srcPixels[index];
    float4 lin = float4(first, first, first, 1.0f);
    if (push.components >= 3u)
        lin.gb = float2(push.srcPixels[index + 1u], push.srcPixels[index + 2u]);
    if (push.components == 4u)
        lin.a = push.srcPixels[index + 3u];
    float3 srgb = linearToSrgbExact(lin.rgb);
    float dither = frac(sin(dot(float2(px), float2(12.9898f, 78.233f))) * 43758.5453f);
    srgb = clamp(srgb + (dither - 0.5f) / 255.0f, float3(0.0f), float3(1.0f));
    outImage[int2(px)] = float4(srgb, clamp(lin.a, 0.0f, 1.0f));
}
