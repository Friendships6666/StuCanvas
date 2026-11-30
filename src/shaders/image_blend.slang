// StuCanvas Slang Compute Shader: Multi-layer Image Reduction & Compositing

struct BlendLayerGpu
{
    float2 position;
    float2 size;
    float2 scale;
    float opacity;
    uint blendMode;      // 0:Normal, 1:Multiply, 2:Screen, 3:Overlay, 4:Add
    float borderRadius;
    float borderWidth;
    uint texIndex;
    uint pad0;
    float4 borderColor;
    float4 shadowColor;
    float shadowBlur;
    float3 pad1;
};

struct PushConstants
{
    BlendLayerGpu* layers;
    uint bgWidth;
    uint bgHeight;
    uint layerCount;
    uint hasBackground;
};

[[vk::push_constant]] PushConstants push;
[[vk::binding(0, 0)]] RWTexture2D<float4> outImage;
[[vk::binding(1, 0)]] Texture2D<float4> bgImage;
[[vk::binding(2, 0)]] Texture2D<float4> layerTextures[16];

float3 srgbToLinear(float3 c)
{
    return pow(max(c, float3(0.0f)), 2.2f);
}

float3 linearToSrgb(float3 c)
{
    return pow(clamp(c, float3(0.0f), float3(1.0f)), 1.0f / 2.2f);
}

float4 sampleLayerBilinear(uint texIdx, float2 uv, float2 texSize)
{
    float2 coord = uv * texSize - float2(0.5f);
    int2 i0 = int2(floor(coord));
    float2 f = frac(coord);
    int2 maxIdx = int2(texSize) - int2(1);

    int2 p00 = clamp(i0, int2(0), maxIdx);
    int2 p10 = clamp(i0 + int2(1, 0), int2(0), maxIdx);
    int2 p01 = clamp(i0 + int2(0, 1), int2(0), maxIdx);
    int2 p11 = clamp(i0 + int2(1, 1), int2(0), maxIdx);

    float4 c00 = layerTextures[texIdx].Load(int3(p00, 0));
    float4 c10 = layerTextures[texIdx].Load(int3(p10, 0));
    float4 c01 = layerTextures[texIdx].Load(int3(p01, 0));
    float4 c11 = layerTextures[texIdx].Load(int3(p11, 0));

    float4 top = lerp(c00, c10, f.x);
    float4 bot = lerp(c01, c11, f.x);
    float4 srgb = lerp(top, bot, f.y);
    return float4(srgbToLinear(srgb.rgb), srgb.a);
}

float sdRoundedRect(float2 p, float2 halfSize, float radius)
{
    float r = min(radius, min(halfSize.x, halfSize.y));
    float2 q = abs(p) - halfSize + float2(r);
    return length(max(q, float2(0.0f))) + min(max(q.x, q.y), 0.0f) - r;
}

float3 blendRgb(float3 base, float3 layer, uint mode)
{
    switch (mode)
    {
        case 1: return base * layer; // Multiply
        case 2: return 1.0f - (1.0f - base) * (1.0f - layer); // Screen
        case 3: // Overlay
            return float3(
                (base.r < 0.5f) ? (2.0f * base.r * layer.r) : (1.0f - 2.0f * (1.0f - base.r) * (1.0f - layer.r)),
                (base.g < 0.5f) ? (2.0f * base.g * layer.g) : (1.0f - 2.0f * (1.0f - base.g) * (1.0f - layer.g)),
                (base.b < 0.5f) ? (2.0f * base.b * layer.b) : (1.0f - 2.0f * (1.0f - base.b) * (1.0f - layer.b)));
        case 4: return min(float3(1.0f), base + layer); // Add
        default: return layer; // Normal
    }
}

float4 compositeOver(float4 baseCol, float4 srcCol, uint mode, float opacity)
{
    float4 src = float4(srcCol.rgb, clamp(srcCol.a * opacity, 0.0f, 1.0f));
    if (src.a <= 0.0001f)
    {
        return baseCol;
    }
    float3 blended = blendRgb(baseCol.rgb, src.rgb, mode);
    float outA = src.a + baseCol.a * (1.0f - src.a);
    if (outA <= 0.0001f)
    {
        return float4(0.0f, 0.0f, 0.0f, 0.0f);
    }
    float3 outRgb = (blended * src.a + baseCol.rgb * baseCol.a * (1.0f - src.a)) / outA;
    return float4(outRgb, outA);
}

[shader("compute")]
[numthreads(16, 16, 1)]
void computeMain(uint3 dispatchThreadId : SV_DispatchThreadID)
{
    if (dispatchThreadId.x >= push.bgWidth || dispatchThreadId.y >= push.bgHeight)
    {
        return;
    }

    int2 px = int2(dispatchThreadId.xy);
    float4 acc = float4(0.0f, 0.0f, 0.0f, 0.0f);
    if (push.hasBackground != 0)
    {
        float4 bgSrgb = bgImage.Load(int3(px, 0));
        acc = float4(srgbToLinear(bgSrgb.rgb), bgSrgb.a);
    }

    float2 pixelCenter = float2(px) + float2(0.5f);

    for (uint i = 0; i < push.layerCount; ++i)
    {
        BlendLayerGpu layer = push.layers[i];
        float2 dispSize = layer.size * layer.scale;
        if (dispSize.x <= 0.0f || dispSize.y <= 0.0f || layer.opacity <= 0.0f)
        {
            continue;
        }

        float2 localPos = pixelCenter - layer.position;
        float2 halfSize = dispSize * 0.5f;
        float2 centered = localPos - halfSize;
        float dist = sdRoundedRect(centered, halfSize, layer.borderRadius);

        // Soft shadow outside rounded rect
        if (layer.shadowColor.a > 0.0f && layer.shadowBlur > 0.0f && dist > 0.0f)
        {
            float shadowFactor = exp(-(dist * dist) / max(2.0f * layer.shadowBlur * layer.shadowBlur, 0.001f));
            float4 shadowLin = float4(srgbToLinear(layer.shadowColor.rgb), layer.shadowColor.a * shadowFactor);
            acc = compositeOver(acc, shadowLin, 0, layer.opacity);
        }

        if (dist <= 0.5f)
        {
            float2 uv = localPos / dispSize;
            float4 texCol = sampleLayerBilinear(layer.texIndex, uv, layer.size);
            float aa = clamp(0.5f - dist, 0.0f, 1.0f);
            texCol.a *= aa;

            if (layer.borderWidth > 0.0f && dist >= -layer.borderWidth)
            {
                float borderMask = clamp((dist + layer.borderWidth) * 1.0f, 0.0f, 1.0f) * aa;
                float4 borderLin = float4(srgbToLinear(layer.borderColor.rgb), layer.borderColor.a * borderMask);
                texCol = compositeOver(texCol, borderLin, 0, 1.0f);
            }

            acc = compositeOver(acc, texCol, layer.blendMode, layer.opacity);
        }
    }

    outImage[px] = float4(linearToSrgb(acc.rgb), clamp(acc.a, 0.0f, 1.0f));
}
