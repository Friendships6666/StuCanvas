// StuCanvas Slang Compute Shader: Stateless Multi-Layer Compositor, Filters, Pseudo-3D & Masks

struct BlendLayerGpu
{
    float4 invHRow0;    // Inverse homography row 0 (canvas px -> u * w)
    float4 invHRow1;    // Inverse homography row 1 (canvas px -> v * w)
    float4 invHRow2;    // Inverse homography row 2 (canvas px -> w)
    float4 uvRect;      // uMin, vMin, uMax, vMax
    float2 size;        // source texture size in px
    float2 dispSize;    // local display size in px
    float opacity;
    uint blendMode;     // 0..15 (Normal..DstOut)
    float borderRadius;
    float borderWidth;
    uint texIndex;
    uint maskTexIndex;
    uint maskMode;      // 0:None, 1:Alpha, 2:InvAlpha, 3:Luma, 4:InvLuma
    float shadowBlur;
    float4 borderColor;
    float4 shadowColor;
    float4 colorGrade0; // exposure, contrast, saturation, gamma
    float4 colorGrade1; // temperature, tint, hueShiftRad, invert
    float4 fxParams;    // grayscale, vignette, blurRadius, chromaticAberration
    float4 chromaKey0;  // keyR, keyG, keyB, enabled(>0.5)
    float4 chromaKey1;  // similarity, smoothness, pad0, pad1
};

struct PushConstants
{
    BlendLayerGpu* layers;
    uint8_t* userParams;
    uint bgWidth;
    uint bgHeight;
    uint layerCount;
    uint hasBackground;
    uint userParamsBytes;
    float timeSeconds;
    float progress;
    uint pad0;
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

float4 sampleLayerFiltered(uint texIdx, float2 uv, float2 texSize, float blurRadius, float chromaAbPx)
{
    if (blurRadius <= 0.01f && abs(chromaAbPx) <= 0.01f)
    {
        return sampleLayerBilinear(texIdx, uv, texSize);
    }

    float4 center = sampleLayerBilinear(texIdx, uv, texSize);
    if (blurRadius > 0.01f)
    {
        float2 stepUv = float2(blurRadius) / max(texSize, float2(1.0f));
        float4 acc = center * 0.20f;
        acc += sampleLayerBilinear(texIdx, clamp(uv + float2( stepUv.x,  0.0f),     float2(0.0f), float2(1.0f)), texSize) * 0.12f;
        acc += sampleLayerBilinear(texIdx, clamp(uv + float2(-stepUv.x,  0.0f),     float2(0.0f), float2(1.0f)), texSize) * 0.12f;
        acc += sampleLayerBilinear(texIdx, clamp(uv + float2( 0.0f,      stepUv.y), float2(0.0f), float2(1.0f)), texSize) * 0.12f;
        acc += sampleLayerBilinear(texIdx, clamp(uv + float2( 0.0f,     -stepUv.y), float2(0.0f), float2(1.0f)), texSize) * 0.12f;
        acc += sampleLayerBilinear(texIdx, clamp(uv + float2( stepUv.x,  stepUv.y) * 0.707f, float2(0.0f), float2(1.0f)), texSize) * 0.08f;
        acc += sampleLayerBilinear(texIdx, clamp(uv + float2(-stepUv.x,  stepUv.y) * 0.707f, float2(0.0f), float2(1.0f)), texSize) * 0.08f;
        acc += sampleLayerBilinear(texIdx, clamp(uv + float2( stepUv.x, -stepUv.y) * 0.707f, float2(0.0f), float2(1.0f)), texSize) * 0.08f;
        acc += sampleLayerBilinear(texIdx, clamp(uv + float2(-stepUv.x, -stepUv.y) * 0.707f, float2(0.0f), float2(1.0f)), texSize) * 0.08f;
        center = acc;
    }

    if (abs(chromaAbPx) > 0.01f)
    {
        float2 dir = (uv - float2(0.5f)) * (chromaAbPx / max(texSize, float2(1.0f)));
        float4 rSample = sampleLayerBilinear(texIdx, clamp(uv + dir, float2(0.0f), float2(1.0f)), texSize);
        float4 bSample = sampleLayerBilinear(texIdx, clamp(uv - dir, float2(0.0f), float2(1.0f)), texSize);
        center.r = rSample.r;
        center.b = bSample.b;
    }

    return center;
}

float3 applyHueShift(float3 rgb, float angle)
{
    const float3 k = float3(0.57735f, 0.57735f, 0.57735f);
    float cosA = cos(angle);
    return rgb * cosA + cross(k, rgb) * sin(angle) + k * dot(k, rgb) * (1.0f - cosA);
}

float4 applyLayerFilters(float4 col, float2 localUv, BlendLayerGpu layer)
{
    float3 rgb = col.rgb;
    float a = col.a;

    // Chroma key (computed in linear/sRGB-friendly distance)
    if (layer.chromaKey0.w > 0.5f)
    {
        float3 srgbCol = linearToSrgb(rgb);
        float3 keyCol = layer.chromaKey0.rgb;
        float dist = length(srgbCol - keyCol);
        float sim = max(layer.chromaKey1.x, 0.001f);
        float sm = max(layer.chromaKey1.y, 0.001f);
        float keyAlpha = smoothstep(sim, sim + sm, dist);
        a *= keyAlpha;
    }

    // Exposure
    float exposure = layer.colorGrade0.x;
    if (abs(exposure) > 0.0001f)
    {
        rgb *= exp2(exposure);
    }

    // Temperature & Tint
    float temp = layer.colorGrade1.x;
    float tint = layer.colorGrade1.y;
    rgb.r *= (1.0f + 0.15f * temp);
    rgb.b *= (1.0f - 0.15f * temp);
    rgb.g *= (1.0f + 0.12f * tint);
    rgb = max(rgb, float3(0.0f));

    // Contrast (pivot 0.18 in linear space)
    float contrast = layer.colorGrade0.y;
    if (abs(contrast - 1.0f) > 0.0001f)
    {
        rgb = max((rgb - float3(0.18f)) * contrast + float3(0.18f), float3(0.0f));
    }

    // Hue shift
    float hue = layer.colorGrade1.z;
    if (abs(hue) > 0.0001f)
    {
        rgb = max(applyHueShift(rgb, hue), float3(0.0f));
    }

    // Saturation & Grayscale
    float luma = dot(rgb, float3(0.2126f, 0.7152f, 0.0722f));
    float sat = layer.colorGrade0.z * (1.0f - clamp(layer.fxParams.x, 0.0f, 1.0f));
    rgb = max(lerp(float3(luma), rgb, sat), float3(0.0f));

    // Gamma
    float gammaVal = max(layer.colorGrade0.w, 0.01f);
    if (abs(gammaVal - 1.0f) > 0.0001f)
    {
        rgb = pow(max(rgb, float3(0.0f)), 1.0f / gammaVal);
    }

    // Invert
    float inv = clamp(layer.colorGrade1.w, 0.0f, 1.0f);
    if (inv > 0.0001f)
    {
        float3 srgbInv = float3(1.0f) - linearToSrgb(rgb);
        rgb = lerp(rgb, srgbToLinear(srgbInv), inv);
    }

    // Vignette
    float vig = clamp(layer.fxParams.y, 0.0f, 1.0f);
    if (vig > 0.0001f)
    {
        float d = length(localUv - float2(0.5f)) * 1.4142135f;
        float vigFactor = 1.0f - vig * smoothstep(0.35f, 1.0f, d);
        rgb *= max(vigFactor, 0.0f);
    }

    return float4(rgb, a);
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
        case 5: return min(base, layer); // Darken
        case 6: return max(base, layer); // Lighten
        case 7: // ColorDodge
            return min(float3(1.0f), base / max(float3(1.0f) - layer, float3(0.001f)));
        case 8: // ColorBurn
            return float3(1.0f) - min(float3(1.0f), (float3(1.0f) - base) / max(layer, float3(0.001f)));
        case 9: // SoftLight
            return (1.0f - 2.0f * layer) * base * base + 2.0f * layer * base;
        case 10: // HardLight
            return float3(
                (layer.r < 0.5f) ? (2.0f * base.r * layer.r) : (1.0f - 2.0f * (1.0f - base.r) * (1.0f - layer.r)),
                (layer.g < 0.5f) ? (2.0f * base.g * layer.g) : (1.0f - 2.0f * (1.0f - base.g) * (1.0f - layer.g)),
                (layer.b < 0.5f) ? (2.0f * base.b * layer.b) : (1.0f - 2.0f * (1.0f - base.b) * (1.0f - layer.b)));
        case 11: return abs(base - layer); // Difference
        case 12: return base + layer - 2.0f * base * layer; // Exclusion
        case 13: return max(float3(0.0f), base - layer); // Subtract
        default: return layer; // Normal
    }
}

float4 compositeOver(float4 baseCol, float4 srcCol, uint mode, float opacity)
{
    float sa = clamp(srcCol.a * opacity, 0.0f, 1.0f);
    if (mode == 14) // DstIn
    {
        return float4(baseCol.rgb, baseCol.a * sa);
    }
    if (mode == 15) // DstOut
    {
        return float4(baseCol.rgb, baseCol.a * (1.0f - sa));
    }
    if (sa <= 0.0001f)
    {
        return baseCol;
    }
    float3 blended = blendRgb(baseCol.rgb, srcCol.rgb, mode);
    float outA = sa + baseCol.a * (1.0f - sa);
    if (outA <= 0.0001f)
    {
        return float4(0.0f, 0.0f, 0.0f, 0.0f);
    }
    float3 outRgb = (blended * sa + baseCol.rgb * baseCol.a * (1.0f - sa)) / outA;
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
        float2 dispSize = layer.dispSize;
        if (dispSize.x <= 0.0f || dispSize.y <= 0.0f || layer.opacity <= 0.0f)
        {
            continue;
        }

        // Project canvas pixel -> layer local [0..1] UV via inverse 3x3 homography
        float uNum = layer.invHRow0.x * pixelCenter.x + layer.invHRow0.y * pixelCenter.y + layer.invHRow0.z;
        float vNum = layer.invHRow1.x * pixelCenter.x + layer.invHRow1.y * pixelCenter.y + layer.invHRow1.z;
        float wDen = layer.invHRow2.x * pixelCenter.x + layer.invHRow2.y * pixelCenter.y + layer.invHRow2.z;
        if (abs(wDen) <= 1e-5f || wDen < 0.0f)
        {
            continue;
        }
        float2 uv = float2(uNum / wDen, vNum / wDen);
        float2 localPos = uv * dispSize;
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
            float2 srcUv = lerp(layer.uvRect.xy, layer.uvRect.zw, clamp(uv, float2(0.0f), float2(1.0f)));
            float4 texCol = sampleLayerFiltered(
                layer.texIndex, srcUv, layer.size, layer.fxParams.z, layer.fxParams.w);
            texCol = applyLayerFilters(texCol, uv, layer);

            // Optional mask texture
            if (layer.maskMode != 0)
            {
                float4 mCol = sampleLayerBilinear(layer.maskTexIndex, clamp(uv, float2(0.0f), float2(1.0f)), layer.size);
                float mVal = (layer.maskMode == 1 || layer.maskMode == 2)
                    ? mCol.a
                    : dot(linearToSrgb(mCol.rgb), float3(0.2126f, 0.7152f, 0.0722f));
                if (layer.maskMode == 2 || layer.maskMode == 4)
                {
                    mVal = 1.0f - mVal;
                }
                texCol.a *= clamp(mVal, 0.0f, 1.0f);
            }

            float aa = clamp(0.5f - dist, 0.0f, 1.0f);
            texCol.a *= aa;

            if (layer.borderWidth > 0.0f && dist >= -layer.borderWidth)
            {
                float borderMask = clamp(dist + layer.borderWidth, 0.0f, 1.0f) * aa;
                float4 borderLin = float4(srgbToLinear(layer.borderColor.rgb), layer.borderColor.a * borderMask);
                texCol = compositeOver(texCol, borderLin, 0, 1.0f);
            }

            acc = compositeOver(acc, texCol, layer.blendMode, layer.opacity);
        }
    }

    // Subtle 8-bit triangular dither to suppress dark-gradient quantization banding
    float3 ditherNoise = frac(sin(dot(float2(px), float2(12.9898f, 78.233f))) * 43758.5453f);
    float3 outSrgb = linearToSrgb(acc.rgb) + (ditherNoise - 0.5f) / 255.0f;
    outImage[px] = float4(clamp(outSrgb, float3(0.0f), float3(1.0f)), clamp(acc.a, 0.0f, 1.0f));
}
