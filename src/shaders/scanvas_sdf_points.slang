// SCanvas SDF Points (BDA + ShaderObject + Dynamic Rendering)
struct PointData {
    float3 worldPos;
    float  _pad0;
};

struct VectorLightGpu {
    float3 posOrDir;
    float  kind;      // 0 = Directional, 1 = Point
    float3 color;
    float  intensity;
    float  range;
    float  _pad0;
    float  _pad1;
    float  _pad2;
};

struct PushConstants {
    float4x4 vp;
    float4   primaryColor;
    float4   secondaryColor;
    float4   accentColor;
    float2   viewportSize;
    float    pointRadius;
    float    aaFeather;
    float    glowIntensity;
    uint     colorMode;      // 0=Solid, 1=GradU, 2=GradV, 3=Radial
    uint     styleMode;      // low 8 bits: 0=Circle, 1=Ring, 2=Diamond, 3=Cross, 4=TargetNode; bit 8: enableLighting
    float    outlineWidthPx;
    float    dashPeriodPx;
    float    dashDuty;
    float    dashPhase;
    float    ringThickness;
    float    pulsePhase;
    float    pulseWidth;
    float    pulseIntensity;
    float    _pad0;
    PointData*      points;
    VectorLightGpu* lights;
    float3          ambientColor;
    uint            lightCount;
    uint            shadingMode;       // 0=Lit, 1=TwoSided, 2=Unlit, 3=Toon
    float           emissiveIntensity;
    float           ambientStrength;
    float           diffuseStrength;
};

[[vk::push_constant]]
PushConstants pc;

struct V2F {
    float4 pos : SV_Position;
    float2 localCoord : TEXCOORD0;
    float  uCoord : TEXCOORD1;
    nointerpolation float3 worldPos : TEXCOORD2;
};

// Equilateral triangle circumscribing unit circle (circumradius = 2.0)
static const float2 kCorners[3] = {
    float2(0.0, 2.0),
    float2(-1.7320508, -1.0),
    float2(1.7320508, -1.0)
};

[shader("vertex")]
V2F vertexMain(uint vId : SV_VertexID, uint iId : SV_InstanceID) {
    V2F outVert;
    uint corner = vId % 3;
    PointData pt = pc.points[iId];

    float4 clipCenter = mul(pc.vp, float4(pt.worldPos, 1.0));
    if (clipCenter.w < 1e-4) clipCenter.w = 1e-4;
    float padRadius = pc.pointRadius + pc.outlineWidthPx + pc.aaFeather
                    + (pc.glowIntensity > 0.0 ? pc.pointRadius * 1.25 : 0.0);
    float2 pixelOffset = kCorners[corner] * padRadius;
    float2 ndcOffset = (pixelOffset * 2.0) / pc.viewportSize;
    clipCenter.xy += ndcOffset * clipCenter.w;

    outVert.pos = clipCenter;
    outVert.localCoord = pixelOffset;
    outVert.uCoord = saturate(pt._pad0);
    outVert.worldPos = pt.worldPos;
    return outVert;
}

float sdBox2(float2 p, float2 b) {
    float2 d = abs(p) - b;
    return length(max(d, 0.0)) + min(max(d.x, d.y), 0.0);
}

[shader("fragment")]
float4 fragmentMain(V2F input) : SV_Target {
    float2 p = input.localCoord;
    float r = max(0.5, pc.pointRadius);
    float feather = max(0.5, pc.aaFeather);
    uint shape = pc.styleMode & 0xFFu;
    bool lit = (pc.styleMode & 0x100u) != 0u;

    float sdf = length(p) - r; // signed distance: <= 0 inside
    if (shape == 1u) { // Ring
        float thick = max(1.0, r * clamp(pc.ringThickness, 0.08, 0.95));
        float midR = r - thick * 0.5;
        sdf = abs(length(p) - midR) - thick * 0.5;
    } else if (shape == 2u) { // Diamond
        sdf = (abs(p.x) + abs(p.y)) * 0.70710678 - r;
    } else if (shape == 3u) { // Cross
        float arm = max(1.0, r * clamp(pc.ringThickness, 0.12, 0.6));
        sdf = min(sdBox2(p, float2(r, arm)), sdBox2(p, float2(arm, r)));
    } else if (shape == 4u) { // TargetNode (core + outer ring)
        float dLen = length(p);
        float coreSdf = dLen - r * 0.48;
        float ringThick = max(1.0, r * clamp(pc.ringThickness * 0.65, 0.1, 0.4));
        float ringMid = r - ringThick * 0.5;
        float ringSdf = abs(dLen - ringMid) - ringThick * 0.5;
        sdf = min(coreSdf, ringSdf);
    }

    float alpha = 1.0 - smoothstep(-feather, 0.0, sdf);
    float outerAlpha = alpha;
    float outlineMask = 0.0;
    if (pc.outlineWidthPx > 0.05) {
        outerAlpha = 1.0 - smoothstep(pc.outlineWidthPx - feather, pc.outlineWidthPx, sdf);
        outlineMask = saturate(outerAlpha - alpha);
    }

    float t = 0.0;
    if (pc.colorMode == 1u || pc.colorMode == 2u) {
        t = input.uCoord;
    } else if (pc.colorMode == 3u) {
        t = saturate(length(p) / r);
    }
    float4 baseCol = lerp(pc.primaryColor, pc.secondaryColor, t);

    // Multi-light + shadingMode support on SDF points
    float3 shadedRgb = baseCol.rgb;
    if (!lit || pc.shadingMode == 2u) {
        shadedRgb = baseCol.rgb * (1.0 + pc.emissiveIntensity);
    } else if (shape == 0u || shape == 4u) {
        float2 nxy = p / r;
        float nz = sqrt(saturate(1.0 - dot(nxy, nxy)));
        float3 N = normalize(float3(nxy.x, -nxy.y, nz));
        float3 litRgb = baseCol.rgb * pc.ambientColor * max(0.25, pc.ambientStrength);
        for (uint li = 0u; li < pc.lightCount; ++li) {
            VectorLightGpu lt = pc.lights[li];
            float3 L;
            float atten = lt.intensity;
            if (lt.kind < 0.5) {
                L = normalize(-lt.posOrDir);
            } else {
                float3 toL = lt.posOrDir - input.worldPos;
                float d = length(toL);
                L = (d > 1e-4) ? (toL / d) : float3(0.0, 1.0, 0.0);
                float rNorm = saturate(1.0 - pow(d / max(0.1, lt.range), 2.0));
                atten *= rNorm * rNorm;
            }
            float diff = (pc.shadingMode == 1u) ? max((abs(dot(N, L)) + 0.25) / 1.25, 0.0) : max(dot(N, L), 0.0);
            if (pc.shadingMode == 3u) {
                diff = smoothstep(0.08, 0.14, diff) * 0.45 + smoothstep(0.55, 0.62, diff) * 0.55;
            }
            float3 H = normalize(L + float3(0.0, 0.0, 1.0));
            float spec = pow(max(dot(N, H), 0.0), 28.0) * 0.42;
            litRgb += baseCol.rgb * lt.color * (pc.diffuseStrength * diff * atten) + lt.color * (spec * atten);
        }
        shadedRgb = litRgb + baseCol.rgb * pc.emissiveIntensity;
    }

    // Optional firing pulse modulation
    if (pc.pulseIntensity > 0.0) {
        float wave = 0.5 + 0.5 * sin((pc.pulsePhase + input.uCoord) * 6.2831853);
        float boost = pow(wave, max(1.0, 1.0 / max(0.05, pc.pulseWidth))) * pc.pulseIntensity;
        shadedRgb = lerp(shadedRgb, pc.accentColor.rgb * (1.0 + boost), saturate(boost * 0.65));
    }

    float3 finalRgb = lerp(shadedRgb, pc.accentColor.rgb, outlineMask);

    if (pc.glowIntensity > 0.0) {
        float glow = exp(-max(0.0, sdf) * (1.8 / max(1.0, r))) * pc.glowIntensity;
        float outA = saturate(max(outerAlpha, glow * 0.65) * baseCol.a);
        if (outA <= 0.002) discard;
        return float4(finalRgb * (outerAlpha + glow), outA);
    }

    if (outerAlpha <= 0.002) discard;
    return float4(finalRgb, outerAlpha * baseCol.a);
}
