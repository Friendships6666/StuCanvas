// SCanvas Vector Mesh / Discretized Surface (BDA + ShaderObject + Dynamic Rendering)
struct MeshVertex {
    float3 pos;
    float  _pad0;
    float3 normal;
    float  _pad1;
    float2 uv;
    float2 _pad2;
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
    float3   camPos;
    float    ambientStrength;
    float3   ambientColor;
    float    diffuseStrength;
    float    specularStrength;
    float    shininess;
    uint     colorMode;        // 0=Solid, 1=GradU, 2=GradV, 3=Radial
    uint     shadingMode;      // 0=Lit, 1=TwoSided, 2=Unlit, 3=Toon
    uint     wireframeOverlay;
    float    fresnelStrength;
    float    fresnelPower;
    float    gridScale;
    float    emissiveIntensity;
    float    backlightWrap;
    uint     lightCount;
    uint     _pad0;
    MeshVertex*     vertices;
    uint*           indices;
    VectorLightGpu* lights;
    uint            _pad1;
    uint            _pad2;
};

[[vk::push_constant]]
PushConstants pc;

struct V2F {
    float4 pos : SV_Position;
    float3 worldPos : TEXCOORD0;
    float3 worldNormal : TEXCOORD1;
    float2 uv : TEXCOORD2;
};

[shader("vertex")]
V2F vertexMain(uint vId : SV_VertexID) {
    V2F outVert;
    uint idx = pc.indices[vId];
    MeshVertex v = pc.vertices[idx];
    outVert.pos = mul(pc.vp, float4(v.pos, 1.0));
    outVert.worldPos = v.pos;
    outVert.worldNormal = v.normal;
    outVert.uv = v.uv;
    return outVert;
}

[shader("fragment")]
float4 fragmentMain(V2F input) : SV_Target {
    float t = 0.0;
    if (pc.colorMode == 1) {
        t = saturate(input.uv.x);
    } else if (pc.colorMode == 2) {
        t = saturate(input.uv.y);
    } else if (pc.colorMode == 3) {
        t = saturate(length(input.uv - float2(0.5, 0.5)) * 1.41421356);
    }
    float4 baseCol = lerp(pc.primaryColor, pc.secondaryColor, t);

    float3 rgb = baseCol.rgb;
    if (pc.shadingMode == 2u) {
        // Unlit / Always-Bright mode
        rgb = baseCol.rgb * (1.0 + pc.emissiveIntensity);
    } else {
        float3 N = normalize(input.worldNormal);
        float3 V = normalize(pc.camPos - input.worldPos);
        bool twoSided = (pc.shadingMode == 1u);
        if (twoSided && dot(N, V) < 0.0) {
            N = -N;
        }

        float3 litRgb = baseCol.rgb * pc.ambientColor * pc.ambientStrength;
        float wrap = twoSided ? clamp(pc.backlightWrap, 0.0, 0.9) : 0.0;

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

            float ndl = dot(N, L);
            float diff = twoSided
                ? max((abs(ndl) + wrap) / (1.0 + wrap), 0.0)
                : max(ndl, 0.0);
            if (pc.shadingMode == 3u) {
                // Scientific 3-band Toon shading
                diff = smoothstep(0.08, 0.14, diff) * 0.45 + smoothstep(0.55, 0.62, diff) * 0.55;
            }

            float3 H = normalize(L + V);
            float ndh = twoSided ? abs(dot(N, H)) : max(dot(N, H), 0.0);
            float spec = pow(ndh, max(2.0, pc.shininess)) * (pc.shadingMode == 3u ? 0.35 : 1.0);

            litRgb += baseCol.rgb * lt.color * (pc.diffuseStrength * diff * atten)
                    + lt.color * (pc.specularStrength * spec * atten);
        }

        float rim = pow(1.0 - saturate(abs(dot(N, V))), max(0.5, pc.fresnelPower)) * pc.fresnelStrength;
        rgb = litRgb + pc.secondaryColor.rgb * rim + baseCol.rgb * pc.emissiveIntensity;
    }

    if (pc.wireframeOverlay != 0) {
        float gs = max(1.0, pc.gridScale);
        float2 grid = abs(frac(input.uv * gs - 0.5) - 0.5) / max(float2(1e-5, 1e-5), fwidth(input.uv * gs));
        float lineFactor = 1.0 - min(min(grid.x, grid.y), 1.0);
        rgb = lerp(rgb, pc.secondaryColor.rgb * 1.25, lineFactor * 0.65);
    }

    return float4(rgb, baseCol.a);
}
