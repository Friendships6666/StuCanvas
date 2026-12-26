// Vector 3D Pure Rasterization Mesh Shader (Vulkan 1.4 BDA + ShaderObject + Dynamic Rendering)
struct MeshVertex {
    float3 pos;
    float  _pad0;
    float3 normal;
    float  _pad1;
    float2 uv;
    float2 _pad2;
    float4 color;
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
    float3   camPos;
    float    ambientStrength;
    float3   ambientColor;
    float    diffuseStrength;
    float    specularStrength;
    float    shininess;
    uint     colorMode;        // 0=Solid, 1=GradU, 2=GradV, 3=Radial, 4=VertexColor, 5=HeightY, 6=NormalMap, 7=Heatmap, 8=FresnelGradient
    uint     shadingMode;      // 0=Lit, 1=TwoSided, 2=Unlit, 3=Toon, 4=MatCap, 5=Blueprint, 6=NormalDebug, 7=Hologram, 8=XRay, 9=Metallic, 10=Gooch, 11=Sketch
    uint     flags;            // bit0=wireframeOverlay, bit1=contourLines, bit2=flatShading
    float    fresnelStrength;
    float    fresnelPower;
    float    gridScale;
    float    emissiveIntensity;
    float    backlightWrap;
    float    contourSpacing;
    float    contourWidthPx;
    uint     lightCount;
    uint     _pad0;
    MeshVertex*     vertices;
    uint*           indices;
    VectorLightGpu* lights;
};

[[vk::push_constant]]
PushConstants pc;

struct V2F {
    float4 pos : SV_Position;
    float3 worldPos : TEXCOORD0;
    float3 worldNormal : TEXCOORD1;
    float2 uv : TEXCOORD2;
    float4 vertColor : TEXCOORD3;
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
    outVert.vertColor = v.color;
    return outVert;
}

[shader("fragment")]
float4 fragmentMain(V2F input) : SV_Target {
    bool wireframeOverlay = (pc.flags & 1u) != 0u;
    bool contourLines     = (pc.flags & 2u) != 0u;
    bool flatShading      = (pc.flags & 4u) != 0u;

    float3 N = normalize(input.worldNormal);
    if (flatShading) {
        float3 dpx = ddx(input.worldPos);
        float3 dpy = ddy(input.worldPos);
        float3 fn = cross(dpx, dpy);
        if (dot(fn, fn) > 1e-12) {
            N = normalize(fn);
        }
    }
    float3 V = normalize(pc.camPos - input.worldPos);

    // Base color selection
    float4 baseCol = pc.primaryColor;
    if (pc.colorMode == 1u) {
        baseCol = lerp(pc.primaryColor, pc.secondaryColor, saturate(input.uv.x));
    } else if (pc.colorMode == 2u) {
        baseCol = lerp(pc.primaryColor, pc.secondaryColor, saturate(input.uv.y));
    } else if (pc.colorMode == 3u) {
        baseCol = lerp(pc.primaryColor, pc.secondaryColor, saturate(length(input.uv - float2(0.5, 0.5)) * 1.41421356));
    } else if (pc.colorMode == 4u) {
        baseCol = input.vertColor * pc.primaryColor;
    } else if (pc.colorMode == 5u) {
        float h = saturate(0.5 + 0.5 * sin(input.worldPos.y * 1.2));
        baseCol = lerp(pc.primaryColor, pc.secondaryColor, h);
    } else if (pc.colorMode == 6u) {
        baseCol = float4(N * 0.5 + 0.5, pc.primaryColor.a);
    } else if (pc.colorMode == 7u) {
        // Scientific Turbo/Viridis-inspired heatmap from height/uv
        float t = saturate(input.uv.x * 0.5 + (0.5 + 0.5 * sin(input.worldPos.y * 1.4)) * 0.5);
        float3 c0 = float3(0.18, 0.08, 0.38);
        float3 c1 = float3(0.12, 0.52, 0.72);
        float3 c2 = float3(0.28, 0.82, 0.45);
        float3 c3 = float3(0.98, 0.88, 0.18);
        float3 ramp = (t < 0.333)
            ? lerp(c0, c1, t * 3.0)
            : ((t < 0.666) ? lerp(c1, c2, (t - 0.333) * 3.0) : lerp(c2, c3, (t - 0.666) * 3.0));
        baseCol = float4(ramp, pc.primaryColor.a);
    } else if (pc.colorMode == 8u) {
        // Fresnel view-angle gradient (primary -> secondary -> accent)
        float ndv = saturate(abs(dot(N, V)));
        float f = pow(1.0 - ndv, max(0.6, pc.fresnelPower));
        float3 fg = (f < 0.5)
            ? lerp(pc.primaryColor.rgb, pc.secondaryColor.rgb, f * 2.0)
            : lerp(pc.secondaryColor.rgb, pc.accentColor.rgb, (f - 0.5) * 2.0);
        baseCol = float4(fg, pc.primaryColor.a);
    }

    float3 rgb = baseCol.rgb;
    float alpha = baseCol.a;

    if (pc.shadingMode == 2u) {
        // Unlit
        rgb = baseCol.rgb * (1.0 + pc.emissiveIntensity);
    } else if (pc.shadingMode == 6u) {
        // NormalDebug
        rgb = N * 0.5 + 0.5;
    } else if (pc.shadingMode == 4u) {
        // Procedural Studio MatCap (ceramic/metallic CAD shading)
        if (dot(N, V) < 0.0) N = -N;
        float3 up = abs(V.y) < 0.99 ? float3(0.0, 1.0, 0.0) : float3(1.0, 0.0, 0.0);
        float3 right = normalize(cross(up, V));
        float3 camUp = cross(V, right);
        float2 muv = float2(dot(N, right), dot(N, camUp)) * 0.5 + 0.5;
        float key = saturate(1.0 - length(muv - float2(0.32, 0.72)) * 1.35);
        float fill = saturate(1.0 - length(muv - float2(0.76, 0.30)) * 1.65) * 0.45;
        float spec = pow(saturate(1.0 - length(muv - float2(0.35, 0.74)) * 2.4), max(2.0, pc.shininess * 0.25)) * pc.specularStrength;
        float rim = pow(1.0 - saturate(dot(N, V)), max(0.8, pc.fresnelPower)) * pc.fresnelStrength;
        rgb = baseCol.rgb * (pc.ambientStrength + pc.diffuseStrength * (key + fill))
            + pc.accentColor.rgb * (spec + rim)
            + baseCol.rgb * pc.emissiveIntensity;
    } else if (pc.shadingMode == 5u) {
        // Technical CAD Blueprint / X-Ray Fresnel
        float ndv = saturate(abs(dot(N, V)));
        float fresnel = pow(1.0 - ndv, max(1.0, pc.fresnelPower));
        float3 fillCol = lerp(pc.primaryColor.rgb * 0.28, pc.secondaryColor.rgb, fresnel);
        rgb = fillCol + pc.accentColor.rgb * (fresnel * (0.65 + pc.fresnelStrength)) + baseCol.rgb * pc.emissiveIntensity;
        alpha = saturate(pc.primaryColor.a * (0.28 + 0.72 * fresnel));
    } else if (pc.shadingMode == 7u) {
        // Hologram: scanlines + bright Fresnel rim + glowing core
        float ndv = saturate(abs(dot(N, V)));
        float fresnel = pow(1.0 - ndv, max(0.8, pc.fresnelPower));
        float scan = 0.55 + 0.45 * sin(input.worldPos.y * max(8.0, pc.gridScale * 4.0));
        float fineScan = 0.8 + 0.2 * sin(input.worldPos.y * max(24.0, pc.gridScale * 14.0));
        float3 holo = lerp(baseCol.rgb * 0.35, pc.accentColor.rgb, fresnel) * scan * fineScan;
        rgb = holo + pc.accentColor.rgb * (fresnel * (0.85 + pc.fresnelStrength)) + baseCol.rgb * (0.25 + pc.emissiveIntensity);
        alpha = saturate(pc.primaryColor.a * (0.22 + 0.78 * saturate(fresnel + scan * 0.28)));
    } else if (pc.shadingMode == 8u) {
        // X-Ray: clean silhouette-weighted translucency
        float ndv = saturate(abs(dot(N, V)));
        float edge = pow(1.0 - ndv, max(1.2, pc.fresnelPower));
        rgb = lerp(baseCol.rgb * 0.15, pc.accentColor.rgb, edge) + baseCol.rgb * pc.emissiveIntensity;
        alpha = saturate(pc.primaryColor.a * (0.12 + 0.88 * edge));
    } else if (pc.shadingMode == 9u) {
        // Procedural Studio Metallic: environment horizon reflection + sharp specular
        if (dot(N, V) < 0.0) N = -N;
        float3 R = reflect(-V, N);
        float horizon = smoothstep(-0.25, 0.35, R.y);
        float3 skyCol = lerp(pc.secondaryColor.rgb * 0.4, pc.accentColor.rgb * 1.1, horizon);
        float band = exp(-pow((R.y - 0.18) * 6.5, 2.0)) * 0.9;
        float fresnel = 0.04 + 0.96 * pow(1.0 - saturate(dot(N, V)), 5.0);
        float3 metalTint = lerp(baseCol.rgb, float3(1.0, 1.0, 1.0), fresnel * 0.55);
        rgb = metalTint * (skyCol * (0.55 + pc.diffuseStrength) + band * (0.6 + pc.specularStrength))
            + baseCol.rgb * (pc.ambientStrength * 0.3 + pc.emissiveIntensity);
    } else if (pc.shadingMode == 10u) {
        // Gooch Technical Illustration (warm/cool tone ramp + crisp highlight)
        if (dot(N, V) < 0.0) N = -N;
        float3 L = (pc.lightCount > 0u) ? normalize(-pc.lights[0].posOrDir) : normalize(float3(0.5, 0.8, 0.4));
        float t = 0.5 * dot(N, L) + 0.5;
        float3 cool = pc.secondaryColor.rgb * 0.55 + float3(0.05, 0.12, 0.28);
        float3 warm = baseCol.rgb * 0.75 + float3(0.28, 0.18, 0.05);
        float3 H = normalize(L + V);
        float spec = smoothstep(0.92, 0.97, max(dot(N, H), 0.0)) * (0.4 + pc.specularStrength);
        float rim = pow(1.0 - saturate(dot(N, V)), max(1.0, pc.fresnelPower)) * pc.fresnelStrength;
        rgb = lerp(cool, warm, t) + pc.accentColor.rgb * (spec + rim * 0.5) + baseCol.rgb * pc.emissiveIntensity;
    } else if (pc.shadingMode == 11u) {
        // Artistic Ink Sketch / Cross-Hatching
        if (dot(N, V) < 0.0) N = -N;
        float3 L = (pc.lightCount > 0u) ? normalize(-pc.lights[0].posOrDir) : normalize(float3(0.5, 0.8, 0.4));
        float lum = saturate(dot(N, L) * 0.75 + 0.25);
        float scale = max(12.0, pc.gridScale * 4.5);
        float h1 = abs(sin((input.uv.x + input.uv.y) * scale * 3.14159));
        float h2 = abs(sin((input.uv.x - input.uv.y) * scale * 3.14159));
        float ink = 0.0;
        if (lum < 0.65) ink = max(ink, 1.0 - smoothstep(0.12, 0.25, h1));
        if (lum < 0.38) ink = max(ink, 1.0 - smoothstep(0.12, 0.25, h2));
        float silhouette = 1.0 - smoothstep(0.18, 0.34, saturate(dot(N, V)));
        ink = saturate(max(ink * 0.75, silhouette));
        rgb = lerp(baseCol.rgb * (0.7 + 0.3 * lum), pc.secondaryColor.rgb * 0.15, ink);
    } else {
        // Lit (0), TwoSided (1), Toon (3)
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
                diff = smoothstep(0.08, 0.14, diff) * 0.45 + smoothstep(0.55, 0.62, diff) * 0.55;
            }

            float3 H = normalize(L + V);
            float ndh = twoSided ? abs(dot(N, H)) : max(dot(N, H), 0.0);
            float spec = pow(ndh, max(2.0, pc.shininess)) * (pc.shadingMode == 3u ? 0.35 : 1.0);

            litRgb += baseCol.rgb * lt.color * (pc.diffuseStrength * diff * atten)
                    + lt.color * (pc.specularStrength * spec * atten);
        }

        float rim = pow(1.0 - saturate(abs(dot(N, V))), max(0.5, pc.fresnelPower)) * pc.fresnelStrength;
        rgb = litRgb + pc.accentColor.rgb * rim + baseCol.rgb * pc.emissiveIntensity;
    }

    if (wireframeOverlay) {
        float gs = max(1.0, pc.gridScale);
        float2 grid = abs(frac(input.uv * gs - 0.5) - 0.5) / max(float2(1e-5, 1e-5), fwidth(input.uv * gs));
        float lineFactor = 1.0 - min(min(grid.x, grid.y), 1.0);
        rgb = lerp(rgb, pc.accentColor.rgb * 1.15, lineFactor * 0.72);
    }

    if (contourLines) {
        float spacing = max(1e-3, pc.contourSpacing);
        float coord = input.worldPos.y / spacing;
        float distPx = abs(frac(coord - 0.5) - 0.5) / max(1e-5, fwidth(coord));
        float lineW = max(0.5, pc.contourWidthPx);
        float lineFactor = 1.0 - smoothstep(lineW * 0.5 - 0.5, lineW * 0.5 + 0.5, distPx);
        rgb = lerp(rgb, pc.accentColor.rgb * 1.2, lineFactor * 0.85);
    }

    return float4(rgb, alpha);
}
