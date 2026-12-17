// SCanvas Industrial Miter-Joint Screen-Space SDF Polyline Strip (BDA + ShaderObject + Dynamic Rendering)
struct SegmentData {
    float3 pPrev;
    float  u0;
    float3 p0;
    float  u1;
    float3 p1;
    float  hasPrev;
    float3 pNext;
    float  hasNext;
};

struct PushConstants {
    float4x4 vp;
    float4   primaryColor;
    float4   secondaryColor;
    float4   accentColor;
    float2   viewportSize;
    float    halfWidthPx;
    float    aaFeather;
    float    glowIntensity;
    uint     colorMode;      // 0=Solid, 1=GradU, 2=GradV, 3=Radial
    uint     styleMode;      // 0=Solid, 1=Dashed, 2=Dotted
    float    outlineWidthPx;
    float    dashPeriodPx;
    float    dashDuty;
    float    dashPhase;
    float    ringThickness;
    float    pulsePhase;
    float    pulseWidth;
    float    pulseIntensity;
    float    pathCoverage;
    SegmentData* segments;
    uint     _pad1;
    uint     _pad2;
};

[[vk::push_constant]]
PushConstants pc;

struct V2F {
    float4 pos : SV_Position;
    nointerpolation float2 scr0 : TEXCOORD0;
    nointerpolation float2 scr1 : TEXCOORD1;
    nointerpolation float2 uvRange : TEXCOORD2; // (u0, u1)
    nointerpolation float2 joins : TEXCOORD3;
};

static const float2 kQuad[6] = {
    float2(0.0, -1.0),
    float2(1.0, -1.0),
    float2(1.0,  1.0),
    float2(0.0, -1.0),
    float2(1.0,  1.0),
    float2(0.0,  1.0)
};

void computeMiter(float2 tangentA, float2 tangentB, float2 normalCurr, float pad,
                  out float2 outMiter, out float outMiterLen) {
    float2 normalA = float2(-tangentA.y, tangentA.x);
    float2 normalB = float2(-tangentB.y, tangentB.x);
    float2 miterDir = normalA + normalB;
    float lenSq = dot(miterDir, miterDir);
    if (lenSq < 1e-5) {
        outMiter = normalCurr;
        outMiterLen = pad;
        return;
    }
    outMiter = miterDir / sqrt(lenSq);
    float denom = dot(outMiter, normalCurr);
    if (denom > 0.25) {
        outMiterLen = min(pad / denom, pad * 3.0);
    } else {
        outMiterLen = pad * 3.0;
    }
}

[shader("vertex")]
V2F vertexMain(uint vId : SV_VertexID, uint iId : SV_InstanceID) {
    V2F outVert;
    uint corner = vId % 6;
    SegmentData seg = pc.segments[iId];
    if (seg.hasPrev < 0.0) {
        outVert.pos = float4(2.0, 0.0, 0.0, 1.0);
        outVert.scr0 = outVert.scr1 = outVert.uvRange = outVert.joins = float2(0.0);
        return outVert;
    }

    float4 cPrev = mul(pc.vp, float4(seg.pPrev, 1.0));
    float4 c0    = mul(pc.vp, float4(seg.p0, 1.0));
    float4 c1    = mul(pc.vp, float4(seg.p1, 1.0));
    float4 cNext = mul(pc.vp, float4(seg.pNext, 1.0));
    if (cPrev.w < 1e-4) cPrev.w = 1e-4;
    if (c0.w    < 1e-4) c0.w    = 1e-4;
    if (c1.w    < 1e-4) c1.w    = 1e-4;
    if (cNext.w < 1e-4) cNext.w = 1e-4;

    float2 halfVp  = pc.viewportSize * 0.5;
    float2 scrPrev = (cPrev.xy / cPrev.w) * halfVp;
    float2 scr0    = (c0.xy    / c0.w)    * halfVp;
    float2 scr1    = (c1.xy    / c1.w)    * halfVp;
    float2 scrNext = (cNext.xy / cNext.w) * halfVp;

    float2 diffCurr = scr1 - scr0;
    float lenCurr = length(diffCurr);
    float2 tangentCurr = (lenCurr > 1e-4) ? (diffCurr / lenCurr) : float2(1.0, 0.0);
    float2 normalCurr  = float2(-tangentCurr.y, tangentCurr.x);

    float pad = pc.halfWidthPx + pc.outlineWidthPx + pc.aaFeather + (pc.glowIntensity > 0.0 ? pc.halfWidthPx * 1.4 : 0.0) + 1.0;

    float2 miter0 = normalCurr;
    float miterLen0 = pad;
    bool useMiter0 = false;
    if (seg.hasPrev > 0.5) {
        float2 diffPrev = scr0 - scrPrev;
        float lenPrev = length(diffPrev);
        if (lenPrev > 1e-4) {
            computeMiter(diffPrev / lenPrev, tangentCurr, normalCurr, pad, miter0, miterLen0);
            useMiter0 = true;
        }
    }

    float2 miter1 = normalCurr;
    float miterLen1 = pad;
    bool useMiter1 = false;
    if (seg.hasNext > 0.5) {
        float2 diffNext = scrNext - scr1;
        float lenNext = length(diffNext);
        if (lenNext > 1e-4) {
            computeMiter(tangentCurr, diffNext / lenNext, normalCurr, pad, miter1, miterLen1);
            useMiter1 = true;
        }
    }

    float2 q = kQuad[corner];
    float2 targetScr;
    if (q.x < 0.5) {
        targetScr = useMiter0 ? (scr0 + miter0 * (q.y * miterLen0))
                              : (scr0 - tangentCurr * pad + normalCurr * (q.y * pad));
    } else {
        targetScr = useMiter1 ? (scr1 + miter1 * (q.y * miterLen1))
                              : (scr1 + tangentCurr * pad + normalCurr * (q.y * pad));
    }

    float4 clipBase = lerp(c0, c1, q.x);
    float2 targetNdc = targetScr / halfVp;
    outVert.pos = float4(targetNdc * clipBase.w, clipBase.z, clipBase.w);
    outVert.scr0 = scr0;
    outVert.scr1 = scr1;
    outVert.uvRange = float2(seg.u0, seg.u1);
    outVert.joins = float2(seg.hasPrev, seg.hasNext);
    return outVert;
}

[shader("fragment")]
float4 fragmentMain(V2F input) : SV_Target {
    float2 fragScr = input.pos.xy - pc.viewportSize * 0.5;
    float2 ab = input.scr1 - input.scr0;
    float abLenSq = dot(ab, ab);
    float abLen = sqrt(max(abLenSq, 1e-6));
    float segT = (abLenSq > 1e-6) ? saturate(dot(fragScr - input.scr0, ab) / abLenSq) : 0.0;
    float2 closest = input.scr0 + ab * segT;
    float dist = length(fragScr - closest);

    if (pc.pathCoverage > 0.0) {
        // Approximate pixel coverage at both stroke edges, even below one pixel.
        const float hw = pc.halfWidthPx;
        float strokeDist = dist;
        float capCoverage = 1.0;
        // 1 = butt, 2 = round, 3 = square. Command boundaries retain
        // the existing rounded connection; only contour ends receive caps.
        if (pc.pathCoverage != 2.0 && abLenSq > 1e-6) {
            const float2 dir = ab / abLen;
            const float2 delta = fragScr - input.scr0;
            const float along = dot(delta, dir);
            const float extension = pc.pathCoverage == 3.0 ? hw : 0.0;
            const float clipStart = input.joins.x == 0.0 ? saturate(0.5 + along + extension) : 1.0;
            const float clipEnd = input.joins.y == 0.0 ? saturate(0.5 + abLen - along + extension) : 1.0;
            capCoverage = min(clipStart, clipEnd);
            if ((input.joins.x == 0.0 && along < 0.0) ||
                (input.joins.y == 0.0 && along > abLen)) {
                strokeDist = abs(dot(delta, float2(-dir.y, dir.x)));
            }
        }
        const float coverage = capCoverage * (saturate(0.5 + hw - strokeDist) - saturate(0.5 - hw - strokeDist));
        if (coverage <= 0.002) discard;
        return float4(pc.primaryColor.rgb, pc.primaryColor.a * coverage);
    }

    float hw = max(0.5, pc.halfWidthPx);
    float feather = max(0.5, pc.aaFeather);
    float sdf = dist - hw;

    // Optional screen-space dashed / dotted pattern
    if (pc.styleMode != 0u && pc.dashPeriodPx > 1.0) {
        float period = pc.dashPeriodPx;
        float arcPx = segT * abLen + pc.dashPhase * period;
        float cell = frac(arcPx / period) * period;
        if (pc.styleMode == 1u) { // Dashed
            float dashLen = period * clamp(pc.dashDuty, 0.1, 0.95);
            float dDash = abs(cell - dashLen * 0.5) - dashLen * 0.5;
            sdf = max(sdf, dDash);
        } else { // Dotted
            float dotCenter = period * 0.5;
            float alongDiff = cell - dotCenter;
            float perpDiff = dist;
            sdf = length(float2(alongDiff, perpDiff)) - hw;
        }
    }

    float alpha = 1.0 - smoothstep(-feather, 0.0, sdf);
    float outerAlpha = alpha;
    float outlineMask = 0.0;
    if (pc.outlineWidthPx > 0.05) {
        outerAlpha = 1.0 - smoothstep(pc.outlineWidthPx - feather, pc.outlineWidthPx, sdf);
        outlineMask = saturate(outerAlpha - alpha);
    }

    float u = lerp(input.uvRange.x, input.uvRange.y, segT);
    float v = saturate(dist / hw);

    float t = 0.0;
    if (pc.colorMode == 1u) t = u;
    else if (pc.colorMode == 2u) t = v;
    else if (pc.colorMode == 3u) t = saturate(dist / hw);

    float4 baseCol = lerp(pc.primaryColor, pc.secondaryColor, t);
    float3 rgb = baseCol.rgb;

    // Animated traveling synaptic signal pulse along u in [0, 1]
    float pulseBoost = 0.0;
    if (pc.pulseIntensity > 0.0) {
        float dPhase = abs(frac(u - pc.pulsePhase + 0.5) - 0.5);
        float pw = max(0.02, pc.pulseWidth);
        pulseBoost = exp(-(dPhase * dPhase) / (pw * pw * 0.5)) * pc.pulseIntensity;
        rgb = lerp(rgb, pc.accentColor.rgb * (1.0 + pulseBoost), saturate(pulseBoost * 0.85));
    }

    rgb = lerp(rgb, pc.accentColor.rgb, outlineMask);

    float effGlow = pc.glowIntensity + pulseBoost * 0.45;
    if (effGlow > 0.0) {
        float glow = exp(-max(0.0, sdf) * (1.8 / max(1.0, hw))) * effGlow;
        float outA = saturate(max(outerAlpha, glow * 0.6) * baseCol.a);
        if (outA <= 0.002) discard;
        return float4(rgb * (outerAlpha + glow), outA);
    }

    if (outerAlpha <= 0.002) discard;
    return float4(rgb, outerAlpha * baseCol.a);
}
