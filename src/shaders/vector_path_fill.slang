// Fill a planar path from GPU-generated edges. The bounding quad is only a
// rasterization domain; winding, not the quad triangles, determines coverage.
struct SegmentData {
    float3 pPrev;
    float u0;
    float3 p0;
    float u1;
    float3 p1;
    float hasPrev;
    float3 pNext;
    float hasNext;
};

struct PushConstants {
    float4x4 vp;
    float4 color;
    float4 origin;
    float4 u;
    float4 v;
    float4 bounds;
    SegmentData* edges;
    uint edgeCount;
    uint fillRule;
};

[[vk::push_constant]]
PushConstants pc;

struct V2F {
    float4 pos : SV_Position;
    float2 plane : TEXCOORD0;
};

static const float2 kQuad[6] = {
    float2(0, 0), float2(1, 0), float2(1, 1),
    float2(0, 0), float2(1, 1), float2(0, 1),
};

[shader("vertex")]
V2F vertexMain(uint id : SV_VertexID) {
    V2F output;
    output.plane = lerp(pc.bounds.xy, pc.bounds.zw, kQuad[id]);
    const float3 world = pc.origin.xyz + output.plane.x * pc.u.xyz + output.plane.y * pc.v.xyz;
    output.pos = mul(pc.vp, float4(world, 1.0));
    return output;
}

float2 planePoint(float3 point) {
    const float3 delta = point - pc.origin.xyz;
    const float3 n = cross(pc.u.xyz, pc.v.xyz);
    const float areaSquared = dot(n, n);
    return float2(dot(cross(delta, pc.v.xyz), n), dot(cross(pc.u.xyz, delta), n)) / areaSquared;
}

[shader("fragment")]
float4 fragmentMain(V2F input) : SV_Target {
    // A rotated 2x2 subpixel pattern, mapped into the plane by derivatives.
    const float2 dx = ddx(input.plane);
    const float2 dy = ddy(input.plane);
    const float2 d0 = (dx + 3.0 * dy) * 0.125;
    const float2 d1 = (3.0 * dx - dy) * 0.125;
    const float4 sx = input.plane.x + float4(-d0.x, -d1.x, d1.x, d0.x);
    const float4 sy = input.plane.y + float4(-d0.y, -d1.y, d1.y, d0.y);
    int4 winding = int4(0);
    for (uint i = 0; i < pc.edgeCount; ++i) {
        const SegmentData edge = pc.edges[i];
        const float2 a = planePoint(edge.p0);
        const float2 b = planePoint(edge.p1);
        // Half-open Y intervals count shared vertices once. Horizontal edges
        // contribute no winding. Cross products avoid dividing by the slope.
        if (a.y == b.y) continue;
        const bool up = a.y < b.y;
        const float2 lo = up ? a : b;
        const float2 hi = up ? b : a;
        const bool4 crossing = (lo.y <= sy) & (sy < hi.y) &
            (((hi.x - lo.x) * (sy - lo.y)) > ((hi.y - lo.y) * (sx - lo.x)));
        winding += select(crossing, int4(up ? 1 : -1), int4(0));
    }
    const bool4 inside = pc.fillRule == 1 ? ((winding & int4(1)) != int4(0)) : (winding != int4(0));
    const float coverage = dot(select(inside, float4(1.0), float4(0.0)), float4(0.25));
    if (coverage == 0.0) discard;
    return float4(pc.color.rgb, pc.color.a * coverage);
}
