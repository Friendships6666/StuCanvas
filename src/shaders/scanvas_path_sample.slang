// Raw path commands are expanded on the GPU into the SCanvas line-buffer ABI.
struct PathCommand {
    float4 previous;
    float4 startAndVerb;
    float4 controlAndWeight;
    float4 secondControl;
    float4 endpoint;
};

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
    PathCommand* src;
    SegmentData* dst;
    SegmentData* strokeDst;
    uint count;
    float strokeProgress;
};

[[vk::push_constant]]
PushConstants pc;

static const uint kSamples = 16;
static const uint kGroupSize = 64;
groupshared float chunkLengths[kGroupSize];

float3 evaluate(PathCommand cmd, uint verb, uint i) {
    const float3 a = cmd.startAndVerb.xyz;
    const float3 b = cmd.endpoint.xyz;
    if (i == 0) return a;
    if (i == kSamples) return b;

    const float t = float(i) / float(kSamples);
    const float s = 1.0 - t;
    const float3 q = cmd.controlAndWeight.xyz;
    if (verb == 2) return lerp(lerp(a, q, t), lerp(q, b, t), t);
    if (verb == 3) {
        const float3 r = cmd.secondControl.xyz;
        const float3 m = lerp(q, r, t);
        return lerp(lerp(lerp(a, q, t), m, t), lerp(m, lerp(r, b, t), t), t);
    }
    if (verb == 4) {
        const float w = cmd.controlAndWeight.w;
        const float scale = max(w, 1.0);
        const float wa = (s * s) / scale;
        const float wb = (t * t) / scale;
        const float wq = 2.0 * s * t * (w / scale);
        const float d = wa + wq + wb;
        return (wa / d) * a + (wq / d) * q + (wb / d) * b;
    }
    return lerp(a, b, t);
}

SegmentData sampleEdge(uint index) {
    const uint i = index % kSamples;
    const PathCommand cmd = pc.src[index / kSamples];
    const uint verb = uint(cmd.startAndVerb.w);

    SegmentData edge;
    edge.p0 = evaluate(cmd, verb, i);
    edge.p1 = evaluate(cmd, verb, i + 1);
    edge.pPrev = i == 0 ? edge.p0 : evaluate(cmd, verb, i - 1);
    edge.pNext = i + 1 == kSamples ? edge.p1 : evaluate(cmd, verb, i + 2);
    edge.u0 = float(i) / float(kSamples);
    edge.u1 = float(i + 1) / float(kSamples);
    // 1 joins another sample of this command. 2 joins a different command.
    const bool joinsPrev = cmd.previous.w == 1.0 ||
        (cmd.previous.w == 2.0 && pc.strokeProgress >= 1.0);
    edge.hasPrev = i > 0 ? 1.0 : (joinsPrev ? 2.0 : 0.0);
    edge.hasNext = i + 1 < kSamples ? 1.0 : (cmd.endpoint.w > 0.0 ? 2.0 : 0.0);
    return edge;
}

[shader("compute")]
[numthreads(64, 1, 1)]
void computeMain(uint3 tid : SV_DispatchThreadID, uint lane : SV_GroupIndex) {
    const uint edgeCount = pc.count * kSamples;
    if (pc.strokeProgress >= 1.0) {
        if (tid.x < edgeCount) pc.dst[tid.x] = sampleEdge(tid.x);
        return;
    }

    // One workgroup scans contiguous chunk lengths per path.
    const uint chunkSize = (edgeCount + kGroupSize - 1) / kGroupSize;
    const uint begin = lane * chunkSize;
    const uint end = min(begin + chunkSize, edgeCount);
    float chunkLength = 0.0;
    for (uint i = begin; i < end; ++i) {
        const SegmentData edge = sampleEdge(i);
        pc.dst[i] = edge;
        chunkLength += length(edge.p1 - edge.p0);
    }
    chunkLengths[lane] = chunkLength;
    GroupMemoryBarrierWithGroupSync();
    for (uint stride = 1; stride < kGroupSize; stride *= 2) {
        const float preceding = lane >= stride ? chunkLengths[max(lane, stride) - stride] : 0.0;
        GroupMemoryBarrierWithGroupSync();
        chunkLengths[lane] += preceding;
        GroupMemoryBarrierWithGroupSync();
    }

    // Resample rather than relying on synchronization of raw buffer writes.
    const float stop = pc.strokeProgress * chunkLengths[kGroupSize - 1];
    float distance = lane > 0 ? chunkLengths[max(lane, 1u) - 1] : 0.0;
    for (uint i = begin; i < end; ++i) {
        SegmentData edge = sampleEdge(i);
        const float edgeLength = length(edge.p1 - edge.p0);
        const float remaining = stop - distance;
        if (remaining <= 0.0 || edgeLength == 0.0) {
            edge.hasPrev = -1.0; // Suppress this stroke instance.
        } else if (remaining <= edgeLength) {
            const float t = remaining / edgeLength;
            edge.p1 = lerp(edge.p0, edge.p1, t);
            edge.u1 = lerp(edge.u0, edge.u1, t);
            edge.hasNext = 0.0;
        }
        pc.strokeDst[i] = edge;
        distance += edgeLength;
    }
}
