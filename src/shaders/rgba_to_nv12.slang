struct RgbaToNv12Push {
    uint width;
    uint height;
};

[[vk::push_constant]]
RgbaToNv12Push gPush;

[[vk::binding(0, 0)]]
Texture2D<float4> gSrcRgba;

[[vk::binding(1, 0)]]
RWTexture2D<float> gDstY;

[[vk::binding(2, 0)]]
RWTexture2D<float2> gDstUV;

float3 rgbToYuv709(float3 rgb) {
    float y  = dot(rgb, float3(0.2126, 0.7152, 0.0722)) * (219.0 / 255.0) + (16.0 / 255.0);
    float cb = dot(rgb, float3(-0.114572, -0.385428, 0.500000)) * (224.0 / 255.0) + (128.0 / 255.0);
    float cr = dot(rgb, float3(0.500000, -0.454153, -0.045847)) * (224.0 / 255.0) + (128.0 / 255.0);
    return saturate(float3(y, cb, cr));
}

[numthreads(8, 8, 1)]
void computeMain(uint3 tid : SV_DispatchThreadID) {
    uint x0 = tid.x * 2u;
    uint y0 = tid.y * 2u;
    if (x0 >= gPush.width || y0 >= gPush.height) {
        return;
    }

    uint x1 = min(x0 + 1u, gPush.width - 1u);
    uint y1 = min(y0 + 1u, gPush.height - 1u);

    float3 c00 = gSrcRgba.Load(int3(int(x0), int(y0), 0)).rgb;
    float3 c10 = gSrcRgba.Load(int3(int(x1), int(y0), 0)).rgb;
    float3 c01 = gSrcRgba.Load(int3(int(x0), int(y1), 0)).rgb;
    float3 c11 = gSrcRgba.Load(int3(int(x1), int(y1), 0)).rgb;

    float3 yuv00 = rgbToYuv709(c00);
    float3 yuv10 = rgbToYuv709(c10);
    float3 yuv01 = rgbToYuv709(c01);
    float3 yuv11 = rgbToYuv709(c11);

    gDstY[uint2(x0, y0)] = yuv00.x;
    if (x0 + 1u < gPush.width) {
        gDstY[uint2(x1, y0)] = yuv10.x;
    }
    if (y0 + 1u < gPush.height) {
        gDstY[uint2(x0, y1)] = yuv01.x;
    }
    if (x0 + 1u < gPush.width && y0 + 1u < gPush.height) {
        gDstY[uint2(x1, y1)] = yuv11.x;
    }

    float2 uvAvg = (yuv00.yz + yuv10.yz + yuv01.yz + yuv11.yz) * 0.25;
    gDstUV[uint2(tid.x, tid.y)] = uvAvg;
}
