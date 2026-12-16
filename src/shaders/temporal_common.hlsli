Texture2D<float4> gMotion : register(t9);
Texture2D<float4> taaHistory : register(t10);
Texture2D<float2> taaHistoryDepth : register(t11);
Texture2D<float4> cloudHistory : register(t12);
Texture2D<float4> cloudHistoryDepth : register(t13);
Texture2D<float4> taaResolved : register(t14);
Texture2D<float4> cloudRaw : register(t15);
Texture2D<float4> cloudRawDepth : register(t16);
SamplerState historySampler : register(s2);

float3 toYCoCg(float3 c) { return float3(dot(c, float3(0.25, 0.5, 0.25)), 0.5 * (c.r - c.b), c.g - 0.5 * (c.r + c.b)); }
float3 fromYCoCg(float3 c) { return float3(c.x + c.y - 0.5 * c.z, c.x + 0.5 * c.z, c.x - c.y - 0.5 * c.z); }
float luma(float3 c) { return dot(c, float3(0.2126, 0.7152, 0.0722)); }
float3 clipHistory(float3 c, float3 lower, float3 upper) {
    float3 center = 0.5 * (lower + upper), extent = max(0.00001, 0.5 * (upper - lower));
    float3 offset = c - center;
    float radius = max(abs(offset.x / extent.x), max(abs(offset.y / extent.y), abs(offset.z / extent.z)));
    return center + offset / max(1, radius);
}
bool validHistoryUv(float2 uv, float2 dimensions) {
    return all(uv >= 0.5 / dimensions) && all(uv <= 1 - 0.5 / dimensions);
}
float3 blendHdr(float3 current, float3 history, float feedback) {
    float a = (1 - feedback) / (1 + luma(current)), b = feedback / (1 + luma(history));
    return (a * current + b * history) / max(1e-6, a + b);
}
float3 karisCompress(float3 c) {
    c = max(0, c);
    return c / (1.0 + luma(c));
}
float3 karisDecompress(float3 c) {
    c = max(0, c);
    return c / max(1e-4, 1.0 - min(0.999, luma(c)));
}
// 5-tap optimized Catmull-Rom bicubic history filter with corner anti-ringing clamp.
float3 sampleCatmullRom5(Texture2D<float4> tex, SamplerState samp, float2 uv, float2 texSize) {
    float2 pos = uv * texSize;
    float2 tc = floor(pos - 0.5) + 0.5;
    float2 f = pos - tc;
    float2 f2 = f * f, f3 = f2 * f;
    float2 w0 = f2 - 0.5 * (f3 + f);
    float2 w1 = 1.5 * f3 - 2.5 * f2 + 1.0;
    float2 w3 = 0.5 * (f3 - f2);
    float2 w2 = 1.0 - w0 - w1 - w3;
    float2 w12 = w1 + w2;
    float2 tc0 = (tc - 1.0) / texSize;
    float2 tc3 = (tc + 2.0) / texSize;
    float2 tc12 = (tc + w2 / max(1e-5, w12)) / texSize;
    float3 s0 = tex.SampleLevel(samp, float2(tc12.x, tc0.y), 0).rgb;
    float3 s1 = tex.SampleLevel(samp, float2(tc0.x, tc12.y), 0).rgb;
    float3 s2 = tex.SampleLevel(samp, float2(tc12.x, tc12.y), 0).rgb;
    float3 s3 = tex.SampleLevel(samp, float2(tc3.x, tc12.y), 0).rgb;
    float3 s4 = tex.SampleLevel(samp, float2(tc12.x, tc3.y), 0).rgb;
    float cw0 = w12.x * w0.y, cw1 = w0.x * w12.y, cw2 = w12.x * w12.y, cw3 = w3.x * w12.y, cw4 = w12.x * w3.y;
    float3 result = (s0 * cw0 + s1 * cw1 + s2 * cw2 + s3 * cw3 + s4 * cw4) / max(1e-5, cw0 + cw1 + cw2 + cw3 + cw4);
    float3 lo = min(s2, min(min(s0, s4), min(s1, s3)));
    float3 hi = max(s2, max(max(s0, s4), max(s1, s3)));
    return clamp(result, max(0, lo), max(0, hi));
}
// Edge-adaptive Robust Contrast-Adaptive Sharpening (RCAS) for crisp grass blades without ringing halos.
float3 tsrRcas(Texture2D<float4> src, int2 pixel, int2 dims, float strength) {
    int2 last = dims - 1;
    float3 c = max(0, src.Load(int3(pixel, 0)).rgb);
    float3 n = max(0, src.Load(int3(clamp(pixel + int2(0, -1), int2(0, 0), last), 0)).rgb);
    float3 s = max(0, src.Load(int3(clamp(pixel + int2(0, 1), int2(0, 0), last), 0)).rgb);
    float3 w = max(0, src.Load(int3(clamp(pixel + int2(-1, 0), int2(0, 0), last), 0)).rgb);
    float3 e = max(0, src.Load(int3(clamp(pixel + int2(1, 0), int2(0, 0), last), 0)).rgb);
    float lc = luma(karisCompress(c));
    float ln = luma(karisCompress(n)), ls = luma(karisCompress(s));
    float lw = luma(karisCompress(w)), le = luma(karisCompress(e));
    float mn = min(lc, min(min(ln, ls), min(lw, le)));
    float mx = max(lc, max(max(ln, ls), max(lw, le)));
    float hitMin = mn / max(1e-4, 4.0 * mx);
    float hitMax = (1.0 - mx) / max(1e-4, 4.0 * mn - 4.0);
    float lobe = max(-hitMin, hitMax);
    float peak = lerp(0.0, -0.18, saturate(strength));
    float weight = clamp(lobe, peak, 0.0) * saturate(strength);
    float3 ringMin = min(c, min(min(n, s), min(w, e)));
    float3 ringMax = max(c, max(max(n, s), max(w, e)));
    float3 sharp = (c + (n + s + w + e) * weight) / max(1e-4, 1.0 + 4.0 * weight);
    return clamp(sharp, ringMin, ringMax);
}
// ACES filmic fit (Narkowicz), then linear -> sRGB. Applied exactly once.
float toSrgb(float x) { return x <= 0.0031308 ? 12.92 * x : 1.055 * pow(x, 1.0 / 2.4) - 0.055; }
float3 acesToneMap(float3 radiance, float exposure) {
    float3 x = max(radiance, 0) * exposure;
    float3 mapped = saturate((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14));
    return float3(toSrgb(mapped.x), toSrgb(mapped.y), toSrgb(mapped.z));
}
float4 finalizeToneMap(float3 radiance) {
    if (renderParams.w < 0.5) return float4(acesToneMap(radiance, renderParams.z), 1);
    float3 x = max(radiance, 0) * renderParams.z;
    float3 mapped = renderParams.w < 1.5 ? x / (1 + x) : saturate(x);
    return float4(toSrgb(mapped.x), toSrgb(mapped.y), toSrgb(mapped.z), 1);
}
// UE5-style TSR 3x3 Karis-weighted spatial gather + rounded YCoCg moments + closest-depth dilation.
void tsrGatherNeighborhood(Texture2D<float4> hdrTex, Texture2D<float> depthTex, int2 centerPx, int2 renMax,
                           float2 renderPos, out float3 currentRgb, out float3 mean, out float3 sigma,
                           out float3 loBox, out float3 hiBox, out float bestDepth, out int2 bestPx,
                           out float minDistSq, out bool anyFoliage) {
    bestDepth = -1; bestPx = centerPx;
    float3 curAccum = 0, mSum = 0, mSq = 0;
    float curW = 0, mW = 0;
    minDistSq = 1e6;
    float3 min9 = 1e20, max9 = -1e20, min5 = 1e20, max5 = -1e20;
    anyFoliage = false;
    [unroll] for (int y = -1; y <= 1; ++y) [unroll] for (int x = -1; x <= 1; ++x) {
        int2 p = clamp(centerPx + int2(x, y), int2(0, 0), renMax);
        float3 rgb = max(0, hdrTex.Load(int3(p, 0)).rgb);
        float d = depthTex.Load(int3(p, 0));
        if (d > bestDepth) { bestDepth = d; bestPx = p; }
        if (d > 0 && gMotion.Load(int3(p, 0)).w >= 255.5) anyFoliage = true;
        float2 delta = (float2(p) + 0.5) - renderPos;
        float distSq = dot(delta, delta);
        minDistSq = min(minDistSq, distSq);
        float w = exp(-2.25 * distSq);
        float kw = w / (1.0 + luma(rgb));
        curAccum += rgb * kw; curW += kw;
        float3 yc = toYCoCg(karisCompress(rgb));
        min9 = min(min9, yc); max9 = max(max9, yc);
        if (abs(x) + abs(y) <= 1) { min5 = min(min5, yc); max5 = max(max5, yc); }
        mSum += yc * w; mSq += yc * yc * w; mW += w;
    }
    currentRgb = max(0, curAccum / max(1e-6, curW));
    mean = mSum / max(1e-6, mW);
    sigma = sqrt(max(0, mSq / max(1e-6, mW) - mean * mean));
    loBox = 0.5 * (min5 + min9); hiBox = 0.5 * (max5 + max9);
}
float tsrFeedback(float oldAge, float motionDisplayPx, float minDistSq, float3 currentRgb, float3 clippedRgb,
                  float histConf, bool anyFoliage) {
    float feedback = min(taaParams.z, oldAge / (oldAge + 1.0));
    feedback /= 1.0 + taaFilter.x * motionDisplayPx * 0.1;
    float upscaleFactor = saturate((1.0 - tsrParams.w) * 2.5);
    if (upscaleFactor > 0.001) {
        float hit = exp(-2.2 * minDistSq);
        feedback = 1.0 - (1.0 - feedback) * lerp(1.0, lerp(0.45, 1.12, hit), upscaleFactor);
    }
    float lCur = luma(currentRgb), lHist = luma(clippedRgb);
    float lDiff = abs(lCur - lHist) / max(0.04, max(lCur, lHist));
    float flickerHold = tsrParams.x * 0.35 * smoothstep(0.08, 0.55, lDiff) *
                        (1.0 - saturate(motionDisplayPx * 0.4)) * (anyFoliage ? 1.0 : 0.45);
    return clamp(lerp(feedback, min(0.96, taaParams.z + 0.05), flickerHold) * histConf, 0.0, 0.97);
}
