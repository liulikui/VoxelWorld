// Planetary cloud prototype. Global weather controls where clouds exist;
// local 3D noise only shapes those regions. Each scale is filtered separately.
Texture2D<float> gDepth : register(t2);
Texture3D<float4> cloudNoise : register(t6);
Texture2D<float4> cloudLighting : register(t7);
Texture2D<float4> cloudDistances : register(t8);
SamplerState cloudSampler : register(s1);

float cloudLod(float footprint, float period) {
    return clamp(log2(max(1, footprint * 64 / period)), 0, 6);
}

// Cloud streets: stretch cells downwind with a *periodic integer* stretch. The
// sampling coordinate along the street axis is divided by an integer n, which
// makes features n times longer; every n-th texture period then lines up
// exactly, so the tileable noise wraps without a seam. Dividing by a fractional
// factor (round seven) pulled the whole field off by up to 0.4 planet radii;
// keeping n integral is what makes this a local deformation instead of a
// relabelling of the planet.
float3 cloudStreetDomain(float3 position) {
    [branch] if (cloudWind.z <= 0.001) return position;
    const float3 axis = normalize(float3(0.62, 0, 0.78));
    float3 side = normalize(cross(axis, float3(0, 1, 0)));
    float3 up = cross(axis, side);
    float stretch = 1 + floor(cloudWind.z * 1.2 + 0.6); // 1..4, integer
    return axis * (dot(position, axis) / stretch) + side * dot(position, side) + up * dot(position, up);
}

float cloudStreetMask(float3 direction, float seed) {
    const float3 axis = normalize(float3(0.62, 0, 0.78));
    float latitude = dot(direction, axis);
    // ~850 km spacing on a Mars-sized planet; the seed shifts band phase so the
    // pattern is not locked to the planet frame origin.
    float bands = 0.5 + 0.5 * sin(latitude * 45.0 + seed * 6.0);
    return bands;
}

// Subtract the inner sphere from the outer sphere, preserving BOTH intervals
// for rays that cross the hollow layer. This also handles cameras inside it.
float4 cloudIntervals(DF3 eye, float3 ray, float limit) {
    float2 outer, inner;
    if (!dfRaySphere(eye, ray, float2(cloudLayer.y, 0), outer)) return 0;
    float a = max(0, outer.x), b = min(limit, outer.y);
    if (b <= a) return 0;
    if (!dfRaySphere(eye, ray, float2(cloudLayer.x, 0), inner) || inner.y <= a || inner.x >= b)
        return float4(a, b, 0, 0);
    float2 first = float2(a, min(b, inner.x)), second = float2(max(a, inner.y), b);
    if (first.y <= first.x) return second.y > second.x ? float4(second, 0, 0) : 0;
    return float4(first, second.y > second.x ? second : float2(0, 0));
}

float3 cloudWeather(float3 position, float footprint) {
    float3 direction = normalize(position);
    float3 seed = terrainParams.y * float3(0.137, 0.273, 0.197);
    float3 q = direction * (atmosphere.x / (4 * cloudShape.x)) + seed;
    float lod = cloudLod(footprint, 4 * cloudShape.x);
    float4 a = cloudNoise.SampleLevel(cloudSampler, q, lod);
    float3 warp = float3(a.a - 0.5, a.r - 0.5, a.a - a.r) * 0.24;
    float4 b = cloudNoise.SampleLevel(cloudSampler, q * 2.03 + warp + float3(0.31, 0.67, 0.19), lod + 1);
    float4 c = cloudNoise.SampleLevel(cloudSampler, q * 5.17 + warp * 1.7 + float3(0.73, 0.11, 0.43), lod + 2.4);
    float front = 0.5 + 0.5 * sin(dot(direction, float3(8, 13, 3)) + a.a * 4);
    float weather = a.r * 0.55 + b.r * 0.23 + c.a * 0.15 + front * 0.07;
    float threshold = 1.035 - cloudLayer.z;
    // Bias the coverage threshold along zonal bands: cells stay intact, but the
    // deck opens into clear streets between them.
    float street = cloudStreetMask(direction, seed.x);
    weather += (street - 0.5) * 0.18 * saturate(cloudWind.z);
    float coverage = smoothstep(threshold - 0.11, threshold + 0.11, weather);
    // Synoptic regime: the coarsest channel decides whether this region is a
    // deep-convection zone or a shallow sheet. Regional variation is what keeps
    // a planet-scale deck from looking like one texture tiled everywhere.
    float regime = saturate((a.a - 0.42) * 2.4 + (b.a - 0.5) * 0.5);
    return float3(coverage, regime, weather);
}

