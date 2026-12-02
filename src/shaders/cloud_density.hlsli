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

// Coverage, convection and deck organization follow the planet and wind.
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
    float farField = smoothstep(1700, 9000, footprint);
    float smallWeather = lerp(c.a, a.r, farField);
    float weather = a.r * 0.55 + b.r * 0.23 + smallWeather * 0.15 + front * 0.07;
    float threshold = 1.035 - cloudLayer.z;
    float coverage = smoothstep(threshold - 0.11, threshold + 0.11, weather);
    float convection = smoothstep(0.34, 0.66, 0.55 * b.a + 0.45 * c.r);
    float deck = smoothstep(0.30, 0.70, a.a);
    return float3(coverage, convection, deck);
}

float cloudDetailBand(float3 position, float footprint, float period, float3 phase) {
    // The Worley channel has 16 feature cells across the periodic volume.
    // Fade this band across its sampling limit, independently of the others.
    float feature = period / 16;
    float visible = 1 - smoothstep(feature * 0.25, feature * 0.67, footprint);
    [branch] if (visible <= 0) return 0;
    float value = cloudNoise.SampleLevel(cloudSampler, position / period + phase, cloudLod(footprint, period)).b;
    float mean = cloudNoise.SampleLevel(cloudSampler, 0.5, 6).b;
    return (value - mean) * visible * visible;
}

float cloudDensity(float3 position, float height, float footprint, float detailFootprint, float3 weather, bool erode) {
    float bottom = cloudLayer.x - atmosphere.x, thickness = cloudLayer.y - cloudLayer.x;
    float h = (height - bottom) / thickness;
    if (h <= 0 || h >= 1 || weather.x <= 0.001) return 0;
    float period = cloudShape.y * 8;
    float3 up = normalize(position);
    float3 basePosition = position - up * (height - bottom);
    float lod = cloudLod(footprint, period);
    float4 column = cloudNoise.SampleLevel(cloudSampler, basePosition / (period * 0.32), lod + 1.65);
    // Regional stratocumulus decks merge into convection towers. Their height
    // is tied to the column, so the profile stays coherent as the camera climbs.
    float top = lerp(0.15, 0.98, saturate(0.42 * weather.y + 0.80 * column.r));
    float deck = weather.z * (1 - weather.y);
    float localH = h / top;
    if (localH >= 1.27) return 0;
    // Vertical scale follows the convective height. The low-frequency warp
    // and a smaller cellular band round out the shoulders of each volume.
    float stretch = clamp(cloudShape.y / max(1, thickness * top), 1, 24);
    float3 q = (basePosition + up * (height - bottom) * stretch) / period;
    q += (column.rab - 0.5) * 0.10;
    float resolved = 1 - smoothstep(cloudShape.y * 0.12, cloudShape.y, footprint);
    float shape = 0.51;
    [branch] if (resolved > 0) {
        float4 volume = cloudNoise.SampleLevel(cloudSampler, q, cloudLod(footprint * sqrt(stretch), period));
        float billow = cloudNoise.SampleLevel(cloudSampler, q * 2.13 + float3(0.29, 0.73, 0.17), lod + 1).b;
        shape = lerp(shape, 0.67 * volume.g + 0.33 * volume.b + 0.25 * (billow - 0.5), resolved);
    }
    // Displace the upper boundary with a world-space cellular field. The
    // rounded lobes can extend past the column height as well as carve into it.
    float lobePeriod = cloudShape.y * 1.6;
    float lobeVisibility = 1 - smoothstep(lobePeriod / 64, lobePeriod / 24, footprint);
    float crestHeight = localH;
    [branch] if (lobeVisibility > 0) {
        float3 lobePosition = position / lobePeriod + (column.bga - 0.5) * 0.13;
        float4 lobe = cloudNoise.SampleLevel(cloudSampler, lobePosition, cloudLod(footprint, lobePeriod));
        float crown = smoothstep(0.37, 0.83, localH);
        float relief = 0.76 * (lobe.b - 0.48) + 0.20 * (lobe.g - 0.5);
        crestHeight -= clamp(relief, -0.30, 0.27) * crown * lobeVisibility;
        shape += (lobe.b - 0.49) * lerp(0.55, 0.30, crown) * lobeVisibility;
    }
    if (crestHeight >= 1) return 0;
    float baseFade = smoothstep(0, lerp(0.19, 0.08, deck), localH);
    float capStart = lerp(lerp(0.47, 0.67, deck), lerp(0.67, 0.78, deck), lobeVisibility);
    float cap = smoothstep(capStart, 1, crestHeight);
    // The displaced crest can reach the top of the global shell.
    float shellFade = 1 - smoothstep(0.92, 1, h);
    // Coarser samples filter the shape but use the same extinction threshold.
    // Lowering it at a distance filled clear weather gaps with a thin veil.
    float threshold = 0.61 - weather.x * (0.26 + 0.08 * deck) + cap * 0.24;
    float body = shape - threshold;
    [branch] if (body <= 0) return 0;
    [branch] if (erode && cloudShape.z > 0 && body < 0.27 && detailFootprint < cloudShape.y * (0.5 * 0.67 / 16)) {
        float edge = cloudDetailBand(position, detailFootprint, cloudShape.y * 0.5, float3(0.37, 0.11, 0.67));
        float curl = cloudDetailBand(position.zxy, detailFootprint, cloudShape.y * 0.13, float3(0.19, 0.71, 0.43));
        float wisps = cloudDetailBand(position.yzx, detailFootprint, cloudShape.y * 0.055, float3(0.83, 0.37, 0.17));
        // Erode the implicit surface before extinction conversion. Detail
        // falls away towards the dense core and cannot create detached wisps.
        float surface = 1 - smoothstep(0.07, 0.27, body);
        body -= surface * cloudShape.z * (0.13 * max(0, -edge) + 0.10 * max(0, -curl) + 0.07 * max(0, -wisps));
    }
    float densityWidth = lerp(0.24, 0.15, lobeVisibility);
    return smoothstep(0, densityWidth, body) * baseFade * (1 - cap) * shellFade;
}

float cloudSample(float3 position, float height, float footprint, float detailFootprint, out float3 weather) {
    if (height <= cloudLayer.x - atmosphere.x || height >= cloudLayer.y - atmosphere.x) {
        weather = 0;
        return 0;
    }
    float3 advected = position + cloudRotationOffset(position, cloudWind.xy);
    weather = cloudWeather(advected, footprint);
    return cloudDensity(advected, height, footprint, detailFootprint, weather, true);
}

float cloudSample(float3 position, float height, float footprint, float detailFootprint) {
    float3 weather;
    return cloudSample(position, height, footprint, detailFootprint, weather);
}
