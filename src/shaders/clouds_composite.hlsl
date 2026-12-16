// Rest of the cloud module: ground shadows and the composite/entry points.
// Split from clouds.hlsl because MSVC caps one string literal at 16,380 bytes.

float3 compositeClouds(float3 background, float2 uv, float opaqueDistance) {
    if (cloudRender.x < 0.5 || cloudLayer.z <= 0 || cloudLayer.w <= 0) return background;
    float2 p = uv * cloudRender.zw - 0.5;
    int2 first = int2(floor(p));
    float2 fraction = frac(p);
    float4 total = 0;
    float totalWeight = 0;
    const float local=localCloudWeight(opaqueDistance)*(1-smoothstep(1000,27000,opaqueDistance));
    const float depthSigma=lerp(max(100,opaqueDistance*.015),max(2,opaqueDistance*.008),local);
    const float occlusionSlack=lerp(max(100,opaqueDistance*.01),max(2,opaqueDistance*.004),local);
    [unroll] for (int y = 0; y < 2; ++y) [unroll] for (int x = 0; x < 2; ++x) {
        int2 pixel = clamp(first + int2(x, y), int2(0, 0), int2(cloudRender.zw) - 1);
        float2 distances = cloudDistances.Load(int3(pixel, 0)).xy;
        float w = (x ? fraction.x : 1 - fraction.x) * (y ? fraction.y : 1 - fraction.y);
        // Reject low-resolution samples across foreground/sky discontinuities.
        w *= exp(-abs(distances.y-opaqueDistance)/depthSigma);
        if (distances.x>opaqueDistance+occlusionSlack) w=0;
        total += cloudLighting.Load(int3(pixel, 0)) * w;
        totalWeight += w;
    }
    if (totalWeight < 0.0001) return background;
    total /= totalWeight;
    return total.rgb + total.a * background;
}

// Broad weather shadows: deliberately use the global mask so unresolved cloud
// billows do not become a flickering carpet of shadow dots in orbital views.
float cloudGroundShadow(float3 position) {
    if (cloudRender.x < 0.5 || cloudLayer.z <= 0 || cloudLayer.w <= 0) return 1;
    float radius = 0.5 * (cloudLayer.x + cloudLayer.y);
    float b = dot(position, sunlight.xyz);
    float c = dot(position, position) - radius * radius;
    float root = sqrt(max(0, b * b - c));
    float t = b < 0 ? root - b : -c / max(1, root + b);
    float3 p = position + sunlight.xyz * t;
    const float3 advected=p+cloudRotationOffset(p,cloudWind.xy);
    float cover=max(orographicCloud(p),max(cloudWeather(advected,5000).x,largeCloudWeather(advected,5000).x));
    float optical = cover * (cloudLayer.y - cloudLayer.x) * cloudLayer.w * 0.72;
    const float3 relative=(position-planetEyeHi.xyz)-planetEyeLo.xyz;
    return (.22+.78*exp(-optical))*stormGroundShadow(relative);
}

// Volumetric crepuscular sun shafts: marches cloud shadows through valley air inscatter so sunlight
// breaking between dark cloud banks casts dramatic RDR2-style golden beams across ridges and valleys.
float3 crepuscularInscatter(float3 inscatter, float3 viewDir, float airDistance, int2 pixel) {
    if (cloudRender.x < 0.5 || cloudLayer.z <= 0.04 || cloudLayer.w <= 0 || airDistance < 250) return inscatter;
    const float3 eyePos = planetEyeHi.xyz + planetEyeLo.xyz;
    const float eyeAlt = length(eyePos) - atmosphere.x;
    const float cloudBase = cloudLayer.x - atmosphere.x;
    // Fade crepuscular shafts out smoothly as the camera climbs into and above the cloud base.
    const float localMask = 1.0 - smoothstep(cloudBase - 350.0, cloudBase + 550.0, eyeAlt);
    if (localMask <= 0.001) return inscatter;
    const float sunHeight = dot(normalize(eyePos), sunlight.xyz);
    const float day = smoothstep(-0.04, 0.14, sunHeight);
    if (day <= 0.001) return inscatter;

    const float maxDist = min(airDistance, 22000.0);
    const float jitter = frac(52.9829189 * frac(dot(float2(pixel) + fmod(taaFilter.w, 64.0) * 5.588238, float2(0.06711056, 0.00583715))));
    float litSum = 0, wSum = 0;
    [unroll] for (int i = 0; i < 6; ++i) {
        const float u = (float(i) + jitter) / 6.0;
        const float d = maxDist * (0.08 + 0.92 * u * u);
        const float3 p = eyePos + viewDir * d;
        const float pAlt = length(p) - atmosphere.x;
        const float belowCloud = 1.0 - smoothstep(cloudBase - 250.0, cloudBase + 650.0, pAlt);
        const float w = 1.0 - 0.45 * u;
        litSum += lerp(1.0, cloudGroundShadow(p), belowCloud) * w;
        wSum += w;
    }
    const float airLit = saturate(litSum / max(1e-4, wSum));
    const float mu = saturate(dot(viewDir, sunlight.xyz));
    const float shaftPhase = pow(mu, 4.5) * 0.62 + pow(mu, 16.0) * 0.85;
    const float distFactor = smoothstep(300.0, 9500.0, maxDist);
    // Deepen air under dark cloud shadows and add warm golden Mie beams through sunlit cloud breaks.
    const float shadowMod = lerp(1.0, lerp(0.58, 1.12, airLit), localMask * distFactor * 0.85);
    const float beam = max(0.0, airLit - 0.30) * shaftPhase * distFactor * localMask * day;
    const float3 beamTint = lerp(float3(1.10, 0.86, 0.56), float3(1.04, 0.96, 0.82), smoothstep(0.06, 0.40, sunHeight));
    return inscatter * shadowMod + inscatter * beamTint * (beam * 1.15);
}
