// Rest of the cloud module: ground shadows and the composite/entry points.
// Split from clouds.hlsl because MSVC caps one string literal at 16,380 bytes.

float3 compositeClouds(float3 background, float2 uv, float opaqueDistance) {
    if (cloudRender.x < 0.5 || cloudLayer.z <= 0 || cloudLayer.w <= 0) return background;
    if (all(cloudRender.zw == renderParams.xy)) {
        int2 pixel = min(int2(uv * renderParams.xy), int2(renderParams.xy) - 1);
        if (cloudDistances.Load(int3(pixel, 0)).x > opaqueDistance + max(100, opaqueDistance * 0.01))
            return background;
        float4 cloud = cloudLighting.Load(int3(pixel, 0));
        return cloud.rgb + cloud.a * background;
    }
    float2 p = uv * cloudRender.zw - 0.5;
    int2 first = int2(floor(p));
    float2 fraction = frac(p);
    float4 total = 0;
    float totalWeight = 0;
    [unroll] for (int y = 0; y < 2; ++y) [unroll] for (int x = 0; x < 2; ++x) {
        int2 pixel = clamp(first + int2(x, y), int2(0, 0), int2(cloudRender.zw) - 1);
        float2 distances = cloudDistances.Load(int3(pixel, 0)).xy;
        float w = (x ? fraction.x : 1 - fraction.x) * (y ? fraction.y : 1 - fraction.y);
        // Reject low-resolution samples across foreground/sky discontinuities.
        w *= exp(-abs(distances.y - opaqueDistance) / max(100, opaqueDistance * 0.015));
        if (distances.x > opaqueDistance + max(100, opaqueDistance * 0.01)) w = 0;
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
    float cover = cloudWeather(p + cloudRotationOffset(p, cloudWind.xy), 5000).x;
    float optical = smoothstep(0.15, 0.85, cover) * (cloudLayer.y - cloudLayer.x) * cloudLayer.w * 0.45;
    return 0.25 + 0.75 * exp(-optical);
}
CloudRay makeCloudRay(float2 uv) {
    CloudRay camera;
    camera.intervals = 0; camera.referenceDistance = 0;
    int2 pixel = min(int2(uv * renderParams.xy), int2(renderParams.xy) - 1);
    float depth = gDepth.Load(int3(pixel, 0));
    float3 view = cameraRay(uv);
    float viewLength = length(view);
    float3 ray = view / viewLength;
    float opaqueDistance = depth > 0 ? (projection.z / depth) * viewLength : projection.w;
    camera.ray = ray; camera.opaqueDistance = opaqueDistance;
    if (cloudRender.x < 0.5 || cloudLayer.z <= 0 || cloudLayer.w <= 0) return camera;
    float limit = projection.w;
    // Only limit cloud integration at the planet: this never draws ground or
    // writes scene depth, which remains entirely supplied by actual meshes.
    float2 ground;
    if (dfRaySphere(planetEye(), ray, float2(atmosphere.x + terrainParams.z, 0), ground) && ground.x > 0)
        limit = min(limit, ground.x);
    camera.intervals = cloudIntervals(planetEye(), ray, limit);
    // Keep the sample grid independent of the depth of a foreground object.
    // The integrator clips the visible range without stretching the grid.
    float firstEnd = min(camera.intervals.y, opaqueDistance);
    if (firstEnd > camera.intervals.x)
        camera.referenceDistance = 0.5 * (camera.intervals.x + firstEnd);
    return camera;
}

CloudOutput cloudPS(Sky input) {
    int2 pixel = int2(input.clip.xy);
    CloudRay camera = makeCloudRay(input.clip.xy / cloudRender.zw);
    uint phase = uint(taaFilter.w);
    // Rotate the phase between cycles so a pixel is not permanently paired
    // with one subset of the Halton jitter sequence (especially its base-2 X).
    uint checkerPhase = phase + (phase >> 1u), quarterPhase = phase + (phase >> 2u);
    bool active = cloudTemporal.w < 0.5 || (cloudTemporal.w < 1.5
        ? ((uint(pixel.x + pixel.y) + checkerPhase) & 1u) == 0
        : ((uint(pixel.x) & 1u) | ((uint(pixel.y) & 1u) << 1u)) == (quarterPhase & 3u));
    if (cloudTemporal.x > 0.5 && cloudTemporal.y > 0.5 && !active && camera.referenceDistance > 0) {
        CloudOutput skipped;
        skipped.light = float4(0, 0, 0, -1); // Never composed directly; temporal resolve fills this pixel.
        skipped.distances = float4(camera.referenceDistance, camera.opaqueDistance, -1, 0);
        return skipped;
    }
    return traceCloud(camera, pixel);
}
