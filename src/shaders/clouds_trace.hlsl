// Ray marching and lighting integration for the cloud module.
// Split out because MSVC caps one string literal at 16,380 bytes.
struct CloudRay { float3 ray; float opaqueDistance; float4 intervals; float referenceDistance; };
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
    float limit = opaqueDistance;
    // Only limit cloud integration at the planet: this never draws ground or
    // writes scene depth, which remains entirely supplied by actual meshes.
    float2 ground;
    if (dfRaySphere(planetEye(), ray, float2(atmosphere.x + terrainParams.z, 0), ground) && ground.x > 0)
        limit = min(limit, ground.x);
    camera.intervals = cloudIntervals(planetEye(), ray, limit);
    camera.referenceDistance = 0.5 * (camera.intervals.x + camera.intervals.y);
    return camera;
}
struct CloudOutput { float4 light : SV_Target0; float4 distances : SV_Target1; };
CloudOutput traceCloud(CloudRay camera, int2 pixel) {
    CloudOutput result;
    result.light = float4(0, 0, 0, 1);
    result.distances = float4(camera.referenceDistance, camera.opaqueDistance, 0, 0);
    float4 intervals = camera.intervals;
    if (intervals.y <= intervals.x) return result;
    result.distances.z = 1;
    float3 ray = camera.ray;
    uint hash = uint(pixel.x) * 1597334677u ^ uint(pixel.y) * 3812015801u ^ uint(taaFilter.w) * 747796405u;
    hash = (hash ^ (hash >> 16)) * 2246822519u;
    float sampleOffset = 0.5 + (float(hash & 65535u) / 65535 - 0.5) * cloudTemporalFilter.y;
    float transmittance = 1, weightedDistance = 0, weight = 0;
    float3 radiance = 0;
    float mu = dot(ray, sunlight.xyz);
    float phase = 0.8 * cloudPhase(mu, 0.65) + 0.2 * cloudPhase(mu, -0.2);
    float pixelAngle = 2 / max(1, cloudRender.w * projection.y);
    [loop] for (int segment = 0; segment < 2; ++segment) {
        float start = intervals[segment * 2], end = intervals[segment * 2 + 1];
        if (end <= start || transmittance < 0.005) continue;
        int steps = int(cloudRender.y);
        // Near strata need finer sampling than the orbital default. A view from
        // under a deck integrates a 40-80 km span with the same step count the
        // orbit view spends on hundreds of kilometres, so each sample is about a
        // kilometre wide and every detail band fades out against its own
        // footprint window: the deck loses all structure and reads as a blurred
        // sheet. Doubling the steps while the segment starts close to the camera
        // is cheap, because those frames are the ones with clouds filling the
        // screen at the same time as the march is short.
        if (start < 40000) steps = min(steps * 2, 192);
        float span = end - start;
        float curve = 1 - smoothstep(30000, 150000, start);
        DF3 anchor = df3Add(planetEye(), df3Scale(ray, start));
        float altitude = dfAltitude(anchor, float2(atmosphere.x, 0));
        float delta = altitude * (2 * atmosphere.x + altitude);
        float radial = dot(anchor.hi, ray) + dot(anchor.lo, ray);
        float sunRadial = dot(anchor.hi, sunlight.xyz) + dot(anchor.lo, sunlight.xyz);
        // Sun colour and sky ambient come from the same atmosphere model the
        // surface uses: the beam is tinted by the air it crossed before reaching
        // the cloud, and the sky term is the fraction of it scattered into the
        // column above. Both only vary slowly across a single ray, so they are
        // evaluated once per segment instead of once per sample.
        float topDelta = (atmosphere.y - atmosphere.x) * (atmosphere.y + atmosphere.x);
        float sunLength = dot(sunlight.xyz, sunlight.xyz);
        float3 sunTint = pow(exp(-extinction(sunlightDepth(delta, sunRadial, sunLength, topDelta))), 0.45);
        float2 column = density(delta) * atmosphere.zw;
        float3 skyT = exp(-extinction(column));
        float3 skyAmbient = 1 - skyT;
        // Multiple scattering dominates inside the cloud, so the ambient term
        // is pulled toward neutral: straight skylight keeps the dusty red of a
        // thick Martian atmosphere and turns cloud interiors into brown smudge.
        float skyLum = dot(skyAmbient, float3(0.2126, 0.7152, 0.0722));
        float3 ambient = lerp(skyAmbient, skyLum * float3(0.85, 0.93, 1.06), 0.55) * 1.9;
        float raySquared = dot(ray, ray);
        [loop] for (int i = 0; i < steps; ++i) {
            float a = float(i) / steps, b = float(i + 1) / steps;
            float s0 = lerp(a, a * a, curve), s1 = lerp(b, b * b, curve);
            float step = span * (s1 - s0);
            float middle = start + span * (0.5 * (s0 + s1));
            // Keep the near strata close to their midpoints so newly resolved
            // curls do not crawl with the frame jitter. Distant strata still
            // use the full offset to hide long-step integration bands.
            float offset = lerp(0.5, sampleOffset, lerp(0.20, 1, smoothstep(6000, 75000, middle)));
            float t = span * lerp(s0, s1, offset), distance = start + t;
            result.distances.w += 1;
            float localDelta = delta + t * (2 * radial + t * raySquared);
            float height = localDelta / (sqrt(max(0, atmosphere.x * atmosphere.x + localDelta)) + atmosphere.x);
            float3 position = anchor.hi + (anchor.lo + ray * t);
            float footprint = max(distance * pixelAngle, step * 0.5);
            float detailFootprint = max(footprint, step * 0.85);
            float localH = 0, facing = 1;
            float sampleDensity = cloudSample(position, height, footprint, detailFootprint, localH, facing);
            if (sampleDensity <= 0.0001) continue;
            float h = saturate(localH);
            // Extinction profile through the column: the body is densest in its
            // lower half where the condensation is, and thins toward the cap.
            // A single constant made every cell read as a film: the same
            // optical depth whether the ray clipped the fluffy top or bored
            // through the mass, so a tower never accumulated thickness.
            float columnExtinction = cloudLayer.w * (0.85 + 0.35 * (1 - h));
            float alpha = 1 - exp(-sampleDensity * columnExtinction * step);
            float3 sun = cloudSun(position, height, footprint);
            float day = smoothstep(-0.12, 0.08, dot(normalize(position), sunlight.xyz));
            float3 sunRadiance = sunTint * (sun.x * 0.72 + sun.y * 0.44 + sun.z * 0.22);
            float powder = 1 - exp(-sampleDensity * 2.0);
            // Silver lining: the light that entered the cloud through a thin
            // shell and exits toward the viewer. Two factors gate it -- how much
            // cloud the ray has already crossed (transmittance, so the glow
            // only sits on the outer skin and never inside the core) and how
            // much cloud stands between this sample and the sun (sun.x, so the
            // rim lands on the lit side and disappears on the shadow side).
            // Without it the outline of every cell is a hard luminance step:
            // real cumulus at this altitude always show a bright fringe.
            // The alpha gate keeps the rim off samples that barely register: a
            // hair of cloud gave alpha*(1-alpha) a small but non-zero value, and
            // multiplied by 16 the fringe lit up as single-pixel white flecks
            // wherever a distant tower's edge was near the march step size.
            float rim = saturate(alpha * (1 - alpha) * 4) * smoothstep(0.15, 0.35, alpha)
                        * pow(transmittance, 1.2) * sun.x;
            // Light entering from the top decays as it penetrates the layer.
            // Without this term the whole deck is lit uniformly and every puff
            // reads as a flat paper cut-out, which is the main reason the field
            // never looked like cumulus no matter how the phase was tuned.
            // The 0.35 floor stands in for multiple scattering deeper down: a
            // pure exp() turned the 24 km preset into black blobs from orbit.
            float tau = min(3.6, cloudLayer.w * (cloudLayer.y - cloudLayer.x) * 0.55);
            float shade = 0.16 + 0.84 * exp(-(1 - h) * tau);
            float3 light = (ambient * (0.22 + 0.78 * h) + 20 * phase * sunRadiance *
                            (0.30 + 0.70 * powder) * lerp(0.45, 1.0, facing)) * day * shade +
                           phase * sunRadiance * 16.0 * rim * day + 0.002;
            float w = transmittance * alpha;
            radiance += w * light;
            weightedDistance += w * distance;
            weight += w;
            transmittance *= 1 - alpha;
            if (transmittance < 0.005) break;
        }
    }
    if (weight > 0.00001) {
        float meanDistance = weightedDistance / weight;
        float3 airTransmittance;
        float3 air = scatter(planetEye(), ray, meanDistance, airTransmittance);
        // Approximate the atmospheric segment in front of the cloud layer.
        // Premultiplied radiance + remaining transmittance compose into HDR.
        result.light = float4(radiance * airTransmittance + air * (1 - transmittance), transmittance);
        result.distances.x = meanDistance;
    }
    return result;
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
    if (cloudTemporal.x > 0.5 && cloudTemporal.y > 0.5 && !active && camera.intervals.y > camera.intervals.x) {
        CloudOutput skipped;
        skipped.light = float4(0, 0, 0, -1); // Never composed directly; temporal resolve fills this pixel.
        skipped.distances = float4(camera.referenceDistance, camera.opaqueDistance, -1, 0);
        return skipped;
    }
    return traceCloud(camera, pixel);
}
