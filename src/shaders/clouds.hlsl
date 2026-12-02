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

float cloudPhase(float cosine, float g) {
    return (1 - g * g) / (12.5663706 * pow(max(0.001, 1 + g * g - 2 * g * cosine), 1.5));
}

float4 cloudSolarIntervals(float height, float radial) {
    float topHeight = cloudLayer.y - atmosphere.x;
    float c = (height - topHeight) * (2 * atmosphere.x + height + topHeight);
    float root = sqrt(max(0, radial * radial - c));
    float span = radial < 0 ? root - radial : -c / max(1, root + radial);
    float bottom = cloudLayer.x - atmosphere.x;
    float innerC = (height - bottom) * (2 * atmosphere.x + height + bottom);
    float gap = radial * radial - innerC;
    [branch] if (radial < 0 && gap > 0) {
        float exitGap = -radial + sqrt(gap);
        return float4(0, innerC / exitGap, exitGap, span);
    }
    return float4(0, max(0, span), 0, 0);
}

float3 cloudSun(float3 position, float height, float footprint, float3 weather) {
    float radial = dot(position, sunlight.xyz);
    float groundDelta = height * (2 * atmosphere.x + height);
    if (radial < 0 && radial * radial > groundDelta) return 0;
    [branch] if (cloudShape.w <= 0) return 1;
    float4 intervals = cloudSolarIntervals(height, radial);
    float extinction = cloudLayer.w * cloudShape.w;
    float optical = 0;
    int farSteps = cloudRender.y <= 32 ? 2 : cloudRender.y >= 96 ? 4 : 3;
    float nearFilter = min(footprint, max(350, cloudShape.y * 0.019));
    float projected = lerp(nearFilter, footprint, smoothstep(2500, 7000, footprint));
    [loop] for (int segment = 0; segment < 2; ++segment) {
        float start = intervals[2 * segment], end = intervals[2 * segment + 1];
        if (end <= start) continue;
        float nearSpan = segment == 0 ? min(end - start, 700) : 0;
        float farSpan = end - start - nearSpan;
        float previous = start;
        [loop] for (int i = nearSpan > 0 ? 0 : 1; i <= farSteps; ++i) {
            float u = float(i) / farSteps;
            float next = start + nearSpan + u * u * farSpan;
            float step = next - previous;
            float t = 0.5 * (next + previous);
            previous = next;
            if (step <= 0) continue;
            float delta = groundDelta + t * (2 * radial + t);
            float h = delta / (sqrt(max(0, atmosphere.x * atmosphere.x + delta)) + atmosphere.x);
            // Filter along the light ray. A long view-ray step must not erase
            // the nearby occluders that give a crest its shading.
            float filter = max(projected, max(step * 0.55, t * 0.0047));
            float3 p = position + sunlight.xyz * t;
            p += cloudRotationOffset(p, cloudWind.xy);
            // Weather varies over hundreds of kilometres. Share the view
            // sample's weather for nearby shadow taps with similar filtering;
            // each tap still evaluates its own column and 3D density.
            float3 localWeather = weather;
            [branch] if (t > 1100 || abs(filter - footprint) > 600)
                localWeather = cloudWeather(p, filter);
            // The solar integral uses the same large shapes and crest relief.
            // Fine visual erosion is too small for these wider shadow strata.
            optical += cloudDensity(p, h, filter, filter, localWeather, false) * step * extinction;
            if (optical >= 16) break;
        }
        if (optical >= 16) break;
    }
    // Three octaves of progressively weaker extinction stand in for light that
    // has scattered several times inside the cloud. A single exp() left thick
    // cores with only the ambient term, which read as grey cotton instead of
    // the luminous interiors the reference captures show.
    float broad = exp(-optical * 0.25);
    float medium = broad * broad;
    return float3(medium * medium, medium, broad);
}

struct CloudRay { float3 ray; float opaqueDistance; float4 intervals; float referenceDistance; };
struct CloudOutput { float4 light : SV_Target0; float4 distances : SV_Target1; };
CloudOutput traceCloud(CloudRay camera, int2 pixel) {
    CloudOutput result;
    result.light = float4(0, 0, 0, 1);
    result.distances = float4(camera.referenceDistance, camera.opaqueDistance, 0, 0);
    float4 intervals = camera.intervals;
    if (camera.referenceDistance <= 0) return result;
    result.distances.z = 1;
    float3 ray = camera.ray;
    uint framePhase = cloudTemporal.x > 0.5 ? uint(taaFilter.w) : 0u;
    uint hash = uint(pixel.x) * 1597334677u ^ uint(pixel.y) * 3812015801u ^ framePhase * 747796405u;
    hash = (hash ^ (hash >> 16)) * 2246822519u;
    // Use a stationary spatial offset when accumulation is off so the raw
    // march does not turn long grazing steps into coherent contour bands.
    float jitterStrength = cloudTemporal.x > 0.5 ? cloudTemporalFilter.y : 0.6;
    float rayNoise = float(hash >> 8u) * (1.0 / 16777216.0);
    float transmittance = 1, weightedDistance = 0, weight = 0;
    float3 radiance = 0;
    float mu = dot(ray, sunlight.xyz);
    float phase = 0.86 * cloudPhase(mu, 0.68) + 0.14 * cloudPhase(mu, -0.22);
    float broadPhase = cloudPhase(mu, 0.22);
    float diffusePhase = cloudPhase(mu, 0.03);
    float pixelAngle = 2 / max(1, cloudRender.w * projection.y);
    int steps = int(cloudRender.y);
    [loop] for (int segment = 0; segment < 2; ++segment) {
        float start = intervals[segment * 2], end = intervals[segment * 2 + 1];
        float visibleEnd = min(end, camera.opaqueDistance);
        if (visibleEnd <= start || transmittance < 0.005) continue;
        float span = end - start;
        float visibleSpan = visibleEnd - start;
        // Spend more strata near the viewer on long tangent rays, but
        // approach linear sampling when the entire cloud is far away.
        float nearScale = max(1300, cloudShape.y * 0.085) + start * 0.48;
        float logSpan = log2(1 + span / nearScale);
        float previous = 0;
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
        float3 ambient = 0.24 * skyAmbient + (0.12 + skyLum * 0.85) * float3(0.53, 0.73, 1.04);
        float raySquared = dot(ray, ray);
        [loop] for (int i = 0; i < steps; ++i) {
            float fraction = float(i + 1) / steps;
            float boundary = logSpan > 0.02 ? nearScale * (exp2(logSpan * fraction) - 1) : span * fraction;
            float next = i + 1 == steps ? span : clamp(boundary, previous, span);
            if (previous >= visibleSpan) break;
            float clipped = min(next, visibleSpan);
            float stratum = next - previous;
            float step = clipped - previous;
            if (step <= 0) continue;
            // Long strata need decorrelation even when the camera is inside
            // the layer. Keep tightly spaced samples stable during flight.
            float noise = frac(rayNoise + float(i + segment * steps) * 0.61803399);
            float jitter = jitterStrength * lerp(0.25, 1, smoothstep(90, 650, stratum));
            float offset = 0.5 + (noise - 0.5) * jitter;
            float t = lerp(previous, clipped, offset), distance = start + t;
            previous = next;
            result.distances.w += 1;
            float localDelta = delta + t * (2 * radial + t * raySquared);
            float height = localDelta / (sqrt(max(0, atmosphere.x * atmosphere.x + localDelta)) + atmosphere.x);
            float3 position = anchor.hi + (anchor.lo + ray * t);
            float footprint = max(distance * pixelAngle, stratum * 0.65);
            // Give fine erosion a wider filter through the mid-distance LOD
            // transitions. The large volume and crest keep their own footprint.
            float detailFootprint = max(footprint, stratum * 0.85) *
                                    lerp(1, 1.60, smoothstep(6000, 33000, distance));
            float3 weather;
            float sampleDensity = cloudSample(position, height, footprint, detailFootprint, weather);
            if (sampleDensity <= 0.0001) continue;
            float alpha = 1 - exp(-sampleDensity * cloudLayer.w * step);
            float3 sun = cloudSun(position, height, footprint, weather);
            float h = saturate((height - (cloudLayer.x - atmosphere.x)) / (cloudLayer.y - cloudLayer.x));
            float day = smoothstep(-0.12, 0.08, dot(normalize(position), sunlight.xyz));
            float edge = 1 + 0.45 * smoothstep(0.35, 1, mu) * (1 - sampleDensity);
            // Diffuse scattering builds inside the volume. Thin, side-lit
            // edges receive less fill, while forward scatter keeps a silver rim.
            float inside = smoothstep(0.03, 0.64, sampleDensity + 0.28 * (1 - transmittance));
            float scattering = 0.82 * phase * sun.x * edge +
                               inside * (0.42 * broadPhase * sun.y + 0.24 * diffusePhase * sun.z);
            float ambientAccess = (0.42 + 0.58 * h) * (0.26 + 0.74 * sun.z) * (0.58 + 0.42 * inside);
            float3 light = 18 * scattering * sunTint + ambient * ambientAccess * day + 0.002;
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
