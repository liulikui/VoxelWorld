// Planetary cloud prototype. Global weather controls where clouds exist;
// local 3D noise only shapes those regions. Each scale is filtered separately.
Texture2D<float> gDepth : register(t2);
Texture3D<float4> cloudNoise : register(t6);
Texture2D<float4> cloudLighting : register(t7);
Texture2D<float4> cloudDistances : register(t8);
TextureCube<float4> seaWeatherCube : register(t38);
SamplerState cloudSampler : register(s1);

float cloudLod(float footprint, float period) {
    return clamp(log2(max(1, footprint * 64 / period)), 0, 6);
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

float2 cloudWeather(float3 position, float footprint) {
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
    float coverage = smoothstep(threshold - 0.11, threshold + 0.11, weather);
    return float2(coverage, a.a);
}

float4 largeCloudWeather(float3 position,float footprint) {
    [branch] if (cloudSea.x<=0) return 0;
    // The cube supplies the same spherical systems to view rays and shadow
    // rays. Footprint is in meters along the reference sphere.
    const float mip=clamp(log2(max(1,footprint*256/(atmosphere.x*1.5707963))),0,8);
    float4 weather=seaWeatherCube.SampleLevel(cloudSampler,position,mip);
    weather.x=smoothstep(.13,.84,weather.x)*cloudSea.x*smoothstep(.02,.42,cloudLayer.z);
    return weather;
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

float localCloudWeight(float distance) {
    return (1 - smoothstep(35000, 220000, distance)) * saturate(cloudShape.z);
}

float cloudFastMotion(float distance,float travel) {
    return (1-smoothstep(140000,180000,distance))*smoothstep(100,660,travel);
}

float cloudSample(float3 position, float height, float footprint, float detailFootprint, float localWeight) {
    float bottom = cloudLayer.x - atmosphere.x, thickness = cloudLayer.y - cloudLayer.x;
    float h = (height - bottom) / thickness;
    if (h <= 0 || h >= 1) return 0;
    const float bank = orographicCloud(position);
    position += cloudRotationOffset(position, cloudWind.xy);
    const float4 sea = largeCloudWeather(position, footprint);
    float2 weather = cloudWeather(position, footprint);
    const float ordinaryCover = max(weather.x, bank);
    weather.x = max(ordinaryCover, sea.x);
    if (weather.x <= 0.001) return 0;
    float period = cloudShape.y * 8;
    // Convection height: a mid-scale field decides how tall this column grows.
    // Without it every cell tops out at the same altitude and the deck reads as
    // one flat sheet instead of a field of towers with different heights.
    float tower = cloudNoise.SampleLevel(cloudSampler, position / period, cloudLod(footprint, period)).r;
    float top = lerp(0.38, 1.0, saturate(lerp(weather.y, tower, 0.65)));
    top = lerp(top, .48 + .42 * sea.y + .11 * tower, sea.x);
    float profile = smoothstep(0, 0.10, h) * (1 - smoothstep(top * 0.72, top, h));
    if (profile <= 0 && localWeight <= .001) return 0;
    float verticalStretch = clamp(cloudShape.y / (thickness * 0.6), 1, 24);
    float3 shapedPosition = position + normalize(position) * (height - bottom) * (verticalStretch - 1);
    float3 q = shapedPosition / period;
    float shape = cloudNoise.SampleLevel(cloudSampler, q, cloudLod(footprint, period)).g;
    // Remove unresolved billows rather than inventing thousands of tiny clouds
    // at orbital distances. The global weather mask remains unchanged.
    float detail = 1 - smoothstep(3000, 35000, footprint);
    shape = lerp(0.5, shape, detail);
    float amount = saturate((shape - 0.60 + weather.x * 0.22) * 5);
    // Preserve large holes in oceanic decks, even when the ray footprint
    // has filtered away the individual billows.
    const float sheet = sea.x * smoothstep(.23, .68, .54 * shape + .32 * sea.z + .28 * sea.w);
    const float macroAmount = max(amount, sheet);
    // Strictly preserve the far-field silhouette: clear air in the macro field
    // stays clear as the camera approaches instead of spawning new local clouds.
    if (macroAmount <= 0.001) return 0;
    float baseAmount = macroAmount;
    [branch] if (cloudShape.z > 0 && baseAmount > 0 && baseAmount < 1 && detailFootprint < cloudShape.y * (0.5 * 0.67 / 16)) {
        float edge = cloudDetailBand(position, detailFootprint, cloudShape.y * 0.5, float3(0.37, 0.11, 0.67));
        float curl = cloudDetailBand(position.zxy, detailFootprint, cloudShape.y * 0.13, float3(0.19, 0.71, 0.43));
        float wisps = cloudDetailBand(position.yzx, detailFootprint, cloudShape.y * 0.055, float3(0.83, 0.37, 0.17));
        // The zero-mean bands affect the partially occupied boundary. The
        // baseAmount*(1-baseAmount) envelope preserves clear air and opaque cores.
        baseAmount = saturate(baseAmount + baseAmount * (1 - baseAmount) * cloudShape.z * (0.62 * edge + 0.57 * curl + 0.43 * wisps));
    }
    const float globalDensity = baseAmount * profile;
    [branch] if (localWeight <= .001) return globalDensity;

    // Progressive multi-scale 3D billow refinement anchored to the far-field
    // macro silhouette (macroAmount, top). Each octave fades in by its own
    // spatial footprint so approaching the planet smoothly resolves meso lobes,
    // cumulus domes, fine billows, and wispy rims on top of existing clouds
    // without replacing their distribution or creating brightness seams.
    const float3 up = normalize(position);
    const float form = clamp(cloudShape.y * .78, 14000, 47000);
    const float3 horizontal = position - up * (height - bottom);
    const float zScale = min(1.0, 9000.0 / max(1.0, thickness));
    const float3 localPos = horizontal + up * ((height - bottom) * zScale);
    const float mesoPeriod = form * 2.8;
    const float mesoN = cloudNoise.SampleLevel(cloudSampler, localPos / mesoPeriod + float3(.61, .23, .47), cloudLod(footprint, mesoPeriod)).g - .485;
    const float lobeWeight = localWeight * (1 - smoothstep(260, 1150, footprint));
    const float billowWeight = localWeight * (1 - smoothstep(110, 540, detailFootprint));
    float convN = 0, lobeN = 0, billowN = 0, rim = 0;
    [branch] if (lobeWeight > .001) {
        const float4 convection = cloudNoise.SampleLevel(cloudSampler, horizontal / form + float3(.17, .51, .72), cloudLod(footprint, form));
        const float3 bend = (convection.rgb - .5) * min(3600, form * .11) * lobeWeight;
        const float3 volume = localPos + bend;
        convN = convection.g - .485;
        lobeN = cloudNoise.SampleLevel(cloudSampler, volume / (form * .68), cloudLod(footprint, form * .68)).g - .485;
        [branch] if (billowWeight > .001) {
            const float billowZ = min(1.0, 14000.0 / max(1.0, thickness));
            const float3 fineVolume = horizontal + up * ((height - bottom) * billowZ) + bend;
            billowN = cloudNoise.SampleLevel(cloudSampler, fineVolume.zxy / (form * .275) + float3(.43, .79, .21), cloudLod(detailFootprint, form * .275)).g - .485;
            rim = cloudDetailBand(fineVolume.yzx, detailFootprint, form * .17, float3(.31, .67, .12));
        }
    }

    // Physical height-to-width capped dome relief: broad rolling cloud tops on
    // thick shells (preventing tall vertical spikes) and lush cumulus domes on
    // thinner decks. Valleys carve deeper than crests protrude so the far-field
    // top envelope and brightness stay consistent across the transition.
    const float mesoRelief = min(.34, 3400.0 / max(1.0, thickness));
    const float convRelief = min(.44, 2200.0 / max(1.0, thickness));
    const float lobeRelief = min(.30, 1400.0 / max(1.0, thickness));
    const float domeDelta = (localWeight * mesoN * mesoRelief + lobeWeight * (convN * convRelief + lobeN * lobeRelief)) * 2.2;
    const float shapedDome = domeDelta > 0 ? domeDelta * .55 : domeDelta * 1.20;
    const float edgeTaper = lerp(.78, 1.0, smoothstep(.05, .50, macroAmount));
    const float refinedTop = clamp(lerp(top, top * edgeTaper, localWeight) + shapedDome, .20, .99);
    const float topStart = refinedTop * lerp(.72, .82, lobeWeight);
    const float refinedProfile = smoothstep(0.0, lerp(.10, .12, lobeWeight), h) *
                                 (1.0 - smoothstep(topStart, refinedTop, h));
    if (refinedProfile <= 0) return 0;

    // Sculpt edges and upper crowns inside the macro silhouette:
    // - edgeBand vanishes as macroAmount -> 0 and softens in opaque cores
    // - upper crown carving separates the top half into distinct 3D cumulus
    //   billows with shadowed valleys while the lower deck keeps the far-field
    //   silhouette connected and intact.
    const float structure = localWeight * mesoN * .75 + lobeWeight * lobeN * 1.15 + billowWeight * (billowN * .95 + rim * .50);
    const float heightFrac = saturate(h / max(.08, refinedTop));
    const float upperMask = smoothstep(.26, .64, heightFrac);
    const float edgeBand = smoothstep(0.0, .20, macroAmount) * (1.0 - .65 * macroAmount);
    const float sculptedAmount = saturate(baseAmount + edgeBand * 1.25 * structure);
    const float crownSignal = convN * .55 + lobeN * 1.35 + billowWeight * (billowN * .95 + rim * .42) + mesoN * .35;
    const float crownEdge = lerp(.050, .130, smoothstep(40, 480, detailFootprint));
    const float crownPuff = smoothstep(-crownEdge, .17 + crownEdge, crownSignal + .05 + .08 * (macroAmount - .5));
    const float finalAmount = lerp(sculptedAmount, sculptedAmount * (.10 + .90 * crownPuff), lobeWeight * upperMask);
    return finalAmount * refinedProfile;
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

float3 cloudSun(float3 position, float height, float footprint,float localWeight) {
    float radial = dot(position, sunlight.xyz);
    float groundDelta = height * (2 * atmosphere.x + height);
    if (radial < 0 && radial * radial > groundDelta) return 0;
    [branch] if (cloudShape.w <= 0) return 1;
    float4 intervals = cloudSolarIntervals(height, radial);
    float extinction = cloudLayer.w * cloudShape.w;
    float optical = 0;
    int farSteps = cloudRender.y <= 32 ? 3 : cloudRender.y >= 96 ? 6 : 4;
    [loop] for (int segment = 0; segment < 2; ++segment) {
        float start = intervals[2 * segment], end = intervals[2 * segment + 1];
        if (end <= start) continue;
        float nearSpan = segment == 0 ? min(end - start, 1600) : 0;
        float farSpan = end - start - nearSpan;
        float previous = start;
        [loop] for (int i = nearSpan > 0 ? 0 : 2; i < farSteps + 2; ++i) {
            float u = max(0, i - 1) / float(farSteps);
            float next = start + (i == 0 ? nearSpan * 0.13 : nearSpan + u * u * farSpan);
            float step = next - previous;
            float t = 0.5 * (next + previous);
            previous = next;
            if (step <= 0) continue;
            float delta = groundDelta + t * (2 * radial + t);
            float h = delta / (sqrt(max(0, atmosphere.x * atmosphere.x + delta)) + atmosphere.x);
            float filter = max(footprint, max(step * 0.65, t * 0.0047));
            const float localLight=localWeight*(1-smoothstep(1400,14500,t));
            optical += cloudSample(position + sunlight.xyz * t,h,filter,filter,localLight)*step*extinction;
            if (optical >= 8) break;
        }
    }
    // Three octaves of progressively weaker extinction stand in for light that
    // has scattered several times inside the cloud. A single exp() left thick
    // cores with only the ambient term, which read as grey cotton instead of
    // the luminous interiors the reference captures show.
    return float3(exp(-optical), exp(-optical * 0.5), exp(-optical * 0.25));
}
