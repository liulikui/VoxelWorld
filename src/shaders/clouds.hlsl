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

float cloudDetailBand(float3 position, float footprint, float period, float3 phase) {
    // The Worley channel has 16 feature cells across the periodic volume.
    // Fade this band across its sampling limit, independently of the others.
    // The window is deliberately wider than Nyquist: dropping the band the
    // moment its features reach pixel size left distant decks as smooth sheets,
    // and slightly under-sampled edges read better than no edges at all.
    float feature = period / 16;
    float visible = 1 - smoothstep(feature * 0.55, feature * 1.6, footprint);
    [branch] if (visible <= 0) return 0;
    float value = cloudNoise.SampleLevel(cloudSampler, position / period + phase, cloudLod(footprint, period)).b;
    float mean = cloudNoise.SampleLevel(cloudSampler, 0.5, 6).b;
    return (value - mean) * visible * visible;
}

float cloudSample(float3 position, float height, float footprint, float detailFootprint) {
    float bottom = cloudLayer.x - atmosphere.x, thickness = cloudLayer.y - cloudLayer.x;
    // The shell radii stay global so ray/sphere intersection is unchanged, but
    // each column only fills part of that shell: the slab's base and thickness
    // are redefined per direction. Samples outside the local slab return zero,
    // so towers genuinely differ in height instead of all topping out at
    // cloudLayer.y.
    float globalH = (height - bottom) / thickness;
    if (globalH <= 0 || globalH >= 1) return 0;
    position += cloudRotationOffset(position, cloudWind.xy);
    float3 streetPosition = cloudStreetDomain(position);
    float3 weather = cloudWeather(streetPosition, footprint);
    if (weather.x <= 0.001) return 0;
    float localThickness = thickness * lerp(0.24, 1.0, weather.y);
    float localBase = bottom + thickness * 0.10 * (1 - weather.y);
    // Second deck: a thin, diffuse sheet filling the lower third of the shell.
    // Towers alone read as isolated puffs floating over bare ground; a veil
    // beneath them both ties the field together at grazing angles and gives the
    // lit tops something dark to sit against.
    float sheet = 0;
    [branch] if (globalH > 0.04 && globalH < 0.40) {
        float sheetPeriod = cloudShape.y * 1.9;
        float sheetBand = smoothstep(0.04, 0.12, globalH) * (1 - smoothstep(0.20, 0.34, globalH));
        float sn = cloudNoise.SampleLevel(cloudSampler, streetPosition / sheetPeriod + float3(0.23, 0.51, 0.67),
                                          cloudLod(footprint, sheetPeriod)).g;
        sheet = saturate((sn - 0.62 + weather.x * 0.32) * 4.2) * sheetBand * 0.45;
    }
    float h = (height - localBase) / localThickness;
    if (h <= 0 || h >= 1) return sheet;
    float period = cloudShape.y * 3.2;
    // Convection height: a mid-scale field decides how tall this column grows.
    // Without it every cell tops out at the same altitude and the deck reads as
    // one flat sheet instead of a field of towers with different heights.
    float tower = cloudNoise.SampleLevel(cloudSampler, streetPosition / period, cloudLod(footprint, period)).r;
    float top = saturate(lerp(0.45, 1.0, tower));
    // Dome profile instead of a cone: rounding the shoulders and flattening the
    // cap makes a cell read as a cumulus tower with a finite flat top rather than
    // a spike that tapers to a point.
    float dome = saturate(1 - pow(saturate(h / top), 2.6));
    float profile = smoothstep(0, 0.10, h) * pow(dome, 0.55);
    if (profile <= 0) return sheet;
    float verticalStretch = clamp(cloudShape.y / (thickness * 0.6), 1, 24);
    float3 shapedPosition = streetPosition + normalize(position) * (height - localBase) * (verticalStretch - 1);
    float3 q = shapedPosition / period;
    float shape = cloudNoise.SampleLevel(cloudSampler, q, cloudLod(footprint, period)).g;
    // Remove unresolved billows rather than inventing thousands of tiny clouds
    // at orbital distances. The global weather mask remains unchanged.
    float detail = 1 - smoothstep(3000, 35000, footprint);
    shape = lerp(0.5, shape, detail);
    // Convective regimes get sharper edges and a higher extinction so towers
    // read as solid; shallow regimes stay diffuse and low-density.
    float edgeGain = lerp(4.2, 6.0, weather.y);
    float amount = saturate((shape - 0.60 + weather.x * 0.22) * edgeGain);
    [branch] if (cloudShape.z > 0 && amount > 0 && amount < 1 && detailFootprint < cloudShape.y * (0.5 * 0.67 / 16)) {
        float edge = cloudDetailBand(position, detailFootprint, cloudShape.y * 0.5, float3(0.37, 0.11, 0.67));
        float curl = cloudDetailBand(position.zxy, detailFootprint, cloudShape.y * 0.13, float3(0.19, 0.71, 0.43));
        float wisps = cloudDetailBand(position.yzx, detailFootprint, cloudShape.y * 0.055, float3(0.83, 0.37, 0.17));
        // The zero-mean bands affect the partially occupied boundary. The
        // amount*(1-amount) envelope preserves clear air and opaque cores.
        amount = saturate(amount + amount * (1 - amount) * cloudShape.z * (0.62 * edge + 0.57 * curl + 0.43 * wisps));
    }
    // Macro band: the coarsest Worley scale, applied outside the near-detail
    // gate. It keeps horizon-scale decks clumping into masses instead of
    // fading into one smooth sheet once the fine bands are out of range.
    [branch] if (cloudShape.z > 0 && amount > 0 && amount < 1) {
        float macro = cloudDetailBand(position, detailFootprint, cloudShape.y * 5.5, float3(0.47, 0.83, 0.31));
        amount = saturate(amount + amount * (1 - amount) * cloudShape.z * 1.1 * macro);
    }
    return amount * profile * lerp(0.75, 1.35, weather.y) + sheet;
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

float3 cloudSun(float3 position, float height, float footprint) {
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
            optical += cloudSample(position + sunlight.xyz * t, h, filter, filter) * step * extinction;
            if (optical >= 8) break;
        }
    }
    // Three octaves of progressively weaker extinction stand in for light that
    // has scattered several times inside the cloud. A single exp() left thick
    // cores with only the ambient term, which read as grey cotton instead of
    // the luminous interiors the reference captures show.
    return float3(exp(-optical), exp(-optical * 0.5), exp(-optical * 0.25));
}









