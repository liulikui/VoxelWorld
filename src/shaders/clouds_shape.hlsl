// Shape construction for the cloud module. Rationale for every step below
// lives in CLOUD-UPGRADE.md: MSVC caps one string literal at 16,380 bytes.

float cloudDetailBand(float3 position, float footprint, float period, float3 phase) {
    float feature = period / 16;
    float visible = 1 - smoothstep(feature * 0.55, feature * 1.6, footprint);
    [branch] if (visible <= 0) return 0;
    float value = cloudNoise.SampleLevel(cloudSampler, position / period + phase, cloudLod(footprint, period)).b;
    float mean = cloudNoise.SampleLevel(cloudSampler, 0.5, 6).b;
    return (value - mean) * visible * visible;
}

float cloudSample(float3 position, float height, float footprint, float detailFootprint, out float localHeight, out float facing) {
    float bottom = cloudLayer.x - atmosphere.x, thickness = cloudLayer.y - cloudLayer.x;
    float globalH = (height - bottom) / thickness;
    localHeight = globalH;
    facing = 1.0;
    if (globalH <= 0 || globalH >= 1) return 0;
    position += cloudRotationOffset(position, cloudWind.xy);
    float3 streetPosition = cloudStreetDomain(position);
    float warpPeriod = cloudShape.y * 7.0;
    float3 warp = cloudNoise.SampleLevel(cloudSampler, streetPosition / warpPeriod + float3(0.13, 0.29, 0.47),
                                         cloudLod(footprint, warpPeriod)).rgb - 0.5;
    streetPosition += warp * cloudShape.y * 0.55;
    float3 weather = cloudWeather(streetPosition, footprint);
    float clusterPeriod = cloudShape.y * 1.1;
    float clusterField = cloudNoise.SampleLevel(cloudSampler,
                                                streetPosition / clusterPeriod + float3(0.37, 0.13, 0.71),
                                                cloudLod(footprint, clusterPeriod)).r;
    float clusterErosion = cloudDetailBand(streetPosition, detailFootprint, clusterPeriod * 0.30,
                                           float3(0.83, 0.19, 0.47));
    float cluster = smoothstep(0.38, 0.60, clusterField + clusterErosion * 0.9);
    if (weather.x <= 0.001) return 0;
    float stormPeriod = cloudShape.y * 2.6;
    float stormField = cloudNoise.SampleLevel(cloudSampler, streetPosition / stormPeriod + float3(0.29, 0.75, 0.11),
                                              cloudLod(footprint, stormPeriod)).g;
    float storm = smoothstep(0.60, 0.80, stormField) * smoothstep(0.15, 0.60, cluster);
    float fairDepth = min(thickness, 8000.0) * lerp(0.40, 1.0, weather.y);
    float localThickness = lerp(fairDepth, thickness * 0.90, storm);
    float localBase = bottom + thickness * 0.10 * (1 - weather.y);
    float sheet = 0;
    [branch] if (globalH > 0.005) {
        float sheetPeriod = cloudShape.y * 1.9;
        float gk = (height - bottom) * 0.001;
        float sheetBand = smoothstep(0.3, 1.1, gk) * (1 - smoothstep(2.2, 3.8, gk));
        float sn = cloudNoise.SampleLevel(cloudSampler, streetPosition / sheetPeriod + float3(0.23, 0.51, 0.67),
                                          cloudLod(footprint, sheetPeriod)).g;
        float patchPeriod = cloudShape.y * 2.4;
        float patch = cloudNoise.SampleLevel(cloudSampler, streetPosition / patchPeriod + float3(0.61, 0.17, 0.29),
                                             cloudLod(footprint, patchPeriod)).r;
        float open = smoothstep(0.20, 0.66, patch + weather.x * 0.18);
        sheet = saturate((sn - 0.627 + weather.x * 0.34) * 4.86) * sheetBand * 0.42 * open;
        sheet *= lerp(0.04, 1.0, cluster);
        [branch] if (sheet > 0.002 && cloudShape.z > 0) {
            float lobe = cloudDetailBand(streetPosition, detailFootprint, cloudShape.y * 0.75, float3(0.53, 0.41, 0.79));
            float layer = cloudDetailBand(streetPosition.yzx, detailFootprint, cloudShape.y * 0.22, float3(0.29, 0.67, 0.47));
            sheet = saturate(sheet * (1 + cloudShape.z * (0.85 * lobe + 0.55 * layer)));
        }
    }
    float h = (height - localBase) / localThickness;
    if (h <= 0 || h >= 1) return sheet;
    localHeight = h;
    float amountScale = 1;
    float period = cloudShape.y * 3.2;
    float3 up = normalize(position);
    float3 t1 = normalize(cross(up, float3(0, 1, 0)) + float3(0.0001, 0, 0));
    float3 t2 = cross(up, t1);
    float3 volPos = streetPosition + up * ((height - localBase) * 0.45);
    float tower = cloudNoise.SampleLevel(cloudSampler, streetPosition / period, cloudLod(footprint, period)).r;
    float top = saturate(lerp(0.45, 1.0, tower));
    float cellPeriod = cloudShape.y * 0.42;
    float3 cellSample = cloudNoise.SampleLevel(cloudSampler, streetPosition / cellPeriod + float3(0.23, 0.71, 0.37),
                                               cloudLod(footprint, cellPeriod)).rgb;
    float cell = saturate((cellSample.r - 0.46) * 3.4);
    if (cellPeriod * 0.28 > footprint) top = lerp(top, saturate(0.26 + cellSample.g * 1.05), 0.6);
    top = lerp(top, 1.0, storm);
    float puffPeriod = 6500.0;
    float3 puffPhase = float3(0.41, 0.67, 0.23);
    float puffLod = cloudLod(footprint, puffPeriod);
    float puffA = cloudNoise.SampleLevel(cloudSampler, streetPosition / puffPeriod + puffPhase, puffLod).g;
    float puffB = cloudNoise.SampleLevel(cloudSampler, volPos / 2400.0 + float3(0.77, 0.19, 0.51),
                                         cloudLod(footprint, 2400.0)).g;
    float lobeA = saturate((puffA - 0.42) * 2.6);
    float lobeB = saturate((puffB - 0.40) * 3.4);
    float puffTop = 0.30 + 0.80 * lobeA + 0.42 * lobeB;
    float puffAmp = clamp(localThickness * 0.46, 800.0, 3600.0);
    [branch] if (puffPeriod / 5 > footprint) {
        top = saturate(top * 0.50 + puffTop * 0.72);
        amountScale = 1;
    }
    [branch] if (cloudShape.z > 0 && puffPeriod / 9 > footprint) {
        float eps = 300.0;
        float bl = cloudLod(footprint, 2400.0);
        float3 bp = float3(0.77, 0.19, 0.51);
        float d1 = saturate((cloudNoise.SampleLevel(cloudSampler, (volPos + t1 * eps) / 2400.0 + bp, bl).g - 0.40) * 3.4)
                 - saturate((cloudNoise.SampleLevel(cloudSampler, (volPos - t1 * eps) / 2400.0 + bp, bl).g - 0.40) * 3.4);
        float d2 = saturate((cloudNoise.SampleLevel(cloudSampler, (volPos + t2 * eps) / 2400.0 + bp, bl).g - 0.40) * 3.4)
                 - saturate((cloudNoise.SampleLevel(cloudSampler, (volPos - t2 * eps) / 2400.0 + bp, bl).g - 0.40) * 3.4);
        float s1 = d1 * puffAmp * 0.42 / (2 * eps);
        float s2 = d2 * puffAmp * 0.42 / (2 * eps);
        float3 n = normalize(-s1 * t1 - s2 * t2 + up);
        facing = saturate(dot(n, sunlight.xyz) * 1.5 + 0.34);
    }
    float dome = saturate(1 - pow(saturate(h / top), lerp(2.2, 1.30, storm)));
    float profile = smoothstep(0, 0.10, h) * pow(dome, 0.55);
    profile = max(profile, storm * 0.32 * smoothstep(0.0, 0.12, h));
    if (profile <= 0) return sheet;
    float bite = cloudDetailBand(position, detailFootprint, cloudShape.y * 0.9, float3(0.61, 0.29, 0.53));
    profile *= 1 - lerp(0.34, 0.52, storm) * cloudShape.z * saturate(bite * 1.5) * smoothstep(0.12, 0.65, h);
    float verticalStretch = clamp(cloudShape.y / (localThickness * 0.55), 1, 24);
    float flare = lerp(1.0, 0.55, storm * smoothstep(0.55, 0.86, h));
    float3 shapedPosition = float3(streetPosition.x * flare, streetPosition.y, streetPosition.z * flare)
                          + normalize(position) * (height - localBase) * (verticalStretch - 1);
    float3 q = shapedPosition / period;
    float shape = cloudNoise.SampleLevel(cloudSampler, q, cloudLod(footprint, period)).g;
    float f1 = 1 - smoothstep(cloudShape.y * 0.012, cloudShape.y * 0.045, footprint);
    float f2 = 1 - smoothstep(cloudShape.y * 0.003, cloudShape.y * 0.010, footprint);
    float f3 = 1 - smoothstep(cloudShape.y * 0.0014, cloudShape.y * 0.0050, footprint);
    float g1 = 0, g2 = 0, g3 = 0;
    [branch] if (f1 > 0) {
        g1 = cloudNoise.SampleLevel(cloudSampler, streetPosition / (period * 0.5) + float3(0.13, 0.47, 0.61),
                                    cloudLod(footprint, period * 0.5)).g;
        [branch] if (f2 > 0) {
            g2 = cloudNoise.SampleLevel(cloudSampler, streetPosition / (period * 0.25) + float3(0.71, 0.23, 0.37),
                                        cloudLod(footprint, period * 0.25)).g;
            [branch] if (f3 > 0)
                g3 = cloudNoise.SampleLevel(cloudSampler, streetPosition / (period * 0.125) + float3(0.29, 0.83, 0.11),
                                            cloudLod(footprint, period * 0.125)).g;
        }
    }
    float w1 = 0.46 * f1, w2 = 0.26 * f2, w3 = 0.13 * f3;
    shape = (shape + g1 * w1 + g2 * w2 + g3 * w3) / (1 + w1 + w2 + w3);
    float detail = 1 - smoothstep(8000, 60000, footprint);
    shape = lerp(0.5, shape, detail);
    float edgeGain = lerp(7.5, 10.5, weather.y);
    float amount = saturate((shape - 0.57 + weather.x * 0.22) * edgeGain);
    amount *= lerp(0.12, 1.0, cluster);
    amount *= lerp(0.15, 1.0, cell);

    [branch] if (storm > 0.02) {
        float cellPeriod = cloudShape.y * 2.1;
        float cellNoise = cloudNoise.SampleLevel(cloudSampler, streetPosition / cellPeriod + float3(0.91, 0.43, 0.27),
                                                 cloudLod(footprint, cellPeriod)).r;
        amount *= lerp(1.0, saturate((cellNoise - 0.42) * 3.2), storm);
    }
    float bandRange = 1 - smoothstep(cloudShape.y * 0.021, cloudShape.y * 0.058, detailFootprint);
    [branch] if (cloudShape.z > 0 && amount > 0 && amount < 1 && bandRange > 0) {
        float edge = cloudDetailBand(position, detailFootprint, cloudShape.y * 0.5, float3(0.37, 0.11, 0.67));
        float curl = cloudDetailBand(position.zxy, detailFootprint, cloudShape.y * 0.25, float3(0.19, 0.71, 0.43));
        float wisps = cloudDetailBand(position.yzx, detailFootprint, cloudShape.y * 0.11, float3(0.83, 0.37, 0.17));
        float frill = cloudDetailBand(position, detailFootprint, cloudShape.y * 0.055, float3(0.71, 0.59, 0.23));
        amount = saturate(amount + amount * (1 - amount) * cloudShape.z * bandRange *
                          (0.90 * edge + 0.80 * curl + 0.60 * wisps + 0.34 * frill));
    }
    [branch] if (cloudShape.z > 0 && amount > 0 && amount < 1) {
        float macro = cloudDetailBand(position, detailFootprint, cloudShape.y * 5.5, float3(0.47, 0.83, 0.31));
        amount = saturate(amount + amount * (1 - amount) * cloudShape.z * 1.1 * macro);
    }
    float nearField = 1 - smoothstep(2200, 11000, detailFootprint);
    float lobe = 0, puff = 0;
    [branch] if (cloudShape.z > 0 && nearField > 0 && amount > 0) {
        lobe = cloudDetailBand(position, detailFootprint, cloudShape.y * 0.090, float3(0.57, 0.31, 0.13));
        puff = cloudDetailBand(position.yzx, detailFootprint, cloudShape.y * 0.034, float3(0.37, 0.79, 0.61));
        amount = saturate(amount + amount * (1 - amount) * cloudShape.z * nearField * 2.9 * lobe);
    }
    float corePeriod = 6200.0;
    float coreGain = 1;
    [branch] if (corePeriod * 0.32 > footprint) {
        float3 corePos = streetPosition + up * ((height - localBase) * 0.80);
        float coreN = cloudNoise.SampleLevel(cloudSampler, corePos / corePeriod + float3(0.31, 0.87, 0.23),
                                             cloudLod(footprint, corePeriod)).g;
        coreGain = saturate((coreN - 0.40) * 2.4);
        localHeight = saturate(localHeight + (coreN - 0.5) * 0.35);
    }
    float body = saturate(amount * profile * coreGain);
    float density = amount * profile * coreGain * lerp(0.75, 1.35, weather.y);
    [branch] if (density > 0.001 && cloudShape.z > 0) {
        float3 billowPosition = streetPosition + normalize(position) * ((height - localBase) * 2.4);
        float billow = cloudDetailBand(billowPosition, detailFootprint,
                                       cloudShape.y * 1.25, float3(0.17, 0.63, 0.31));
        float tendril = cloudDetailBand(billowPosition.zxy, detailFootprint,
                                        cloudShape.y * 0.42, float3(0.43, 0.21, 0.87));
        density *= saturate(1 + cloudShape.z * (11.0 * billow + 5.0 * tendril) * (1.0 + 0.6 * storm));
        [branch] if (storm > 0.05) {
            float breakup = cloudDetailBand(position, detailFootprint, cloudShape.y * 0.26,
                                            float3(0.11, 0.53, 0.79));
            density *= saturate(1 + cloudShape.z * 9.0 * storm * breakup);
        }
        localHeight = saturate(localHeight + billow * 1.6);
        [branch] if (nearField > 0) {
            float nub = cloudDetailBand(position, detailFootprint, cloudShape.y * 0.021,
                                        float3(0.83, 0.17, 0.47));
            float lobeSun = cloudDetailBand(position + sunlight.xyz * (cloudShape.y * 0.030), detailFootprint,
                                            cloudShape.y * 0.090, float3(0.57, 0.31, 0.13));
            density *= saturate(1 + cloudShape.z * nearField * (4.2 * puff + 2.8 * nub));
            localHeight = saturate(localHeight + cloudShape.z * nearField *
                                   (1.25 * lobe - 0.95 * lobeSun + 0.50 * puff + 0.22 * billow));
        }
    }
    return density + sheet * (1 - 0.58 * body);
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
            float ignoredHeight = 0, ignoredFacing = 1;
            optical += cloudSample(position + sunlight.xyz * t, h, filter, filter, ignoredHeight, ignoredFacing) * step * extinction;
            if (optical >= 8) break;
        }
    }
    return float3(exp(-optical), exp(-optical * 0.5), exp(-optical * 0.25));
}
