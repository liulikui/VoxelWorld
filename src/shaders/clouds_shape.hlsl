// Shape construction for the cloud module.
// MSVC caps one string literal at 16,380 bytes, so the commentary that used to
// live here was moved to CLOUD-UPGRADE.md; keep this file lean.

float cloudDetailBand(float3 position, float footprint, float period, float3 phase) {
    // Window is deliberately wider than Nyquist: under-sampled edges beat none.
    float feature = period / 16;
    float visible = 1 - smoothstep(feature * 0.55, feature * 1.6, footprint);
    [branch] if (visible <= 0) return 0;
    float value = cloudNoise.SampleLevel(cloudSampler, position / period + phase, cloudLod(footprint, period)).b;
    float mean = cloudNoise.SampleLevel(cloudSampler, 0.5, 6).b;
    return (value - mean) * visible * visible;
}

float cloudSample(float3 position, float height, float footprint, float detailFootprint, out float localHeight) {
    // Shell radii stay global so ray/sphere intersection is unchanged; each
    // column only fills part of that shell, so towers differ in height.
    float bottom = cloudLayer.x - atmosphere.x, thickness = cloudLayer.y - cloudLayer.x;
    float globalH = (height - bottom) / thickness;
    // Height inside the slab, handed back so the march shades against this
    // column's own base and top instead of the global shell's.
    localHeight = globalH;
    if (globalH <= 0 || globalH >= 1) return 0;
    position += cloudRotationOffset(position, cloudWind.xy);
    float3 streetPosition = cloudStreetDomain(position);
    float3 weather = cloudWeather(streetPosition, footprint);
    // Cluster grouping: cumulus are discrete cells with clear sky between them.
    // The gate is mean-biased, so --cloud-coverage is recalibrated against it;
    // orbit_cloud_pixels is the check, not the threshold constant.
    float clusterPeriod = cloudShape.y * 1.1;
    float clusterField = cloudNoise.SampleLevel(cloudSampler,
                                                streetPosition / clusterPeriod + float3(0.37, 0.13, 0.71),
                                                cloudLod(footprint, clusterPeriod)).r;
    // Erosion of the cluster edge: a bare smoothstep contour reads as a cut-out,
    // so a ~1 km band perturbs the gate's input and tears the boundary into
    // tongues. Zero mean, so the coverage the gate removes is unchanged, and it
    // fades itself out from orbit.
    float clusterErosion = cloudDetailBand(streetPosition, detailFootprint, clusterPeriod * 0.30,
                                           float3(0.83, 0.19, 0.47));
    float cluster = smoothstep(0.38, 0.60, clusterField + clusterErosion * 0.9);
    if (weather.x <= 0.001) return 0;
    // Deep convection. Every column used to grow inside one 8 km shell, so the
    // tallest cell was the shell lid and the field was purely stratiform. The
    // shell is now 18 km tall (6-24 km) and a coarse, high-thresholded field
    // marks the few columns allowed to use all of it: the deck keeps its area
    // coverage, but a handful of storms lift through the whole atmosphere.
    float stormPeriod = cloudShape.y * 1.6;
    float stormField = cloudNoise.SampleLevel(cloudSampler, streetPosition / stormPeriod + float3(0.29, 0.75, 0.11),
                                              cloudLod(footprint, stormPeriod)).g;
    float storm = smoothstep(0.60, 0.80, stormField) * smoothstep(0.15, 0.60, cluster);
    // Fair-weather cells keep the absolute depth they had before the shell grew.
    float fairDepth = min(thickness, 8000.0) * lerp(0.40, 1.0, weather.y);
    float localThickness = lerp(fairDepth, thickness * 0.90, storm);
    float localBase = bottom + thickness * 0.10 * (1 - weather.y);
    // Second deck: a ragged veil, anchored in absolute height (0.4-3.8 km above
    // the base) so a taller shell does not float it into the mid troposphere.
    float sheet = 0;
    [branch] if (globalH > 0.005) {
        float sheetPeriod = cloudShape.y * 1.9;
        float gk = (height - bottom) * 0.001;
        float sheetBand = smoothstep(0.3, 1.1, gk) * (1 - smoothstep(2.2, 3.8, gk));
        float sn = cloudNoise.SampleLevel(cloudSampler, streetPosition / sheetPeriod + float3(0.23, 0.51, 0.67),
                                          cloudLod(footprint, sheetPeriod)).g;
        // Own coarse channel decides whether a patch exists, so the deck opens
        // into rags with gaps instead of a continuous smeared plain.
        float patchPeriod = cloudShape.y * 2.4;
        float patch = cloudNoise.SampleLevel(cloudSampler, streetPosition / patchPeriod + float3(0.61, 0.17, 0.29),
                                             cloudLod(footprint, patchPeriod)).r;
        float open = smoothstep(0.20, 0.66, patch + weather.x * 0.18);
        sheet = saturate((sn - 0.627 + weather.x * 0.34) * 4.86) * sheetBand * 0.42 * open;
        [branch] if (sheet > 0.002 && cloudShape.z > 0) {
            float lobe = cloudDetailBand(streetPosition, detailFootprint, cloudShape.y * 0.75, float3(0.53, 0.41, 0.79));
            float layer = cloudDetailBand(streetPosition.yzx, detailFootprint, cloudShape.y * 0.22, float3(0.29, 0.67, 0.47));
            sheet = saturate(sheet * (1 + cloudShape.z * (0.85 * lobe + 0.55 * layer)));
        }
    }
    float h = (height - localBase) / localThickness;
    if (h <= 0 || h >= 1) return sheet;
    localHeight = h;
    // Storms are cell-sized (~65 km here, i.e. a few real towers wide), not one
    // 144 km mass: sampling the body at a finer period is what stops a storm
    // from becoming a single giant blob that fills the frame.
    float period = cloudShape.y * 3.2;
    // Convection height: a mid-scale field decides how tall this column grows.
    float tower = cloudNoise.SampleLevel(cloudSampler, streetPosition / period, cloudLod(footprint, period)).r;
    float top = saturate(lerp(0.45, 1.0, tower));
    top = lerp(top, 1.0, storm);
    // Dome, not cone: rounded shoulders and a finite flat cap. A storm is more
    // columnar, so its outline stays near full width much further up before the
    // cap rolls over.
    float dome = saturate(1 - pow(saturate(h / top), lerp(2.6, 1.35, storm)));
    float profile = smoothstep(0, 0.10, h) * pow(dome, 0.55);
    // A storm is a shaft of condensate, not a dome that tapers to a hair: the
    // analytic taper left a nearly empty fringe at the cap, and a fringe a
    // fractional sample thick is exactly what sparkles when the march takes
    // long steps up there. A density floor keeps the top solid and ends it on
    // a crisp cap instead of a spray of single-pixel flecks.
    profile = max(profile, storm * 0.45 * smoothstep(0.0, 0.12, h));
    if (profile <= 0) return sheet;
    // Bite: carving the profile (not just the density boundary) is what gives
    // the silhouette its cauliflower lumps.
    float bite = cloudDetailBand(position, detailFootprint, cloudShape.y * 0.9, float3(0.61, 0.29, 0.53));
    profile *= 1 - lerp(0.34, 0.52, storm) * cloudShape.z * saturate(bite * 1.5) * smoothstep(0.12, 0.65, h);
    // Vertical stretch is relative to the column's own depth: keying it to the
    // shell turned every fair-weather cell into a smooth taper once the shell
    // grew, and stacked the noise into concentric rings around a tall storm.
    float verticalStretch = clamp(cloudShape.y / (localThickness * 0.55), 1, 24);
    // Anvil flare: near a storm's cap the body is sampled at a coarser horizontal
    // scale, so the same cell widens into a spreading plate instead of stopping
    // at its column width. Done in the sampling coordinates, not as a separate
    // density term -- a detached anvil hung in mid-air wherever the column below
    // it happened to be thin.
    float flare = lerp(1.0, 0.55, storm * smoothstep(0.55, 0.86, h));
    float3 shapedPosition = float3(streetPosition.x * flare, streetPosition.y, streetPosition.z * flare)
                          + normalize(position) * (height - localBase) * (verticalStretch - 1);
    float3 q = shapedPosition / period;
    float shape = cloudNoise.SampleLevel(cloudSampler, q, cloudLod(footprint, period)).g;
    // Generational tower family: every generation halves the cell scale and
    // loses weight; each fades on its own footprint window so orbit views keep
    // the calibrated coverage untouched. Weights are renormalised so adding
    // scales does not move the mean of the field.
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
    // Drop unresolved billows instead of inventing tiny clouds from orbit.
    float detail = 1 - smoothstep(8000, 60000, footprint);
    shape = lerp(0.5, shape, detail);
    // Convective regimes get sharper edges; shallow ones stay diffuse.
    float edgeGain = lerp(7.5, 10.5, weather.y);
    float amount = saturate((shape - 0.60 + weather.x * 0.22) * edgeGain);
    amount *= lerp(0.08, 1.0, cluster);
    // Narrow the storm footprint with its own cell field instead of rescaling
    // the shape's sampling coordinates by the mask: a lerped period slid the
    // domain as the mask faded in, leaving a thin seam where the two grids met.
    [branch] if (storm > 0.02) {
        float cellPeriod = cloudShape.y * 1.35;
        float cellNoise = cloudNoise.SampleLevel(cloudSampler, streetPosition / cellPeriod + float3(0.91, 0.43, 0.27),
                                                 cloudLod(footprint, cellPeriod)).r;
        amount *= lerp(1.0, saturate((cellNoise - 0.42) * 3.2), storm);
    }
    // Bands fade out on their own Nyquist limit, so no hard gate; keep a slow
    // range envelope instead. amount*(1-amount) preserves clear air and cores.
    float bandRange = 1 - smoothstep(cloudShape.y * 0.021, cloudShape.y * 0.058, detailFootprint);
    [branch] if (cloudShape.z > 0 && amount > 0 && amount < 1 && bandRange > 0) {
        float edge = cloudDetailBand(position, detailFootprint, cloudShape.y * 0.5, float3(0.37, 0.11, 0.67));
        float curl = cloudDetailBand(position.zxy, detailFootprint, cloudShape.y * 0.25, float3(0.19, 0.71, 0.43));
        float wisps = cloudDetailBand(position.yzx, detailFootprint, cloudShape.y * 0.11, float3(0.83, 0.37, 0.17));
        float frill = cloudDetailBand(position, detailFootprint, cloudShape.y * 0.055, float3(0.71, 0.59, 0.23));
        amount = saturate(amount + amount * (1 - amount) * cloudShape.z * bandRange *
                          (0.90 * edge + 0.80 * curl + 0.60 * wisps + 0.34 * frill));
    }
    // Macro band keeps horizon-scale decks clumping into masses.
    [branch] if (cloudShape.z > 0 && amount > 0 && amount < 1) {
        float macro = cloudDetailBand(position, detailFootprint, cloudShape.y * 5.5, float3(0.47, 0.83, 0.31));
        amount = saturate(amount + amount * (1 - amount) * cloudShape.z * 1.1 * macro);
    }
    // The veil is a floor, not a fog that swallows the towers.
    float body = saturate(amount * profile);
    float density = amount * profile * lerp(0.75, 1.35, weather.y);
    // Billows: a zero-mean 3D field with its vertical axis stretched 2.4x carves
    // lumps about a kilometre tall through the body, so crossing the layer passes
    // through clumps and gaps instead of a gradient. Zero mean keeps the column
    // average (and the coverage calibration) intact. The tendril band is only
    // alive within a couple of kilometres of the camera -- entering/leaving.
    [branch] if (density > 0.001 && cloudShape.z > 0) {
        float3 billowPosition = streetPosition + normalize(position) * ((height - localBase) * 2.4);
        float billow = cloudDetailBand(billowPosition, detailFootprint,
                                       cloudShape.y * 1.25, float3(0.17, 0.63, 0.31));
        float tendril = cloudDetailBand(billowPosition.zxy, detailFootprint,
                                        cloudShape.y * 0.42, float3(0.43, 0.21, 0.87));
        density *= saturate(1 + cloudShape.z * (11.0 * billow + 5.0 * tendril) * (1.0 + 0.6 * storm));
        // A storm body is 18 km deep; without its own mid-scale breakup the tall
        // dome shades into concentric rings instead of cauliflower lobes.
        [branch] if (storm > 0.05) {
            float breakup = cloudDetailBand(position, detailFootprint, cloudShape.y * 0.26,
                                            float3(0.11, 0.53, 0.79));
            density *= saturate(1 + cloudShape.z * 5.5 * storm * breakup);
        }
        // Feed the billows into the shading too: lit lobes and shaded pockets
        // have to appear in the light, not only in the transmittance.
        localHeight = saturate(localHeight + billow * 1.6);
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
            float ignoredHeight = 0;
            optical += cloudSample(position + sunlight.xyz * t, h, filter, filter, ignoredHeight) * step * extinction;
            if (optical >= 8) break;
        }
    }
    // Three octaves of weaker extinction stand in for multiple scattering.
    return float3(exp(-optical), exp(-optical * 0.5), exp(-optical * 0.25));
}
