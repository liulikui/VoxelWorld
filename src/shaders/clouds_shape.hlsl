// Shape construction for the cloud module.
// Split out because MSVC caps one string literal at 16,380 bytes: the veil,
// nesting and detail work pushed clouds.hlsl past the limit.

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

float cloudSample(float3 position, float height, float footprint, float detailFootprint, out float localHeight) {
    float bottom = cloudLayer.x - atmosphere.x, thickness = cloudLayer.y - cloudLayer.x;
    // The shell radii stay global so ray/sphere intersection is unchanged, but
    // each column only fills part of that shell: the slab's base and thickness
    // are redefined per direction. Samples outside the local slab return zero,
    // so towers genuinely differ in height instead of all topping out at
    // cloudLayer.y.
    float globalH = (height - bottom) / thickness;
    // Height inside the slab, handed back so the march can shade against this
    // column's own base and top instead of the global shell's: a tower whose cap
    // sits at 60% of the shell still keeps its bright top and dark underside.
    localHeight = globalH;
    if (globalH <= 0 || globalH >= 1) return 0;
    position += cloudRotationOffset(position, cloudWind.xy);
    float3 streetPosition = cloudStreetDomain(position);
    float3 weather = cloudWeather(streetPosition, footprint);
    // Cluster grouping: cumulus are discrete cells with clear sky between them,
    // not one continuous deck cut by a threshold. A coarse cellular field gates
    // the coverage column by column -- inside a cluster the column behaves
    // exactly as before, in the gap between clusters it clears out, so the deck
    // breaks into groups of towers with sky showing between them instead of one
    // field with holes poked in it. The gate is mean-biased (it removes more
    // coverage than it keeps), so `--cloud-coverage` is recalibrated against it
    // rather than left to drift; orbit_cloud_pixels is the check, not the
    // threshold constant.
    float clusterPeriod = cloudShape.y * 1.1;
    float clusterField = cloudNoise.SampleLevel(cloudSampler,
                                                streetPosition / clusterPeriod + float3(0.37, 0.13, 0.71),
                                                cloudLod(footprint, clusterPeriod)).r;
    float cluster = smoothstep(0.40, 0.58, clusterField);
    if (weather.x <= 0.001) return 0;
    // Deeper columns. A shallow regime used to fill only 24% of the shell, so a
    // cell was a thin pancake: from the ground the deck read as a film rather
    // than a body of cloud. The floor is 0.40 and the shell itself is thicker
    // (see the settings), which is what makes the underside look deep as well.
    float localThickness = thickness * lerp(0.40, 1.0, weather.y);
    float localBase = bottom + thickness * 0.10 * (1 - weather.y);
    // Second deck: a thin, diffuse sheet filling the lower third of the shell.
    // Towers alone read as isolated puffs floating over bare ground; a veil
    // beneath them both ties the field together at grazing angles and gives the
    // lit tops something dark to sit against.
    float sheet = 0;
    [branch] if (globalH > 0.04 && globalH < 0.38) {
        float sheetPeriod = cloudShape.y * 1.9;
        // Thinner and lower than before: the veil only owns the bottom fifth of
        // the column, so towers keep their height instead of standing in fog.
        float sheetBand = smoothstep(0.04, 0.10, globalH) * (1 - smoothstep(0.18, 0.36, globalH));
        float sn = cloudNoise.SampleLevel(cloudSampler, streetPosition / sheetPeriod + float3(0.23, 0.51, 0.67),
                                          cloudLod(footprint, sheetPeriod)).g;
        // Patch mask: the old veil was a single smooth field over the whole sky,
        // which is why the under-deck view read as a continuous smeared plain.
        // Whether a patch of veil exists at all is now decided by its own coarse
        // channel, so the deck opens into rags with gaps between them.
        float patchPeriod = cloudShape.y * 2.4;
        float patch = cloudNoise.SampleLevel(cloudSampler, streetPosition / patchPeriod + float3(0.61, 0.17, 0.29),
                                             cloudLod(footprint, patchPeriod)).r;
        float open = smoothstep(0.20, 0.66, patch + weather.x * 0.18);
        sheet = saturate((sn - 0.627 + weather.x * 0.34) * 4.86) * sheetBand * 0.42 * open;
        // Multi-scale structure: a coarse lobe band plus a mid band at the
        // tower-edge scale, so the rags have their own lumps and torn borders
        // rather than one 85 km sine smeared across the frame.
        [branch] if (sheet > 0.002 && cloudShape.z > 0) {
            float lobe = cloudDetailBand(streetPosition, detailFootprint, cloudShape.y * 0.75, float3(0.53, 0.41, 0.79));
            float layer = cloudDetailBand(streetPosition.yzx, detailFootprint, cloudShape.y * 0.22, float3(0.29, 0.67, 0.47));
            sheet = saturate(sheet * (1 + cloudShape.z * (0.85 * lobe + 0.55 * layer)));
        }
    }
    float h = (height - localBase) / localThickness;
    if (h <= 0 || h >= 1) return sheet;
    localHeight = h;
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
    // Bite: a mid-scale band carves the shoulders and tops so a tower breaks
    // into cauliflower lobes. Detail applied only to the density boundary
    // (below) left the silhouette itself a smooth dome with crisp edges painted
    // on it, which still read as a cut-out; carving the profile is what gives
    // the outline its lumps.
    float bite = cloudDetailBand(position, detailFootprint, cloudShape.y * 0.9, float3(0.61, 0.29, 0.53));
    profile *= 1 - 0.34 * cloudShape.z * saturate(bite * 1.5) * smoothstep(0.12, 0.65, h);
    float verticalStretch = clamp(cloudShape.y / (thickness * 0.6), 1, 24);
    float3 shapedPosition = streetPosition + normalize(position) * (height - localBase) * (verticalStretch - 1);
    float3 q = shapedPosition / period;
    float shape = cloudNoise.SampleLevel(cloudSampler, q, cloudLod(footprint, period)).g;
    // Generational tower family. Scale, not noise frequency, is what kept the
    // under-deck view reading as one smooth mass: the march could resolve far
    // finer structure than the cells that existed, and each cell was bigger than
    // the whole visible field. Every generation halves the cell scale and loses
    // weight, so one 144 km cell becomes a cluster of ~72 km lobes holding ~36 km
    // turrets and an ~18 km fringe. A single sub generation stopped after
    // shattering the mound into three slabs; cumulus reads as a chain of scales.
    // Each generation fades on its own footprint window so orbit views, where
    // they are below the noise LOD, keep the calibrated coverage untouched.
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
    // Weights halve per generation and the sum is renormalised, so adding scales
    // does not move the mean of the field and lets the coverage calibration stay.
    float w1 = 0.46 * f1, w2 = 0.26 * f2, w3 = 0.13 * f3;
    shape = (shape + g1 * w1 + g2 * w2 + g3 * w3) / (1 + w1 + w2 + w3);
    // Remove unresolved billows rather than inventing thousands of tiny clouds
    // at orbital distances. The global weather mask remains unchanged.
    float detail = 1 - smoothstep(8000, 60000, footprint);
    shape = lerp(0.5, shape, detail);
    // Convective regimes get sharper edges and a higher extinction so towers
    // read as solid; shallow regimes stay diffuse and low-density.
    float edgeGain = lerp(7.5, 10.5, weather.y);
    float amount = saturate((shape - 0.60 + weather.x * 0.22) * edgeGain);
    // The gap between clusters clears the column outright.
    amount *= lerp(0.08, 1.0, cluster);
    // Each band already fades itself out at its own Nyquist limit, so the hard
    // gate that used to sit in front of them only ever suppressed the mid range:
    // past a couple of kilometres the boundary lost all structure and every cell
    // read as a smooth sheet. Let the bands through and keep the gate as a slow
    // range envelope instead.
    float bandRange = 1 - smoothstep(cloudShape.y * 0.021, cloudShape.y * 0.058, detailFootprint);
    [branch] if (cloudShape.z > 0 && amount > 0 && amount < 1 && bandRange > 0) {
        float edge = cloudDetailBand(position, detailFootprint, cloudShape.y * 0.5, float3(0.37, 0.11, 0.67));
        float curl = cloudDetailBand(position.zxy, detailFootprint, cloudShape.y * 0.25, float3(0.19, 0.71, 0.43));
        float wisps = cloudDetailBand(position.yzx, detailFootprint, cloudShape.y * 0.11, float3(0.83, 0.37, 0.17));
        float frill = cloudDetailBand(position, detailFootprint, cloudShape.y * 0.055, float3(0.71, 0.59, 0.23));
        // The zero-mean bands affect the partially occupied boundary. The
        // amount*(1-amount) envelope preserves clear air and opaque cores.
        // Band periods are keyed to what the march can actually resolve: the
        // old 0.13/0.055 scales put their features (365 m, 150 m) below the near
        // step size, so they never contributed anything.
        amount = saturate(amount + amount * (1 - amount) * cloudShape.z * bandRange *
                          (0.90 * edge + 0.80 * curl + 0.60 * wisps + 0.34 * frill));
    }
    // Macro band: the coarsest Worley scale, applied outside the near-detail
    // gate. It keeps horizon-scale decks clumping into masses instead of
    // fading into one smooth sheet once the fine bands are out of range.
    [branch] if (cloudShape.z > 0 && amount > 0 && amount < 1) {
        float macro = cloudDetailBand(position, detailFootprint, cloudShape.y * 5.5, float3(0.47, 0.83, 0.31));
        amount = saturate(amount + amount * (1 - amount) * cloudShape.z * 1.1 * macro);
    }
    // The veil is a floor, not a fog that swallows the towers: where a tower
    // body occupies the same column the veil is pulled back, so a cell reads as
    // solid cloud standing out of a low haze instead of a lit dome behind gauze.
    float body = saturate(amount * profile);
    float density = amount * profile * lerp(0.75, 1.35, weather.y);
    // Billows: the one thing the density was missing. Everything above varies
    // smoothly along the vertical axis -- the dome is an analytic curve, the
    // outline bands only bite a boundary that is already clipped, and once
    // `amount` saturates at 1 the body is homogeneous. So a camera flying in or
    // out of a layer only ever sees its density ramp up and down, and the
    // interior reads as one wall of fog with a vertical gradient on it. A
    // zero-mean 3D field sampled with its vertical axis stretched 2.4x carves
    // lumps about a kilometre tall through the body, so crossing the layer
    // passes through clumps and gaps instead of a gradient. Zero mean is what
    // keeps this harmless: the column average, and with it the coverage
    // calibration, does not move, and the band fades on its own footprint so
    // orbit views (which never see an interior) stay as they were.
    //   The second band is the tendril scale, two generations down; it is only
    // alive within a couple of kilometres of the camera, which is exactly the
    // moment the layer is being entered or left.
    [branch] if (density > 0.001 && cloudShape.z > 0) {
        float3 billowPosition = streetPosition + normalize(position) * ((height - localBase) * 2.4);
        float billow = cloudDetailBand(billowPosition, detailFootprint,
                                       cloudShape.y * 1.25, float3(0.17, 0.63, 0.31));
        float tendril = cloudDetailBand(billowPosition.zxy, detailFootprint,
                                        cloudShape.y * 0.42, float3(0.43, 0.21, 0.87));
        density *= saturate(1 + cloudShape.z * (11.0 * billow + 5.0 * tendril));
        // Let the shading see the billows too. localHeight is otherwise purely
        // analytic, so an interior rendered against a wall of fog still gets one
        // smooth vertical ramp no matter how much the density is carved: lit
        // lobes and shaded pockets have to appear in the light, not only in the
        // transmittance. Bumping the returned height by the same field puts the
        // lumps into the shade and ambient terms together.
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
    // Three octaves of progressively weaker extinction stand in for light that
    // has scattered several times inside the cloud. A single exp() left thick
    // cores with only the ambient term, which read as grey cotton instead of
    // the luminous interiors the reference captures show.
    return float3(exp(-optical), exp(-optical * 0.5), exp(-optical * 0.25));
}









