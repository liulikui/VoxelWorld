struct CloudRay {
    float3 ray;
    float opaqueDistance;
    float4 intervals;
    float referenceDistance;
    float2 stormSpan,backStormSpan;
    uint storm,backStorm;
};
CloudRay makeCloudRay(float2 uv) {
    CloudRay camera;
    camera.intervals=0; camera.referenceDistance=0; camera.stormSpan=0; camera.storm=0;
    camera.backStormSpan=0; camera.backStorm=0;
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
    [unroll] for (uint i=0;i<3;++i) {
        [branch] if (stormState[i].x>0) {
            const float2 span=stormRaySpan(stormFrame(i),ray,limit);
            if (span.y<=span.x) continue;
            if (camera.stormSpan.y<=camera.stormSpan.x || span.x<camera.stormSpan.x) {
                camera.backStormSpan=camera.stormSpan;
                camera.backStorm=camera.storm;
                camera.stormSpan=span;
                camera.storm=i;
            } else if (camera.backStormSpan.y<=camera.backStormSpan.x || span.x<camera.backStormSpan.x) {
                camera.backStormSpan=span;
                camera.backStorm=i;
            }
        }
    }
    return camera;
}
struct CloudOutput { float4 light : SV_Target0; float4 distances : SV_Target1; };
CloudOutput traceCloudDeck(CloudRay camera, int2 pixel) {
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
    // Use a stable screen-space phase when temporal reconstruction is off.
    const float spatialPhase=frac(52.9829189*frac(dot(float2(pixel),float2(.06711056,.00583715))));
    float transmittance = 1, weightedDistance = 0, weight = 0;
    float3 radiance = 0;
    float mu = dot(ray, sunlight.xyz);
    float phaseOrbit = 0.80 * cloudPhase(mu, 0.65) + 0.20 * cloudPhase(mu, -0.22);
    float phase0 = 0.78 * cloudPhase(mu, 0.80) + 0.22 * cloudPhase(mu, -0.26);
    float phase1 = cloudPhase(mu, 0.42);
    float phase2 = cloudPhase(mu, 0.12);
    float pixelAngle = 2 / max(1, cloudRender.w * projection.y);
    const float travel=length(eyeDeltaHi.xyz+eyeDeltaLo.xyz);
    [loop] for (int segment = 0; segment < 2; ++segment) {
        float start = intervals[segment * 2], end = intervals[segment * 2 + 1];
        if (end <= start || transmittance < 0.005) continue;
        int steps = int(cloudRender.y);
        float span = end - start;
        // Thick shells expose regularly spaced slices when a single sample
        // represents a long segment. Spend additional steps around the middle
        // distances, and use a filtered, two-point estimate in long cells.
        const float thickness=cloudLayer.y-cloudLayer.x;
        const float thickDeck=smoothstep(10500,22500,thickness)*
                              (1-smoothstep(55000,155000,start))*smoothstep(12500,34500,span);
        steps+=int(round(steps*.45*thickDeck));
        float curve = 1 - smoothstep(30000, 150000, start);
        const float localStrata=localCloudWeight(start)*saturate(span/5500);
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
        float3 ambientOrbitalBase = lerp(skyAmbient, skyLum * float3(0.85, 0.93, 1.06), 0.55) * 2.35;
        float3 ambientTop = lerp(skyAmbient, skyLum * float3(0.86, 0.93, 1.05), 0.55) * 1.38;
        float3 ambientBelly = lerp(skyAmbient, skyLum * float3(0.50, 0.60, 0.76), 0.72) * 0.15;
        float raySquared = dot(ray, ray);
        [loop] for (int i = 0; i < steps; ++i) {
            float a = float(i) / steps, b = float(i + 1) / steps;
            float s0=lerp(a,a*a,curve), s1=lerp(b,b*b,curve);
            s0=lerp(s0,s0*(.68+.32*a),localStrata);
            s1=lerp(s1,s1*(.68+.32*b),localStrata);
            float step = span * (s1 - s0);
            float middle = start + span * (0.5 * (s0 + s1));
            // Keep the near strata close to their midpoints so newly resolved
            // curls do not crawl with the frame jitter. Distant strata still
            // use the full offset to hide long-step integration bands.
            const float localWeight=localCloudWeight(middle);
            const float stable=1-cloudFastMotion(middle,travel);
            float offset=lerp(.5,sampleOffset,stable*lerp(.20,1,smoothstep(6000,75000,middle)));
            // Smooth cloud entry: restore jitter near camera so quadratic close steps never slice/band.
            const float nearEntry = 1.0 - smoothstep(140, 1400, middle);
            offset = lerp(offset, sampleOffset, nearEntry * 0.75 * stable);
            const float thickPhase=lerp(spatialPhase,sampleOffset,cloudTemporal.x);
            offset=lerp(offset,.5+(thickPhase-.5)*.58,thickDeck);
            float t = span * lerp(s0, s1, offset), distance = start + t;
            float localDelta = delta + t * (2 * radial + t * raySquared);
            float height = localDelta / (sqrt(max(0, atmosphere.x * atmosphere.x + localDelta)) + atmosphere.x);
            float3 position = anchor.hi + (anchor.lo + ray * t);
            float footprint = max(distance * pixelAngle, step * 0.5);
            float detailFootprint = max(footprint, step * 0.85);
            const float split=thickDeck*smoothstep(245,710,step);
            const int samples=split>.13?2:1;
            const float spread=smoothstep(.13,1,split);
            const float radialSlope=(radial+t*raySquared)/(atmosphere.x+height);
            const float filter=lerp(detailFootprint,max(distance*pixelAngle,step*.52),spread);
            float sampleDensity=0;
            [loop] for (int j=0;j<samples;++j) {
                const float shift=step*.288675*spread*(2*j-1);
                sampleDensity+=cloudSample(position+ray*shift,height+radialSlope*shift,footprint,filter,localWeight);
            }
            sampleDensity/=samples;
            result.distances.w+=samples;
            const float refinement=localWeight*(1-smoothstep(7000,8900,distance))*smoothstep(60,125,step)*
                                   smoothstep(.012,.052,sampleDensity)*(1-smoothstep(.39,.56,sampleDensity));
            [branch] if (samples==1 && refinement>.001) {
                // Split a partially filled near interval across its two halves.
                // Light is evaluated once, from the integrated density.
                const float shift=step*.24;
                const float fineFilter=max(distance*pixelAngle,detailFootprint*.57);
                const float fineSlope=dot(normalize(position),ray);
                const float left=cloudSample(position-ray*shift,height-fineSlope*shift,footprint,fineFilter,localWeight);
                const float right=cloudSample(position+ray*shift,height+fineSlope*shift,footprint,fineFilter,localWeight);
                sampleDensity=lerp(sampleDensity,.5*(left+right),refinement);
                result.distances.w+=2;
            }
            if (sampleDensity <= 0.0001) continue;
            // Gentle 16 m near-camera mist ramp prevents harsh near-plane clipping when flying into a billow.
            sampleDensity *= smoothstep(0.0, 16.0, distance);
            if (sampleDensity <= 0.0001) continue;
            float localExt = cloudLayer.w * lerp(1.0, 2.20, localWeight);
            float alpha = 1 - exp(-sampleDensity * localExt * step);
            float3 sun = cloudSun(position, height, footprint, localWeight);
            float h = saturate((height - (cloudLayer.x - atmosphere.x)) / (cloudLayer.y - cloudLayer.x));
            float sunElev = dot(normalize(position), sunlight.xyz);
            float day = smoothstep(-0.12, 0.08, sunElev);
            // Smoothly blend orbital satellite lighting -> dramatic RDR2 low-altitude cumulus lighting
            // across localWeight (220 km -> 35 km) so planet-to-ground descent has zero brightness seams.
            float orbitPowder = 1 - exp(-sampleDensity * 2.0);
            float orbitShade = exp(-(1 - h) * cloudLayer.w * (cloudLayer.y - cloudLayer.x) * 0.38);
            float3 orbitSun = sunTint * (sun.x * 0.72 + sun.y * 0.44 + sun.z * 0.22);
            float3 lightOrbital = (ambientOrbitalBase * (0.35 + 0.65 * h) +
                                   20.0 * phaseOrbit * orbitSun * (0.30 + 0.70 * orbitPowder)) * orbitShade;
            float rawPowder = 1.0 - 0.72 * exp(-sampleDensity * localExt * step * 2.6);
            float powder = lerp(rawPowder, 1.0, smoothstep(0.15, 0.85, mu));
            float sunScatter = sun.x * phase0 * (0.78 * powder) + sun.y * phase1 * 0.46 + sun.z * phase2 * 0.20;
            float3 warmSun = sunTint * lerp(float3(1.06, 0.91, 0.74), float3(1.02, 0.99, 0.93), smoothstep(0.06, 0.42, sunElev));
            float ambOcc = exp(-sampleDensity * 1.25);
            float3 ambLocal = lerp(ambientBelly, ambientTop, smoothstep(0.06, 0.84, h)) * (0.42 + 0.58 * ambOcc);
            float localShade = lerp(0.26, 1.0, smoothstep(0.0, 0.74, h));
            float3 lightLocal = ambLocal + 28.0 * warmSun * sunScatter * (0.42 + 0.58 * localShade);
            float3 light = lerp(lightOrbital, lightLocal, localWeight) * day + 0.002;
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
        // Attenuate foreground air inscatter in front of dark brooding low-altitude cloud bellies
        // (which shadow the air column beneath them) while preserving full atmospheric haze in orbit.
        const float opacity = 1 - transmittance;
        const float cloudLum = dot(radiance / max(1e-4, opacity), float3(0.2126, 0.7152, 0.0722));
        const float nearBelly = localCloudWeight(meanDistance) * (1 - smoothstep(25000, 95000, meanDistance));
        const float airMod = lerp(1.0, lerp(0.42, 0.94, smoothstep(0.10, 0.75, cloudLum)), nearBelly);
        result.light = float4(radiance * airTransmittance + air * airMod * opacity, transmittance);
        result.distances.x = meanDistance;
    }
    return result;
}

CloudOutput traceCloud(CloudRay camera,int2 pixel) {
    CloudOutput result=traceCloudDeck(camera,pixel);
    // Integrate at most two local cells, then composite against the deck.
    // Retaining the second span avoids replacing a visible bank with clear
    // air when a foreground lobe slides past it.
    [loop] for (uint layer=0;layer<2;++layer) {
        const float2 span=layer==0?camera.backStormSpan:camera.stormSpan;
        if (span.y<=span.x) continue;
        const uint slot=layer==0?camera.backStorm:camera.storm;
        const StormLighting storm=traceStorm(camera.ray,span,slot,.5);
        result.distances.w+=storm.steps;
        if (storm.distance>0) {
            const bool inFront=result.light.a>=.99998 || storm.distance<result.distances.x;
            const float cloudWeight=(1-result.light.a)*(inFront?storm.light.a:1);
            const float stormWeight=(1-storm.light.a)*(inFront?1:result.light.a);
            result.distances.x=(result.distances.x*cloudWeight+storm.distance*stormWeight)/max(1e-5,cloudWeight+stormWeight);
            result.distances.z=1;
            result.light=float4(inFront?storm.light.rgb+storm.light.a*result.light.rgb:
                                        result.light.rgb+result.light.a*storm.light.rgb,result.light.a*storm.light.a);
        }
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
    if (!active && cloudTemporal.w<1.5) {
        // Fill the missing checker phase near visible cloud surfaces. Over
        // the transition band, a stable spatial mask spreads the extra rays.
        const float travel=length(eyeDeltaHi.xyz+eyeDeltaLo.xyz);
        const float extra=max(1-smoothstep(32000,56000,camera.intervals.x),cloudFastMotion(camera.intervals.x,travel));
        const uint index=uint(pixel.x)*1597334677u^uint(pixel.y)*3812015801u;
        const uint random=(index^(index>>16))*2246822519u;
        active=extra>=1 || float(random&65535u)/65535<extra;
    }
    if (cloudTemporal.x>.5 && cloudTemporal.y>.5 && !active && camera.intervals.y>camera.intervals.x &&
        camera.stormSpan.y<=camera.stormSpan.x) {
        CloudOutput skipped;
        skipped.light = float4(0, 0, 0, -1); // Never composed directly; temporal resolve fills this pixel.
        skipped.distances = float4(camera.referenceDistance, camera.opaqueDistance, -1, 0);
        return skipped;
    }
    return traceCloud(camera, pixel);
}
