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
