Texture2D<float4> gAlbedo : register(t0);

float3 perturbEcologyNormal(float3 N, float3 pos, float2 uv, float2 mapXY, float strength) {
    if (strength <= 0.001) return N;
    const float3 dp1 = ddx(pos), dp2 = ddy(pos);
    const float2 duv1 = ddx(uv), duv2 = ddy(uv);
    const float3 dp2perp = cross(dp2, N), dp1perp = cross(N, dp1);
    const float3 T = dp2perp * duv1.x + dp1perp * duv2.x;
    const float3 B = dp2perp * duv1.y + dp1perp * duv2.y;
    const float maxLen = max(dot(T, T), dot(B, B));
    if (maxLen < 1e-10) return N;
    const float invmax = rsqrt(maxLen);
    const float2 xy = (mapXY * 2.0 - 1.0) * strength;
    const float z = sqrt(saturate(1.0 - dot(xy, xy)));
    return normalize(T * (invmax * xy.x) + B * (invmax * xy.y) + N * z);
}

float ecologyContactOcclusion(float3 relative,float3 radial,float depth) {
    const float3 origin=relative+radial*.021;
    const float3 slopes=float3(dot(sunlight.xyz,cameraRight.xyz)*projection.x,
                                dot(sunlight.xyz,cameraUp.xyz)*projection.y, dot(sunlight.xyz,cameraForward.xyz));
    const float3 start=float3(dot(origin,cameraRight.xyz)*projection.x,
                              dot(origin,cameraUp.xyz)*projection.y, depth+.021*dot(radial,cameraForward.xyz));
    const float offsets[5]={.062,.131,.221,.354,.521};
    const float weights[5]={.30,.25,.20,.15,.10};
    float shade=0;
    [unroll] for (uint i=0;i<5;++i) {
        const float3 p=start+slopes*offsets[i];
        const float2 uv=(p.xy/max(projection.z,p.z)+temporalJitter.xy)*float2(.5,-.5)+.5;
        if (p.z<=projection.z || any(uv<=0) || any(uv>=1)) continue;
        const int2 pixel=int2(uv*renderParams.xy);
        const float sampledDepth=gDepth.Load(int3(pixel,0));
        const float gap=p.z-projection.z/max(1e-9,sampledDepth);
        const float thickness=.047+.064*offsets[i];
        if (gap>.009 && gap<thickness && abs(gMotion.Load(int3(pixel,0)).w-257)<.5) {
            const float2 border=min(uv,1-uv);
            const float edge=smoothstep(.002,.024,min(border.x,border.y));
            const float hit=smoothstep(.009,.025,gap)*(1-smoothstep(thickness*.58,thickness,gap));
            shade+=edge*hit*weights[i];
        }
    }
    return shade;
}

float ecologyGroundVisibility(float3 relative,float depth,float distance,float coverage) {
    if (shadowSettings.x<.5 || ecologyParams.z<.5) return 1;
    const float3 radial=normalize(planetEyeHi.xyz+(planetEyeLo.xyz+relative));
    const float sunHeight=dot(radial,sunlight.xyz);
    const float day=smoothstep(.023,.17,sunHeight);
    // The far response follows mean canopy density. Individual contacts fill
    // in only over the first few blade lengths and never replace this term.
    const float shadow=1-coverage*day*(.057+.031*(1-saturate(sunHeight)));
    const float footprint=distance/max(1,.5*renderParams.y*projection.y);
    const float detailWeight=(1-smoothstep(6,28,distance))*(1-smoothstep(.024,.099,footprint))*day;
    if (ecologyWind.w<.5 || detailWeight<=.001) return shadow;
    return shadow-.19*detailWeight*ecologyContactOcclusion(relative,radial,depth)*lerp(1,.74,saturate(coverage));
}
