Texture2D<float4> gAlbedo : register(t0);

float ecologyContactVisibility(float3 relative, float depth, float distance) {
    if (ecologyWind.w<.5 || shadowSettings.x<.5 || distance>=28) return 1;
    const float3 radial=normalize(planetEyeHi.xyz+(planetEyeLo.xyz+relative));
    if (dot(radial,sunlight.xyz)<.12) return 1;
    const float3 origin=relative+radial*.026;
    const float3 slopes=float3(dot(sunlight.xyz,cameraRight.xyz)*projection.x,
                                dot(sunlight.xyz,cameraUp.xyz)*projection.y, dot(sunlight.xyz,cameraForward.xyz));
    const float3 start=float3(dot(origin,cameraRight.xyz)*projection.x,
                              dot(origin,cameraUp.xyz)*projection.y, depth+.026*dot(radial,cameraForward.xyz));
    const float4 offsets=float4(.09,.21,.39,.68);
    float shade=0;
    [unroll] for (uint i=0;i<4;++i) {
        const float3 p=start+slopes*offsets[i];
        const float2 uv=(p.xy/max(projection.z,p.z)+temporalJitter.xy)*float2(.5,-.5)+.5;
        if (p.z<=projection.z || any(uv<=0) || any(uv>=1)) continue;
        const int2 pixel=int2(uv*renderParams.xy);
        const float sampledDepth=gDepth.Load(int3(pixel,0));
        const float gap=p.z-projection.z/max(1e-9,sampledDepth);
        const float thickness=.10+.14*offsets[i];
        if (gap>.012 && gap<thickness && abs(gAlbedo.Load(int3(pixel,0)).a*255-252)<.5) {
            const float hit=smoothstep(.012,.036,gap)*(1-smoothstep(thickness*.55,thickness,gap));
            shade=max(shade,hit*(1-offsets[i]*.63));
        }
    }
    return 1-.46*shade*(1-smoothstep(12,28,distance));
}
