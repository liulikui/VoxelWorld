Texture2D<float> fragmentCounts : register(t39);

float surfaceOverdrawPS(float4 position : SV_Position) : SV_Target {
    clipTerrainTransition(position.xy);
    return 1;
}

float ecologyOverdrawPS(EcoSurface input) : SV_Target {
    clipEcologyCoverage(input);
    return 1;
}

float3 debugHeat(float value) {
    const float t=saturate(value)*4;
    if (t<1) return lerp(float3(.03,.08,.31),float3(.05,.62,1),t);
    if (t<2) return lerp(float3(.05,.62,1),float3(.10,.90,.39),t-1);
    if (t<3) return lerp(float3(.10,.90,.39),float3(1,.84,.08),t-2);
    return lerp(float3(1,.84,.08),float3(1,.12,.02),t-3);
}

float3 debugId(uint id) {
    id=(id^(id>>16))*2246822519u;
    id=(id^(id>>13))*3266489917u;
    id^=id>>16;
    return .16+.84*float3(id&255u,(id>>8)&255u,(id>>16)&255u)/255;
}

float4 renderDebugPS(Sky input) : SV_Target {
    uint mode=uint(debugLighting.x);
    int2 pixel=int2(input.clip.xy);
    if (mode==9) {
        const float count=fragmentCounts.Load(int3(pixel,0));
        return float4(count>0?debugHeat(log2(count)/6):0,1);
    }
    if (mode==10) {
        const int2 p=min(int2(input.clip.xy*cloudRender.zw/renderParams.xy),int2(cloudRender.zw)-1);
        const float steps=cloudRender.x>.5?cloudDistances.Load(int3(p,0)).w:0;
        return float4(steps>0?debugHeat(log2(1+steps)/8):0,1);
    }
    if (mode==1) {
        const float2 tiled=input.clip.xy/renderParams.xy*2;
        const uint2 tile=uint2(tiled);
        pixel=int2(frac(tiled)*renderParams.xy);
        mode=2+tile.x+2*tile.y;
    }
    const int3 location=int3(pixel,0);
    const float depth=gDepth.Load(location);
    if (depth<=0) return float4(.015,.019,.029,1);
    if (mode==2) {
        const float3 color=max(0,resolvedMaterialColor.Load(location).rgb);
        return float4(toSrgb(color.r),toSrgb(color.g),toSrgb(color.b),1);
    }
    if (mode==3) return float4(.5+.5*resolvedMaterialNormal.Load(location).xyz,1);
    if (mode==4) return float4(saturate(resolvedMaterialNormal.Load(location).www),1);
    if (mode==5) return float4(debugHeat(log2(1+projection.z/depth)/20),1);
    if (mode==6) {
        const float4 motion=gMotion.Load(location);
        const float2 uv=(float2(pixel)+.5)/renderParams.xy;
        const float2 velocity=(uv-motion.xy)*renderParams.xy;
        return float4(motion.z>0?float3(.5+.5*tanh(velocity/8),.20):float3(.34,.05,.31),1);
    }
    if (mode==7) return float4(debugId(uint(round(255*gAlbedo.Load(location).a))),1);
    const uint id=triangleIds.Load(location);
    return float4(id!=0?debugId(id):0,1);
}
