float rockFaultNoise(float3 relative,float scale) {
    const int divisor=(int)scale;
    const int3 base=int3(floor(float3(detailCell.xyz)/scale));
    const float3 p=(float3(detailCell.xyz-base*divisor)+(materialOrigin.xyz+relative)/materialDetail.x)/scale;
    const int3 cell=base+int3(floor(p));
    float3 f=frac(p);
    f=f*f*(3-2*f);
    float result=0;
    [unroll] for(uint j=0;j<8;++j) {
        const int3 k=int3(j&1,(j>>1)&1,(j>>2)&1);
        const float3 weight=lerp(1-f,f,k);
        result+=weight.x*weight.y*weight.z*surfaceRandom(cell+k+int3(113,37,(int)terrainParams.y));
    }
    return result;
}

float alpineFracture(float3 relative,int band,uint salt,out float3 gradient) {
    // Rebase before scaling to keep large seams stable at planetary coordinates.
    const int3 cell=int3(floor(float3(detailCell.xyz)/band));
    const float3 within=(float3(detailCell.xyz-cell*band)+(materialOrigin.xyz+relative)/materialDetail.x)/band;
    return terrainNoise(within+float3(cell&4095),4095,(uint)terrainParams.y+salt,gradient);
}

float2 rockBedding(float phase,int salt) {
    const int layer=(int)floor(phase);
    const float t=frac(phase);
    const float a=surfaceRandom(int3(layer,salt,(int)terrainParams.y));
    const float b=surfaceRandom(int3(layer+1,salt,(int)terrainParams.y));
    const float slope=b-a;
    return float2(a+slope*t*t*(3-2*t),slope*6*t*(1-t));
}

struct AlpineBedding {
    float3 normal;
    float exposure, seamShadow, slope, mineralTone;
};

AlpineBedding alpineBedding(float3 relative,float3 radial,float slope,float footprint,float closeWeight,
                            float mountain,float province,float bench,float patch) {
    const float dipAcross=.17+.06*sin(alpineFog.y);
    const float dipAlong=-.12+.05*cos(alpineFog.y);
    const float2 local=float2(dot(relative,alpineRows[0].xyz)+alpineRows[0].w,
                              dot(relative,alpineRows[1].xyz)+alpineRows[1].w);
    // Recover radial height from the local tangent frame. A planetary-scale
    // float radius would quantize the nearby seams in visible half-meter steps.
    const float tangentHeight=dot(relative,alpineRows[2].xyz)+alpineRows[2].w;
    const float height=tangentHeight+alpineProfile.x*dot(local,local)/(2*atmosphere.x);
    const float level=height+dot(float2(dipAcross,dipAlong),local)+8*(bench-.5)+2*(patch-.5);
    const float phase=level*.057;
    const float rib=frac(phase);
    const float width=clamp(footprint*.057,.018,.17);
    const float face=1-smoothstep(.10-width,.22+width,abs(rib-.39));
    const float joint=1-smoothstep(.018-width,.065+width,abs(rib-.54));
    const float2 grain=rockBedding(level*.29,785);
    const float outcrop=closeWeight*alpineFog.w*(.40+.60*mountain)*
                         smoothstep(.04,.24,slope+.22*(province-.5)+.10*(patch-.5));
    AlpineBedding result;
    result.normal=normalize(radial+alpineRows[0].xyz*dipAcross+alpineRows[1].xyz*dipAlong);
    result.exposure=outcrop*face*(1-smoothstep(7,24,footprint));
    result.seamShadow=outcrop*joint*(1-smoothstep(2.5,13,footprint));
    result.slope=result.exposure*clamp((rib-.39)*2.6,-.34,.34)+.09*outcrop*grain.y*(1-smoothstep(.7,4.5,footprint));
    result.mineralTone=result.exposure*(rockBedding(phase,827).x-.35);
    return result;
}
