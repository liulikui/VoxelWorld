// Cook-Torrance GGX microfacet BRDF with energy-conserving diffuse + foliage SSS.
float3 pbrDirect(float3 N,float3 V,float3 L,float3 albedo,float roughness,float f0Val,float sss,bool thinGrass) {
    const float NdotV=max(dot(N,V),1e-4);
    const float rawNdotL=dot(N,L);
    const float NdotL=saturate(rawNdotL);
    const float3 H=normalize(V+L);
    const float NdotH=saturate(dot(N,H));
    const float VdotH=saturate(dot(V,H));
    const float r=clamp(roughness,.045,1.0);
    const float a=r*r, a2=a*a;
    const float dDen=NdotH*NdotH*(a2-1.0)+1.0;
    const float D=a2/max(3.14159265*dDen*dDen,1e-6);
    const float gv=NdotL*sqrt(NdotV*NdotV*(1.0-a2)+a2);
    const float gl=NdotV*sqrt(NdotL*NdotL*(1.0-a2)+a2);
    const float Vis=0.5/max(gv+gl,1e-5);
    const float F=f0Val+(1.0-f0Val)*pow(1.0-VdotH,5.0);
    const float spec=D*Vis*F;
    const float diffNdotL=thinGrass ? lerp(NdotL,saturate((rawNdotL+.24)/1.24),.48) : NdotL;
    const float sunIrradiance=5.65;
    float3 direct=((1.0-F)/3.14159265)*albedo*(diffNdotL*sunIrradiance)+spec*(NdotL*sunIrradiance);
    if (sss>0.0) {
        const float back=saturate(-rawNdotL);
        const float viewScatter=pow(saturate(dot(V,-L)),3.0)*.55+.45;
        // Light must enter through the back face: reflected part never reaches the interior.
        const float entryFresnel=f0Val+(1.0-f0Val)*pow(1.0-back,5.0);
        direct+=albedo*(sss*back*viewScatter*(sunIrradiance/3.14159265))*(1.0-entryFresnel);
    }
    return direct;
}

// Low-frequency sky irradiance in the local planetary frame. The Rayleigh and
// aerosol lobes share the atmosphere's optical coefficients and scale heights.
float3 skyIrradiance(float3 relative,float3 normal,float3 view,float3 albedo,float roughness,float f0Val) {
    const float3 position=planetEyeHi.xyz+(planetEyeLo.xyz+relative);
    const float3 up=normalize(position);
    const float altitude=max(0,length(position)-atmosphere.x);
    const float sunHeight=dot(up,sunlight.xyz);
    const float day=smoothstep(-.23,.13,sunHeight);
    const float2 column=exp(-altitude/atmosphere.zw)*atmosphere.zw;
    const float3 molecular=1-exp(-betaR()*column.x*2.2);
    const float3 aerosol=1-exp(-betaM()*column.y*3.0);
    const float3 dusk=lerp(float3(1,.49,.28),1,smoothstep(-.04,.39,sunHeight));
    const float3 horizon=day*(aerosol*dusk*.52+molecular*.30);
    const float3 zenith=day*molecular*1.10;
    const float hemisphere=.5+.5*dot(up,normal);
    const float3 diffuse=(.25*hemisphere+.75*hemisphere*hemisphere)*zenith+horizon*(.43+.37*hemisphere);
    const float3 reflection=reflect(view,normal);
    const float skyMask=smoothstep(-.15-.4*roughness,.34,dot(up,reflection));
    const float r=clamp(roughness,.045,1.0);
    const float NdotV=saturate(dot(normal,-view));
    const float f0=f0Val;
    const float fresnel=f0+(max(1.0-r,f0)-f0)*pow(1.0-NdotV,5.0);
    const float3 specular=skyMask*fresnel*(horizon+.64*zenith)*(1.0-.55*r);
    return (1.0-fresnel)*albedo*diffuse+specular;
}

// Light scattered by the surrounding snow and sky reaches the bottom of a
// track even when direct sunlight is blocked. Dry powder is the bright,
// matte material in the Ecology palette, including in the material atlas.
float3 snowFill(float3 relative,float3 normal,float3 albedo,float roughness,float shadow) {
    const float powder=smoothstep(.46,.81,min(albedo.r,min(albedo.g,albedo.b)))*
                       smoothstep(.46,.77,roughness);
    [branch] if (powder<=0) return 0;
    const float3 up=normalize(planetEyeHi.xyz+(planetEyeLo.xyz+relative));
    const float day=smoothstep(-.065,.33,dot(up,sunlight.xyz));
    const float hemisphere=.66+.34*saturate(dot(up,normal));
    const float3 scattered=lerp(float3(.29,.38,.49),float3(.09,.115,.16),saturate(shadow));
    return albedo*scattered*(powder*day*hemisphere);
}

float furHash3(float3 p) {
    p=frac(p*float3(.1031,.1030,.0973));
    p+=dot(p,p.yxz+33.33);
    return frac((p.x+p.y)*p.z);
}

float furNoise3(float3 p) {
    float3 i=floor(p), f=frac(p);
    f=f*f*(3.0-2.0*f);
    float n000=furHash3(i+float3(0,0,0)), n100=furHash3(i+float3(1,0,0));
    float n010=furHash3(i+float3(0,1,0)), n110=furHash3(i+float3(1,1,0));
    float n001=furHash3(i+float3(0,0,1)), n101=furHash3(i+float3(1,0,1));
    float n011=furHash3(i+float3(0,1,1)), n111=furHash3(i+float3(1,1,1));
    return lerp(lerp(lerp(n000,n100,f.x),lerp(n010,n110,f.x),f.y),
                lerp(lerp(n001,n101,f.x),lerp(n011,n111,f.x),f.y),f.z);
}

// High-frequency anisotropic wolf fur pelt texture, guard-hair agouti modulation, and micro-normal bump.
float3 wildlifeFurMaterial(float3 relative,float distance,float3 baseColor,inout float3 normal,out float roughness) {
    const float fade=1.0-smoothstep(4.0,32.0,distance);
    const float3 wp=planetEyeLo.xyz+relative;
    const float3 up=normalize(planetEyeHi.xyz+wp);
    const float3 t1=normalize(cross(abs(up.z)<0.9?float3(0,0,1):float3(1,0,0),up));
    const float3 t2=cross(up,t1);
    // Anisotropic coordinates: fine across hair shafts, elongated along coat flow.
    const float3 q=float3(dot(wp,t1)*145.0,dot(wp,t2)*48.0,dot(wp,up)*115.0);
    const float strand=furNoise3(q);
    const float clump=furNoise3(q*float3(.32,.26,.35)+float3(17.3,9.1,4.7));
    const float fine=furNoise3(q*float3(2.1,1.3,2.1)+float3(5.2,21.8,11.4));
    const float hair=strand*.52+clump*.30+fine*.18;
    // Finite-difference micro-normal for fur strand ridges.
    const float eps=.28;
    const float gx=(furNoise3(q+float3(eps,0,0))-strand)/eps;
    const float gy=(furNoise3(q+float3(0,eps,0))-strand)/eps;
    const float gz=(furNoise3(q+float3(0,0,eps))-strand)/eps;
    const float3 grad=t1*gx+t2*(gy*.45)+up*gz;
    const float3 tangGrad=grad-normal*dot(grad,normal);
    normal=normalize(normal-tangGrad*(.38*fade));
    // Agouti guard-hair contrast: darker undercoat roots, warm/silver tips.
    const float shade=lerp(1.0,.68+.62*hair,fade);
    const float3 tipTint=lerp(float3(.88,.84,.78),float3(1.12,1.06,.97),smoothstep(.45,.88,hair));
    roughness=lerp(.84,.74,smoothstep(.55,.92,hair)*fade);
    return saturate(baseColor*shade*lerp(float3(1,1,1),tipTint,fade*.75));
}

// Grazing-angle velvet/sheen rim scatter for realistic backlit animal fur.
float3 wildlifeFurSheen(float3 N,float3 V,float3 L,float3 albedo,float shadow) {
    const float NdotV=saturate(dot(N,V));
    const float rim=pow(1.0-NdotV,2.8);
    const float wrapL=saturate((dot(N,L)+.45)/1.45);
    const float backLight=pow(saturate(dot(V,-L)),2.2)*.55+.25;
    const float3 sheenTint=lerp(albedo,float3(.88,.84,.76),.45);
    return sheenTint*rim*(.30*wrapL+.42*backLight)*(.35+.65*shadow);
}

// Layered avian plumage micro-texture: directional barbule striations, overlapping feather scallops,
// fine rachis normal relief, and satin-matte roughness variation (material code 249).
float3 birdPlumageMaterial(float3 relative,float distance,float3 baseColor,inout float3 normal,out float roughness) {
    const float fade=1.0-smoothstep(6.0,45.0,distance);
    const float3 wp=planetEyeLo.xyz+relative;
    const float3 n=normalize(normal);
    const float3 t1=normalize(cross(abs(n.z)<0.9?float3(0,0,1):float3(1,0,0),n));
    const float3 t2=cross(n,t1);
    const float u=dot(wp,t1);
    const float v=dot(wp,t2);
    // Overlapping feather shingle cells + high-frequency parallel feather barbs.
    const float3 qScallop=float3(u*28.0,v*16.0,dot(wp,n)*24.0);
    const float scallop=furNoise3(qScallop);
    const float barb=sin((u*185.0+v*52.0)+scallop*4.2)*0.5+0.5;
    const float micro=furNoise3(qScallop*float3(3.1,2.4,3.1)+float3(11.3,7.7,19.1));
    const float vane=scallop*.46+barb*.34+micro*.20;
    const float eps=.22;
    const float gx=(furNoise3(qScallop+float3(eps,0,0))-scallop)/eps;
    const float gy=(furNoise3(qScallop+float3(0,eps,0))-scallop)/eps;
    const float3 tangGrad=t1*(gx*.55+(barb-.5)*1.2)+t2*(gy*.85);
    normal=normalize(n-tangGrad*(.28*fade));
    const float edgeTip=smoothstep(.64,.96,scallop);
    const float shade=lerp(1.0,.76+.46*vane,fade);
    const float3 lacing=lerp(float3(.92,.90,.87),float3(1.18,1.10,.98),edgeTip);
    roughness=lerp(.64,.44,smoothstep(.35,.85,vane)*fade);
    return saturate(baseColor*shade*lerp(float3(1,1,1),lacing,fade*.65));
}

// Satin bronze/slate-blue iridescent feather sheen + sunlit wing-edge translucency scatter.
float3 birdPlumageSheen(float3 N,float3 V,float3 L,float3 albedo,float shadow) {
    const float NdotV=saturate(dot(N,V));
    const float rim=pow(1.0-NdotV,3.2);
    const float3 H=normalize(L+V);
    const float spec=pow(saturate(dot(N,H)),28.0);
    const float backLight=pow(saturate(dot(V,-L)),3.0)*.48;
    const float3 irid=lerp(float3(.32,.36,.44),float3(.48,.38,.26),NdotV);
    const float3 gloss=(albedo*.65+irid*.35)*spec*.28*shadow;
    const float3 edgeScatter=lerp(albedo,float3(.85,.72,.52),.5)*rim*(.22+.55*backLight)*(.35+.65*shadow);
    return gloss+edgeScatter;
}

// Atmospheric grass-wave cuticle sheen, sunlit backlit translucency, and velvety silvergrass plume rim glow.
float3 grassMeadowSheen(float3 N,float3 V,float3 L,float3 albedo,float shadow) {
    const float NdotV=saturate(dot(N,V));
    const float rim=pow(1.0-NdotV,2.6);
    const float3 H=normalize(L+V);
    const float crestSpec=pow(saturate(dot(N,H)),18.0);
    const float backSun=pow(saturate(dot(V,-L)),2.4);
    const float luma=dot(albedo,float3(.299,.587,.114));
    const float crestMask=smoothstep(.035,.13,luma);
    const float plumeMask=smoothstep(.24,.52,luma);
    const float sunMask=.14+.86*shadow;
    // Crisp silvery-jade specular on sunlit wave crests; velvety luminous pearl halo on plumes;
    // shadowed lower canopy roots stay deep pine-emerald without grey rim lift.
    const float3 crestTint=lerp(float3(.56,.68,.58),float3(.98,.98,.95),plumeMask);
    const float3 gloss=crestTint*crestSpec*(.34*crestMask+.26*plumeMask)*shadow;
    const float3 rimGlow=crestTint*rim*(.10*crestMask*shadow+(.44+.65*backSun)*plumeMask*sunMask);
    const float3 backGlow=lerp(albedo*float3(1.15,1.40,.95),float3(.98,.97,.92),plumeMask)*(backSun*(.42*crestMask+.58*plumeMask)*sunMask);
    return gloss+rimGlow+backGlow;
}

float3 terrainAlbedo(int lod, float2 profile, float detail) {
    if (sunlight.w > 0.5) {
        if (lod == 0) return float3(0.19, 0.72, 0.83);
        if (lod == 1) return float3(0.28, 0.63, 0.38);
        if (lod == 2) return float3(0.81, 0.63, 0.29);
        if (lod == 3) return float3(0.53, 0.43, 0.64);
        return lerp(float3(0.95, 0.35, 0.22), float3(0.12, 0.22, 0.46), saturate((lod - 4) / 8.0));
    }
    float height = lerp(660.0 / 850.0, profile.x, detail);
    return float3(0.35, 0.41, 0.47) + float3(0.31, 0.18, 0.06) * height +
           float3(0.09, 0.04, 0.03) * (profile.y * detail);
}

struct GpuSkinnedInstance {
    float4 originHi;
    float4 originLo;
    float4 right;
    float4 forward;
    float4 up;
    float4 prevOriginHi;
    float4 prevOriginLo;
    float4 prevRight;
    float4 prevForward;
    float4 prevUp;
    uint lod;
    uint boneOffset;
    uint prevBoneOffset;
    uint pad;
};
struct GpuSkinMatrix {
    float4 r0;
    float4 r1;
    float4 r2;
    float4 r3;
};
StructuredBuffer<GpuSkinMatrix> skinnedBones : register(t44);
StructuredBuffer<GpuSkinnedInstance> skinnedInstances : register(t45);

void evalGpuSkinning(float3 pos, float3 nrm, uint4 joints, float4 weights, uint boneBase,
                     out float3 outPos, out float3 outNrm) {
    outPos = 0;
    outNrm = 0;
    float4 p4 = float4(pos, 1.0);
    [unroll] for (int b = 0; b < 4; ++b) {
        float w = weights[b];
        if (w > 1e-6) {
            GpuSkinMatrix m = skinnedBones[boneBase + joints[b]];
            outPos += float3(dot(m.r0, p4), dot(m.r1, p4), dot(m.r2, p4)) * w;
            outNrm += float3(dot(m.r0.xyz, nrm), dot(m.r1.xyz, nrm), dot(m.r2.xyz, nrm)) * w;
        }
    }
}

Surface skinnedSurfaceVS(float3 pos : POSITION, float3 nrm : NORMAL, float4 material : COLOR,
                         uint4 joints : BLENDINDICES, float4 weights : BLENDWEIGHT) {
    GpuSkinnedInstance inst = skinnedInstances[primitiveBase];
    float3 lp, ln;
    evalGpuSkinning(pos, nrm, joints, weights, inst.boneOffset, lp, ln);
    float3 localOff = (inst.right.xyz * lp.x + inst.forward.xyz * lp.y + inst.up.xyz * lp.z) * inst.originHi.w;
    DF3 originRel = df3Sub(df3(inst.originHi.xyz, inst.originLo.xyz), df3(cameraEyeHi.xyz, cameraEyeLo.xyz));
    float3 relative = originRel.hi + originRel.lo + localOff;
    float depth = dot(relative, cameraForward.xyz);

    float3 plp, pln;
    evalGpuSkinning(pos, nrm, joints, weights, inst.prevBoneOffset, plp, pln);
    float3 prevOff = (inst.prevRight.xyz * plp.x + inst.prevForward.xyz * plp.y + inst.prevUp.xyz * plp.z) * inst.prevOriginHi.w;
    DF3 prevOriginCurEye = df3Sub(df3(inst.prevOriginHi.xyz, inst.prevOriginLo.xyz), df3(cameraEyeHi.xyz, cameraEyeLo.xyz));
    DF3 prevOriginPrevEye = df3Add(prevOriginCurEye, df3(eyeDeltaHi.xyz, eyeDeltaLo.xyz));
    float3 prevRelative = prevOriginPrevEye.hi + prevOriginPrevEye.lo + prevOff;

    Surface result;
    result.clip = float4(dot(relative, cameraRight.xyz) * projection.x,
                         dot(relative, cameraUp.xyz) * projection.y, projection.z, depth);
    result.clip.xy += temporalJitter.xy * depth;
    result.previous = previousClip(prevRelative);
    result.previous.z = inst.prevOriginLo.w;
    result.relative = relative;
    result.farClip = projection.w - depth;
    result.normal = normalize(inst.right.xyz * ln.x + inst.forward.xyz * ln.y + inst.up.xyz * ln.z);
    result.material = material;
    result.chart = 0;
    return result;
}

float4 skinnedShadowVS(float3 pos : POSITION, float3 nrm : NORMAL, float4 material : COLOR,
                       uint4 joints : BLENDINDICES, float4 weights : BLENDWEIGHT) : SV_Position {
    GpuSkinnedInstance inst = skinnedInstances[primitiveBase];
    float3 lp, ln;
    evalGpuSkinning(pos, nrm, joints, weights, inst.boneOffset, lp, ln);
    float3 localOff = (inst.right.xyz * lp.x + inst.forward.xyz * lp.y + inst.up.xyz * lp.z) * inst.originHi.w;
    DF3 originRel = df3Sub(df3(inst.originHi.xyz, inst.originLo.xyz), df3(cameraEyeHi.xyz, cameraEyeLo.xyz));
    float4 relative = float4(originRel.hi + originRel.lo + localOff, 1.0);
    uint first = cascadeIndex * 3;
    return float4(dot(shadowRows[first], relative), dot(shadowRows[first + 1], relative),
                  dot(shadowRows[first + 2], relative), 1.0);
}
