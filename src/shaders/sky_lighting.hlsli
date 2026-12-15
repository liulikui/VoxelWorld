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
    const float diffNdotL=thinGrass ? lerp(NdotL,saturate((rawNdotL+.47)/1.47),.78) : NdotL;
    const float sunIrradiance=5.65;
    float3 direct=((1.0-F)/3.14159265)*albedo*(diffNdotL*sunIrradiance)+spec*(NdotL*sunIrradiance);
    if (sss>0.0) {
        const float back=saturate(-rawNdotL);
        const float viewScatter=pow(saturate(dot(V,-L)),3.0)*.55+.45;
        direct+=albedo*(sss*back*viewScatter*(sunIrradiance/3.14159265));
    }
    return direct;
}

// Low-frequency sky irradiance in the local planetary frame. The Rayleigh and
// aerosol lobes share the atmosphere's optical coefficients and scale heights.
float3 skyIrradiance(float3 relative,float3 normal,float3 view,float3 albedo,float roughness) {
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
    const float f0=.04;
    const float fresnel=f0+(max(1.0-r,f0)-f0)*pow(1.0-NdotV,5.0);
    const float3 specular=skyMask*fresnel*(horizon+.64*zenith)*(1.0-.55*r);
    return (1.0-fresnel)*albedo*diffuse+specular;
}
