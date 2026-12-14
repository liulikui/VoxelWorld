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
    const float grazing=1-saturate(dot(normal,-view));
    const float fresnel=.035+.40*pow(grazing,5);
    const float3 specular=skyMask*fresnel*(horizon+.64*zenith)*(1-.65*saturate(roughness));
    return albedo*diffuse+specular;
}
