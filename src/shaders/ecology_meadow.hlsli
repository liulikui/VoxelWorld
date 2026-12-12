// Frequencies are in radians per meter. meadowPhase is the same pair of
// projections of the eye, reduced modulo 2*pi in CPU double precision.
static const float3 meadowPrimary = float3(.1482,.0437,.1064);
static const float3 meadowCross = float3(-.04002,.0552,.0138);

float3 alpineRock(float3 relative,float altitude,float macro,float footprint) {
    const float fracture=surfaceNoise3(relative,3);
    const float stratification=.5+.5*sin(altitude*.041 + 5.1*macro + 1.7*fracture);
    const float bedding=lerp(.47,stratification,1-smoothstep(5,34,footprint));
    const float grit=lerp(.5,fracture,1-smoothstep(.95,14,footprint));
    const float3 slate=lerp(float3(.143,.153,.165),float3(.327,.296,.269),.24+.56*macro);
    return slate*(.77+.34*bedding+.28*grit);
}

float meadowPlantDrift(float3 relative, float3 radial) {
    // Placement projects onto the reference sphere. Remove local elevation
    // here so flowers and the terrain feature occupy the same world patch.
    const float elevation = (dot(planetEyeHi.xyz,radial)-atmosphere.x)+dot(planetEyeLo.xyz+relative,radial);
    const float3 base=relative-elevation*radial;
    const float p=dot(base,float3(.083,-.037,.061))+meadowPhase.z;
    const float q=dot(base,float3(-.041,.062,.028))+meadowPhase.w;
    return .58*sin(p+.8*sin(q))+.42*cos(q);
}

float meadowGust(float3 relative, float time) {
    const float crossPhase = dot(relative,meadowCross) + meadowPhase.y;
    const float front = dot(relative,meadowPrimary) + meadowPhase.x;
    const float gust = .5+.5*sin(front-time*1.31 + .94*sin(crossPhase-time*.24));
    const float envelope = .76+.24*sin(crossPhase+.5*sin(front-time*1.31)-time*.45);
    return .17 + .83*gust*gust*envelope;
}

float3 meadowFlow(float3 radial, float3 relative, float time) {
    const float3 prevailing = meadowPrimary*4.8 + meadowCross*4.0;
    const float3 tangent = prevailing-radial*dot(prevailing,radial);
    const float primary=dot(relative,meadowPrimary)+meadowPhase.x;
    const float side=dot(relative,meadowCross)+meadowPhase.y;
    const float ripple=sin(4*primary+side-time*6.16)*sin(2*side+primary-time*2.47);
    return tangent*(.25+1.45*meadowGust(relative,time)+.11*ripple) +
           cross(radial,tangent)*(.095*ripple);
}
