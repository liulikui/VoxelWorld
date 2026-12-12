// Frequencies are in radians per meter. meadowPhase is the same pair of
// projections of the eye, reduced modulo 2*pi in CPU double precision.
static const float3 meadowPrimary = float3(.1482,.0437,.1064);
static const float3 meadowCross = float3(-.04002,.0552,.0138);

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
    return tangent*(.25+1.45*meadowGust(relative,time));
}
