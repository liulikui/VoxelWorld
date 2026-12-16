// Frequencies are in radians per meter. meadowPhase is the same pair of
// projections of the eye, reduced modulo 2*pi in CPU double precision.
static const float3 meadowPrimary = float3(.1482,.0437,.1064);
static const float3 meadowCross = float3(-.04002,.0552,.0138);

float3 meadowCommunityCoordinates(float3 position) {
    return float3(dot(position,float3(1,.31,-.24))/94,
                  dot(position,float3(-.27,1,.19))/59,
                  dot(position,float3(.22,-.18,1))/79);
}

float3 meadowCommunityNoise(int3 origin,float3 p,uint seed) {
    const float3 whole=floor(p);
    const int3 cell=origin+int3(whole);
    float3 f=p-whole;
    f=f*f*(3-2*f);
    float3 result=0;
    [unroll] for (uint corner=0;corner<8;++corner) {
        const uint3 offset=uint3(corner&1,(corner>>1)&1,corner>>2);
        const uint3 neighbor=asuint(cell+int3(offset));
        uint h=(neighbor.x*0x8da6b343u)^(neighbor.y*0xd8163841u)^(neighbor.z*0xcb1ab31fu)^seed;
        h^=h>>16; h*=0x7feb352du; h^=h>>15; h*=0x846ca68bu; h^=h>>16;
        const float3 w=lerp(1-f,f,offset);
        result+=w.x*w.y*w.z*float3(h&255u,(h>>8)&255u,(h>>16)&255u);
    }
    return result/255;
}

float3 meadowCommunities(float3 relative,float3 radial,float footprint) {
    // Placement samples the reference sphere, so remove elevation before
    // taking the same interpolated values at the color/geometry handoff.
    const float elevation = (dot(planetEyeHi.xyz,radial)-atmosphere.x)+dot(planetEyeLo.xyz+relative,radial);
    const float3 p=meadowCommunityOrigin.xyz+meadowCommunityCoordinates(relative-elevation*radial);
    const float3 coarse=meadowCommunityNoise(meadowCommunityCell,p,meadowSeed);
    const float fine=1-smoothstep(8,31,footprint);
    float3 n=coarse*.82+.5*.18;
    [branch] if (fine>0)
        n+=.18*fine*(meadowCommunityNoise(meadowCommunityCell*2,p*2,meadowSeed^0x67a91df3u)-.5);
    const float fox=smoothstep(.43,.72,n.x);
    const float3 communities=float3(fox,smoothstep(.54,.83,n.y)*(1-.91*fox),smoothstep(.44,.74,n.z)*(1-.82*fox));
    return lerp(communities,float3(.27,.14,.09),smoothstep(24,84,footprint));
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
