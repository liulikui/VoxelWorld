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

struct PlantRanges { float2 nearBand, farBand; float cutoff; };
bool ecologyGrass(uint kind) { return kind<5 || (kind>=15 && kind<20) || kind==22; }
bool ecologyTree(uint kind) { return (kind>=9 && kind<12) || kind==20 || kind==21; }
bool ecologyDistantPine(uint kind,float shade) { return kind==11u && shade<0; }
static const float distantPineCutoff=10500;
static const float2 distantPineNear=float2(1460,2050);
float ecologyHerbTone(float shade) { return shade>=65536?.78+.38*float(uint(shade)&255u)/255:shade; }
PlantRanges ecologyRanges(uint kind,float shade) {
    PlantRanges range;
    if (kind == 4) {
        range.nearBand=float2(12,20); range.farBand=float2(40,64); range.cutoff=134+48*(ecologyHerbTone(shade)-.97);
    } else if (kind < 5) {
        range.nearBand=float2(16,26); range.farBand=float2(72,118); range.cutoff=610;
    } else if (kind < 9) {
        range.nearBand=float2(10,20); range.farBand=float2(150,270); range.cutoff=680;
    } else if (ecologyTree(kind)) {
        range.nearBand=float2(48,88); range.farBand=float2(280,460); range.cutoff=2000;
    } else if (kind == 15) {
        range.nearBand=float2(22,34); range.farBand=float2(82,136); range.cutoff=580;
    } else if (kind == 22) {
        range.nearBand=float2(16,26); range.farBand=float2(78,128); range.cutoff=590;
    } else if (kind >= 15) {
        range.nearBand=float2(18,28); range.farBand=float2(72,118); range.cutoff=530;
    } else {
        range.nearBand=float2(41,81); range.farBand=float2(135,228); range.cutoff=493;
    }
    return range;
}

uint ecologyHash(uint x) {
    x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu; x ^= x >> 16;
    return x;
}

float2 rotateWind2(float2 w, float dYaw) {
    float s, c;
    sincos(dYaw, s, c);
    return float2(w.x * c + w.y * s, w.y * c - w.x * s);
}

// Compute Shader sub-clump generator: returns (dx, dy, dYaw, scaleMul) for satellite s of a visible grass clump.
float4 ecologySubClump(uint seedBase, uint s, bool carpet, bool plume, float dist) {
    float ampFade = 1.0;
    if (carpet) ampFade = (s == 0u) ? (1.0 - smoothstep(46.0, 56.0, dist)) : (1.0 - smoothstep(19.0, 26.0, dist));
    else if (plume) ampFade = (s == 0u) ? (1.0 - smoothstep(140.0, 170.0, dist)) : (1.0 - smoothstep(44.0, 58.0, dist));
    if (ampFade <= 0.04) return float4(0, 0, 0, 0);
    const uint h0 = ecologyHash(seedBase ^ (s * 0x9e3779b9u + 0x517cc1b7u));
    const uint h1 = ecologyHash(h0 ^ 0x27d4eb2du);
    const float u0 = float(h0 & 65535u) / 65536.0;
    const float u1 = float(h0 >> 16) / 65536.0;
    const float u2 = float(h1 & 65535u) / 65536.0;
    const float u3 = float(h1 >> 16) / 65536.0;
    const float angle = (float(s) * 2.0943951) + (u0 - 0.5) * 1.45;
    const float radiusM = plume ? lerp(0.42, 0.96, u1) : lerp(0.18, 0.34, u1);
    float sa, ca;
    sincos(angle, sa, ca);
    const float dYaw = plume ? (u2 - 0.5) * 0.85 : (u2 * 6.2831853);
    const float scaleMul = (plume ? lerp(0.78, 1.24, u3) : lerp(0.88, 1.22, u3)) * lerp(0.35, 1.0, ampFade);
    return float4(ca * radiusM, sa * radiusM, dYaw, scaleMul);
}

struct EcologyInstance {
    float3 hi; float scale;
    float3 lo; float yaw;
    float3 up; float shade;
    float transition, fromVisibility, toVisibility; uint kind;
};
struct EcologyJoint {
    float3 center; float response;
    uint parent; float phase, flutter; uint level;
};
struct VisiblePlant {
    float2 wind; uint pose; uint index;
    float2 previousWind; uint pivotFirst; uint pad;
    float4 sub; // xy = local tangent offset (m), z = yaw offset (rad), w = scale multiplier (0 => 1)
};

float3 ecologyRelative(EcologyInstance instance) {
    DF3 d = df3Sub(df3(instance.hi, instance.lo), df3(cameraEyeHi.xyz, cameraEyeLo.xyz));
    return d.hi + d.lo;
}

float ecologyLife(EcologyInstance instance) {
    return lerp(instance.fromVisibility, instance.toVisibility,
                smoothstep(0, ecologyParams.y, ecologyParams.x - instance.transition));
}

void ecologyFrame(EcologyInstance item, out float3 right, out float3 forward) {
    const float3 tangent = normalize(cross(abs(item.up.z) < .9 ? float3(0,0,1) : float3(0,1,0), item.up));
    const float3 across = cross(item.up, tangent);
    float s,c;
    sincos(item.yaw, s, c);
    right = tangent * c + across * s;
    forward = across * c - tangent * s;
}

float3 planetaryWind(EcologyInstance item, float3 radial, float time, float3 right, float3 forward) {
    const float3 east = cross(float3(0,0,1),radial);
    const float3 prevailing=float3(.78,.23,.56);
    const float3 crosswind=prevailing-radial*dot(prevailing,radial);
    const float latitude=abs(radial.z);
    const float3 drift=east*(.42 + .46*sin(6.4*latitude-.82))+crosswind*.44;
    const float terrainPhase=dot(item.hi,float3(.017,.011,.023))+dot(item.lo,float3(.017,.011,.023));
    const float gust=.72+.32*sin(time*1.35+terrainPhase)+.22*sin(time*2.31+terrainPhase*1.39);
    const float3 flow=drift*gust+crosswind*(.13*sin(time*3.81-terrainPhase*.73));
    return float3(dot(flow,right),dot(flow,forward),0) * ecologyWind.z;
}

float3 ecologyTransform(float3 v, float3 x, float3 y, float3 z) {
    return v.x*x + v.y*y + v.z*z;
}
float3 rotateEcology(float3 v, float3 axis, float s, float c) {
    return v*c+cross(axis,v)*s+axis*dot(axis,v)*(1-c);
}

void bendGrass(EcologyJoint blade, float2 bend, inout float3 p, inout float3 normal) {
    const float h=max(0,p.z-blade.center.z);
    const float2 slope=bend*(h*blade.response);
    p.xy+=slope*h;
    normal.z-=2*dot(slope,normal.xy);
}

struct GpuGrassInteractor {
    float4 posRadius;       // xyz = current pos relative to cur camera eye, w = radius (m)
    float4 prevPosStrength; // xyz = previous pos relative to cur camera eye, w = per-interactor strength
    float4 velPad;          // xyz = world tangent velocity (m/s)
};
StructuredBuffer<GpuGrassInteractor> grassInteractors : register(t46);
static const uint GRASS_FIELD_CELLS = 96;
StructuredBuffer<float4> grassFieldNodes : register(t47);

float2 grassInteractionPushExact(float3 bladeRel, float3 right, float3 forward, float3 up, float dist, bool usePrev) {
    const uint count = (uint)grassInteract.w;
    const float maxRange = grassInteract.y;
    const float rangeFade = 1.0 - smoothstep(maxRange * 0.78, maxRange, dist);
    if (rangeFade <= 0.001) return 0;
    float2 totalPush = 0;
    [loop] for (uint i = 0; i < count; ++i) {
        const GpuGrassInteractor actor = grassInteractors[i];
        const float radius = actor.posRadius.w;
        const float3 actorPos = usePrev ? actor.prevPosStrength.xyz : actor.posRadius.xyz;
        const float3 rel = bladeRel - actorPos;
        const float vert = dot(rel, up);
        const float absVert = abs(vert);
        if (absVert > radius * 2.2) continue;
        const float3 horiz = rel - up * vert;
        const float d2 = dot(horiz, horiz);
        if (d2 >= radius * radius) continue;
        const float d = sqrt(d2);
        const float vertFade = 1.0 - smoothstep(radius * 0.9, radius * 2.2, absVert);
        const float t = 1.0 - d / radius;
        const float influence = t * t * (2.0 - t) * vertFade * actor.prevPosStrength.w;
        float3 pushDir = d > 0.03 ? (horiz / d) : normalize(right * 0.73 + forward * 0.68);
        const float3 vel = actor.velPad.xyz - up * dot(actor.velPad.xyz, up);
        const float3 worldPush = pushDir * 1.35 + vel * 0.09;
        totalPush += float2(dot(worldPush, right), dot(worldPush, forward)) * influence;
    }
    return totalPush * (rangeFade * grassInteract.z);
}

uint grassFieldIndex(int x, int y) {
    return uint(y) * GRASS_FIELD_CELLS + uint(x);
}

float2 grassFieldPick(float4 value, bool usePrev) {
    return usePrev ? value.zw : value.xy;
}

float3 grassFieldForward() {
    const float3 fieldUp = normalize(planetEyeHi.xyz + planetEyeLo.xyz);
    const float3 axis=cross(fieldUp,cameraRight.xyz);
    return axis/max(length(axis),1e-5);
}

float4 grassFieldSample(float3 bladeRel, float3 fieldForward) {
    const float2 p = float2(dot(bladeRel, cameraRight.xyz), dot(bladeRel, fieldForward));
    const float extent = grassField.y;
    const float cellSize = grassField.z;
    if (any(abs(p) > extent)) return 0;

    float2 g = (p + extent) / cellSize - 0.5;
    g = clamp(g, 0.0, float(GRASS_FIELD_CELLS - 1));
    const int2 i0 = (int2)floor(g);
    const int2 lastCell = int2(GRASS_FIELD_CELLS - 1, GRASS_FIELD_CELLS - 1);
    const int2 i1 = min(i0 + 1, lastCell);
    const float2 f = g - floor(g);
    const float4 n00 = grassFieldNodes[grassFieldIndex(i0.x, i0.y)];
    const float4 n10 = grassFieldNodes[grassFieldIndex(i1.x, i0.y)];
    const float4 n01 = grassFieldNodes[grassFieldIndex(i0.x, i1.y)];
    const float4 n11 = grassFieldNodes[grassFieldIndex(i1.x, i1.y)];
    return lerp(lerp(n00,n10,f.x),lerp(n01,n11,f.x),f.y);
}

float2 grassInteractionPushField(float3 bladeRel, float3 right, float3 forward, bool usePrev) {
    const float3 fieldForward=grassFieldForward();
    if (dot(fieldForward,fieldForward)<.5) return 0;
    const float2 cameraPush=grassFieldPick(grassFieldSample(bladeRel,fieldForward),usePrev);
    const float3 worldPush = cameraRight.xyz * cameraPush.x + fieldForward * cameraPush.y;
    return float2(dot(worldPush, right), dot(worldPush, forward));
}

float2 grassInteractionPush(float3 bladeRel, float3 right, float3 forward, float3 up, float dist, bool usePrev) {
    const float maxRange = grassInteract.y;
    const float rangeFade = 1.0 - smoothstep(maxRange * 0.78, maxRange, dist);
    if (rangeFade <= 0.001) return 0;
    if (grassField.x > 0.5) {
        return grassInteractionPushField(bladeRel, right, forward, usePrev) *
               (rangeFade * grassInteract.z);
    }
    return grassInteractionPushExact(bladeRel, right, forward, up, dist, usePrev);
}

void partGrassBlade(EcologyJoint blade, float2 push, inout float3 p, inout float3 normal) {
    const float mag = length(push);
    if (mag < 1e-4) return;
    const float h = max(0.0, p.z - blade.center.z);
    if (h < 1e-4) return;
    const float2 dir = push / mag;
    const float angle = min(mag, 1.38);
    const float flex = saturate(h / max(0.28, h + 0.14));
    const float theta = angle * flex;
    float s, c;
    sincos(theta, s, c);
    const float3 axis = float3(-dir.y, dir.x, 0.0);
    float3 q = p - blade.center;
    q = rotateEcology(q, axis, s, c);
    q.z = max(q.z, 0.015 * h);
    p = blade.center + q;
    normal = rotateEcology(normal, axis, s, c);
}

float ecologyNoise(float3 p,float seed) {
    const uint3 cell=asuint(int3(floor(p*18.7)));
    uint h=(cell.x*0x8da6b343u)^(cell.y*0xd8163841u)^(cell.z*0xcb1ab31fu)^asuint(seed);
    h^=h>>16; h*=0x7feb352du; h^=h>>15; h*=0x846ca68bu; h^=h>>16;
    return float(h&65535u)/65536.0;
}
