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
    float3 wind; uint index;
    float3 previousWind; uint pad;
};
StructuredBuffer<EcologyInstance> ecologyInput : register(t34);
StructuredBuffer<VisiblePlant> ecologyVisible : register(t35);
Texture2DArray<float4> ecologyAlbedo : register(t36);
Texture2DArray<float4> ecologyPbr : register(t43);
StructuredBuffer<EcologyJoint> ecologyJoints : register(t37);
RWByteAddressBuffer ecologyArgs : register(u1);
RWStructuredBuffer<VisiblePlant> ecologyCompact : register(u2);

float3 ecologyRelative(EcologyInstance instance) {
    DF3 d = df3Sub(df3(instance.hi, instance.lo), df3(cameraEyeHi.xyz, cameraEyeLo.xyz));
    return d.hi + d.lo;
}

float ecologyLife(EcologyInstance instance) {
    return lerp(instance.fromVisibility, instance.toVisibility,
                smoothstep(0, ecologyParams.y, ecologyParams.x - instance.transition));
}

struct PlantRanges { float2 nearBand, farBand; float cutoff; };
bool ecologyGrass(uint kind) { return kind<5 || (kind>=15 && kind<20) || kind==22; }
bool ecologyTree(uint kind) { return (kind>=9 && kind<12) || kind==20 || kind==21; }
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
    } else if (kind == 22) {
        range.nearBand=float2(16,26); range.farBand=float2(78,128); range.cutoff=590;
    } else if (kind >= 15) {
        range.nearBand=float2(18,28); range.farBand=float2(72,118); range.cutoff=530;
    } else {
        range.nearBand=float2(41,81); range.farBand=float2(135,228); range.cutoff=493;
    }
    return range;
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

void ecologyAppend(uint command, VisiblePlant input) {
    const uint kinds=(uint)ecologyParams.w;
    const uint cap=ecologyArgs.Load((12u*kinds)*28u+4u*command);
    if (!cap) return;
    const uint offset=28u*command;
    uint index;
    ecologyArgs.InterlockedAdd(offset+12,1,index);
    if (index<cap) ecologyCompact[ecologyArgs.Load(offset)+index]=input;
    else ecologyArgs.InterlockedMin(offset+12,cap);
}

[numthreads(128,1,1)]
void ecologyCullCS(uint3 thread : SV_DispatchThreadID) {
    if (thread.x >= (uint)ecologyParams.z) return;
    const EcologyInstance item=ecologyInput[thread.x];
    const float life=ecologyLife(item);
    if (life<=.001) return;
    const PlantRanges range=ecologyRanges(item.kind,item.shade);
    const float3 rough=item.hi-cameraEyeHi.xyz;
    if (dot(rough,rough)>(range.cutoff+2)*(range.cutoff+2)) return;
    const float3 rel=ecologyRelative(item);
    const float d2=dot(rel,rel);
    if (d2>range.cutoff*range.cutoff) return;
    const bool tree=ecologyTree(item.kind);
    const bool grass=ecologyGrass(item.kind);
    const float radius=item.scale*(tree?7.4:grass?3.3:1.8);
    const float3 center=rel+item.up*(tree?item.scale*5.1:item.scale*.49);
    const float depth=dot(center,cameraForward.xyz);
    const float x=dot(center,cameraRight.xyz)*projection.x;
    const float y=dot(center,cameraUp.xyz)*projection.y;
    const bool visible=depth>=projection.z-radius && depth<=projection.w+radius &&
        abs(x)<=depth+radius*(1+projection.x) && abs(y)<=depth+radius*(1+projection.y);
    const bool casts=shadowSettings.x>0 && item.kind>=5 && !grass && d2<190*190;
    if (!visible && !casts) return;
    const float dist=sqrt(d2);
    float widthBoost=1;
    if (visible && grass && dist>110 && ecologySelection.y==0) {
        const float keep=lerp(1,.16,smoothstep(110,560,dist));
        uint h=asuint(item.yaw)^asuint(item.hi.x)^asuint(item.lo.y*1024);
        h^=h>>16; h*=0x7feb352du; h^=h>>15; h*=0x846ca68bu; h^=h>>16;
        if (float(h&65535u)/65536.0>keep) return;
        widthBoost=min(1.85,rsqrt(keep));
    }
    VisiblePlant record=(VisiblePlant)0;
    record.index=thread.x;
    record.pad=asuint(widthBoost);
    const float windFade=grass ? (1-smoothstep(38,95,dist)) : (1-smoothstep(90,220,dist));
    if ((item.kind<12 || item.kind>=15) && ecologyWind.z>0 && windFade>.001) {
        float3 right,forward;
        ecologyFrame(item,right,forward);
        const float3 radial=normalize(item.hi+item.lo);
        if (grass) {
            const float3 flow=meadowFlow(radial,rel,ecologyWind.x);
            const float3 oldFlow=meadowFlow(radial,rel,ecologyWind.y);
            record.wind=float3(dot(flow,right),dot(flow,forward),0)*windFade;
            record.previousWind=float3(dot(oldFlow,right),dot(oldFlow,forward),0)*windFade;
        } else {
            record.wind=planetaryWind(item,radial,ecologyWind.x,right,forward)*windFade;
            record.previousWind=planetaryWind(item,radial,ecologyWind.y,right,forward)*windFade;
        }
    }
    const uint kinds=(uint)ecologyParams.w;
    const bool solid=life>=.9999 && dist<=range.cutoff*(grass?.78:.73);
    if (visible && ecologySelection.y!=0) {
        ecologyAppend(((life>=.9999?0u:4u)+(ecologySelection.y-1))*kinds+item.kind,record);
    } else if (visible) {
        if (d2<range.nearBand.y*range.nearBand.y)
            ecologyAppend((solid && dist<=range.nearBand.x ? 0u : 4u)*kinds+item.kind,record);
        if (d2>range.nearBand.x*range.nearBand.x && d2<range.farBand.y*range.farBand.y)
            ecologyAppend((solid && dist>=range.nearBand.y && dist<=range.farBand.x ? 1u : 5u)*kinds+item.kind,record);
        if (d2>range.farBand.x*range.farBand.x) {
            if (tree) {
                if (dist<760) ecologyAppend((solid && dist>=range.farBand.y && dist<=560 ? 2u : 6u)*kinds+item.kind,record);
                if (dist>560) ecologyAppend((solid && dist>=760 ? 3u : 7u)*kinds+item.kind,record);
            } else {
                ecologyAppend((solid && dist>=range.farBand.y ? 2u : 6u)*kinds+item.kind,record);
            }
        }
    }
    if (casts) {
        if (dist<=76) ecologyAppend((life>=.9999 ? 8u : 9u)*kinds+item.kind,record);
        if (tree || item.kind==14) ecologyAppend((life>=.9999 && dist<=125 ? 10u : 11u)*kinds+item.kind,record);
    }
}

struct PlantInput {
    float3 position : POSITION;
    float3 normal : NORMAL;
    float2 uv : TEXCOORD;
    float4 color : COLOR;
    uint keys : BLENDINDICES;
};
struct EcoSurface {
    float4 clip : SV_Position;
    float3 normal : NORMAL;
    float4 material : COLOR;
    float4 previous : TEXCOORD0;
    float3 local : TEXCOORD1;
    nointerpolation float4 blend : TEXCOORD2;
    float2 uv : TEXCOORD3;
    nointerpolation uint surface : TEXCOORD4;
    nointerpolation uint tier : TEXCOORD5;
    nointerpolation float4 leafFilter : TEXCOORD6;
    nointerpolation uint identity : TEXCOORD7;
    float farClip : SV_ClipDistance0;
};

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

void bendPlant(uint pivot, float3 wind, float time, inout float3 p, inout float3 normal) {
    const float force=length(wind.xy);
    if(!pivot || force<.00001)return;
    const float3 axis=float3(-wind.y,wind.x,0)/force;
    [loop] for (uint depth=0; depth<4 && pivot!=0; ++depth) {
        const EcologyJoint joint=ecologyJoints[pivot];
        const float speed=joint.level==1 ? .83 : joint.level==2 ? 1.61 : joint.level==3 ? 3.8 : 7.9;
        const float wiggle=sin(joint.phase+time*speed)*joint.flutter;
        const float3 bentAxis=normalize(axis+float3(axis.y,-axis.x,.35)*wiggle);
        float s,c;
        sincos(force*joint.response*(.76+wiggle+.13*sin(time*2.04+joint.phase)),s,c);
        p=joint.center+rotateEcology(p-joint.center,bentAxis,s,c);
        normal=rotateEcology(normal,bentAxis,s,c);
        pivot=joint.parent;
    }
}

float ecologyNoise(float3 p,float seed) {
    const uint3 cell=asuint(int3(floor(p*18.7)));
    uint h=(cell.x*0x8da6b343u)^(cell.y*0xd8163841u)^(cell.z*0xcb1ab31fu)^asuint(seed);
    h^=h>>16; h*=0x7feb352du; h^=h>>15; h*=0x846ca68bu; h^=h>>16;
    return float(h&65535u)/65536.0;
}

EcoSurface ecologyVS(PlantInput input,uint instanceId : SV_InstanceID) {
    const VisiblePlant record=ecologyVisible[primitiveBase+instanceId];
    const EcologyInstance item=ecologyInput[record.index];
    const float3 anchor=ecologyRelative(item);
    const float distance=length(anchor);
    float3 right,forward;
    ecologyFrame(item,right,forward);
    float3 p=input.position, n=input.normal;
    const uint pivot=input.keys&65535;
    const bool grass=ecologyGrass(item.kind);
    const float wBoost=grass && record.pad!=0 ? asfloat(record.pad) : 1;
    p.xy*=wBoost;
    float3 old=p,dummy=input.normal;
    if (grass) {
        if (dot(record.wind.xy,record.wind.xy)>1e-10 || dot(record.previousWind.xy,record.previousWind.xy)>1e-10) {
            const EcologyJoint blade=ecologyJoints[pivot];
            bendGrass(blade,record.wind.xy,p,n);
            bendGrass(blade,record.previousWind.xy,old,dummy);
        }
    } else {
        bendPlant(pivot,record.wind,ecologyWind.x,p,n);
        bendPlant(pivot,record.previousWind,ecologyWind.y,old,dummy);
    }
    EcoSurface result;
    result.local=input.position*item.scale;
    const float3 rel=anchor+ecologyTransform(p*item.scale,right,forward,item.up);
    const float depth=dot(rel,cameraForward.xyz);
    result.clip=float4(dot(rel,cameraRight.xyz)*projection.x,dot(rel,cameraUp.xyz)*projection.y,projection.z,depth);
    result.clip.xy+=temporalJitter.xy*depth;
    result.farClip=projection.w-depth;
    result.normal=ecologyTransform(n,right,forward,item.up);
    const float pixelMeters=distance/(.5*renderParams.y*projection.y);
    const float filter=grass?lerp(.23,.94,smoothstep(.011,.076,pixelMeters)):smoothstep(.011,.13,pixelMeters)*.35;
    const float windMag=grass ? length(record.wind.xy) : 0;
    const float sheen=grass ? lerp(.97, .93+.13*saturate(windMag), saturate(windMag*5)) : 1;
    const bool solidLeaf=grass || ((item.kind>=5 && item.kind<=8 || ecologyTree(item.kind)) && input.keys>>16==0);
    const bool rock=item.kind>=12 && item.kind<=14;
    result.identity = rock || ecologyTree(item.kind) ? ecologyPixelTag | record.index : 0;
    const uint climate=rock?uint(item.shade):0;
    const float3 substrate=float3(climate&255u,(climate>>8)&255u,(climate>>16)&255u)/255;
    const float colony=item.kind<5 && item.shade>=65536?float((uint(item.shade)>>8)&255u)/255:0;
    const float3 undertone=lerp(float3(1,1,1),float3(1.26,.98,.74),colony);
    const float tone=grass?ecologyHerbTone(item.shade):item.shade;
    const float rootTone=grass?lerp(.87,1,smoothstep(-.035,.34,input.position.z)):1;
    result.material=rock?float4(substrate,251.0/255):
        float4(input.color.rgb*undertone*(lerp(tone,.98,filter*.59)*sheen*rootTone),solidLeaf ? 252.0/255 : input.color.a);
    const float3 oldRelative=(anchor+eyeDeltaLo.xyz)+eyeDeltaHi.xyz+ecologyTransform(old*item.scale,right,forward,item.up);
    result.previous=previousClip(oldRelative);
    const PlantRanges range=ecologyRanges(item.kind,item.shade);
    const float nearWeight=primitiveCount>=2?(ecologyTree(item.kind)?1-smoothstep(560,760,distance):1):1-smoothstep(range.nearBand.x,range.nearBand.y,distance);
    result.blend=float4(ecologyLife(item)*(1-smoothstep(range.cutoff*(grass?.78:.73),range.cutoff,distance)),
                        nearWeight,1-smoothstep(range.farBand.x,range.farBand.y,distance),item.yaw);
    if (ecologySelection.y!=0) {
        result.blend.x=ecologyLife(item);
        result.blend.y=ecologySelection.y==2?0:1;
        result.blend.z=ecologySelection.y==3?0:1;
    }
    result.uv=input.uv;
    result.surface=input.keys>>16;
    result.tier=primitiveCount;
    float rockHeight=item.kind==14?.95:item.kind==12?.29:.19;
    result.leafFilter=float4(item.up,rock?rockHeight*item.scale:grass?-1-filter:filter);
    return result;
}

void clipEcologyCoverage(EcoSurface input) {
    clip(input.blend.x-ecologyNoise(input.local,input.blend.w));
    const float pattern=ecologyNoise(input.local+float3(2.1,9.1,.21),input.blend.w);
    if(input.tier==0)clip(input.blend.y-pattern);
    else if(input.tier==1)clip(min(pattern-input.blend.y,input.blend.z-pattern));
    else if(input.tier==2)clip(min(pattern-input.blend.z,input.blend.y-pattern));
    else clip(pattern-input.blend.y);
}

GBuffer ecologyShade(EcoSurface input) {
    GBuffer result;
    const bool rock=input.surface==3;
    const bool foliage=!rock && input.material.a<253.0/255;
    const bool grass=input.leafFilter.w<0;
    const float filter=foliage ? (grass?-input.leafFilter.w-1:input.leafFilter.w) : 0;
    const uint slice=input.surface!=0 ? (input.surface-1) : (grass ? 4u : 3u);
    const float3 uvw=float3(input.uv, slice);
    const float3 tex=ecologyAlbedo.Sample(materialSampler,uvw).rgb;
    const float4 pbr=ecologyPbr.Sample(materialSampler,uvw);
    const float ao=lerp(1.0, pbr.a, foliage ? (1.0 - filter * 0.75) : 1.0);
    const float bumpStrength=foliage ? (1.0 - filter * 0.85) * 0.65 : 0.85;
    const float3 baseNormal=normalize(input.normal);
    const float3 normal=perturbEcologyNormal(baseNormal, input.local, input.uv, pbr.rg, bumpStrength);
    result.albedo=float4(input.material.rgb*tex*ao,foliage?252.0/255:input.material.a);
    const float rough=foliage ? lerp(pbr.b, 0.88, filter * 0.55) : pbr.b;
    result.normal=float4(normalize(lerp(normal,input.leafFilter.xyz,filter)),rough);
    result.motion=float4(clipUv(input.previous),input.previous.z>.5?input.previous.w:-1,foliage?(grass?257:256):254);
    if (rock) {
        const float height=input.local.z/max(.01,input.leafFilter.w);
        const float exposed=smoothstep(.22,.74,height+(tex.r-.79)*.30);
        result.albedo=float4(input.material.rgb*lerp(.84,1.14,tex.r)*ao,input.material.a);
        result.normal=float4(normalize(lerp(input.leafFilter.xyz,normal,.69+.31*exposed)),lerp(pbr.b,.64,exposed*.35));
        result.motion.w=251;
    }
    result.primitiveRecord=input.identity;
    return result;
}
GBuffer ecologyOpaquePS(EcoSurface input) { return ecologyShade(input); }
GBuffer ecologyPS(EcoSurface input) { clipEcologyCoverage(input); return ecologyShade(input); }
