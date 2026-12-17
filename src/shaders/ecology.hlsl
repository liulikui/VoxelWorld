StructuredBuffer<EcologyInstance> ecologyInput : register(t34);
StructuredBuffer<VisiblePlant> ecologyVisible : register(t35);
Texture2DArray<float4> ecologyAlbedo : register(t36);
Texture2DArray<float4> ecologyPbr : register(t43);
StructuredBuffer<EcologyJoint> ecologyJoints : register(t37);
RWByteAddressBuffer ecologyArgs : register(u1);
RWStructuredBuffer<VisiblePlant> ecologyCompact : register(u2);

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

void ecologyEmitVisible(uint kinds, uint kind, float d2, float dist, float life, bool solid, bool tree,
                        PlantRanges range, VisiblePlant record) {
    if (ecologySelection.y!=0) {
        ecologyAppend(((life>=.9999?0u:4u)+(ecologySelection.y-1))*kinds+kind,record);
        return;
    }
    if (d2<range.nearBand.y*range.nearBand.y)
        ecologyAppend((solid && dist<=range.nearBand.x ? 0u : 4u)*kinds+kind,record);
    if (d2>range.nearBand.x*range.nearBand.x && d2<range.farBand.y*range.farBand.y)
        ecologyAppend((solid && dist>=range.nearBand.y && dist<=range.farBand.x ? 1u : 5u)*kinds+kind,record);
    if (d2>range.farBand.x*range.farBand.x) {
        if (tree) {
            if (dist<760) ecologyAppend((solid && dist>=range.farBand.y && dist<=560 ? 2u : 6u)*kinds+kind,record);
            if (dist>560) ecologyAppend((solid && dist>=760 ? 3u : 7u)*kinds+kind,record);
        } else {
            ecologyAppend((solid && dist>=range.farBand.y ? 2u : 6u)*kinds+kind,record);
        }
    }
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
    const bool plume=item.kind==15u;
    const bool carpet=item.kind==4u;
    const float radius=item.scale*(tree?7.4:plume?4.2:grass?3.3:1.8);
    const float3 center=rel+item.up*(tree?item.scale*5.1:plume?item.scale*1.05:item.scale*.49);
    const float depth=dot(center,cameraForward.xyz);
    const float x=dot(center,cameraRight.xyz)*projection.x;
    const float y=dot(center,cameraUp.xyz)*projection.y;
    const bool visible=depth>=projection.z-radius && depth<=projection.w+radius &&
        abs(x)<=depth+radius*(1+projection.x) && abs(y)<=depth+radius*(1+projection.y);
    const bool casts=shadowSettings.x>0 && item.kind>=5 && !grass && d2<190*190;
    if (!visible && !casts) return;
    const float dist=sqrt(d2);
    float widthBoost=1;
    if (visible && grass && dist>(plume?140:110) && ecologySelection.y==0) {
        const float keep=plume ? lerp(1,.46,smoothstep(140,540,dist)) : lerp(1,.16,smoothstep(110,560,dist));
        const uint h=ecologyHash(asuint(item.yaw)^asuint(item.hi.x)^asuint(item.lo.y*1024));
        if (float(h&65535u)/65536.0>keep) return;
        widthBoost=min(plume?2.15:1.85,rsqrt(keep));
    }
    VisiblePlant record=(VisiblePlant)0;
    record.index=thread.x;
    record.pad=asuint(widthBoost);
    record.sub=float4(0,0,0,1);
    const float windFade=grass ? (1-smoothstep(plume?55:38,plume?145:95,dist)) : (1-smoothstep(90,220,dist));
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
    if (visible) {
        ecologyEmitVisible(kinds, item.kind, d2, dist, life, solid, tree, range, record);

        // GPU Compute Shader sub-clump amplification into the shared fixed GPU compaction buffer:
        // zero extra CPU cost or tile streaming memory, and reused across every draw pass!
        if (ecologySelection.y == 0) {
            uint extraClumps = 0;
            if (carpet) {
                extraClumps = dist < 26.0 ? 2u : (dist < 56.0 ? 1u : 0u);
            } else if (plume) {
                extraClumps = dist < 58.0 ? 3u : (dist < 170.0 ? 1u : 0u);
            }
            const float2 baseWind = record.wind.xy;
            const float2 basePrevWind = record.previousWind.xy;
            const uint seedBase = ecologyHash(asuint(item.hi.x) ^ asuint(item.lo.z * 2048.0) ^ asuint(item.yaw * 4096.0));
            [unroll] for (uint s = 0; s < 3u; ++s) {
                if (s >= extraClumps) break;
                const float4 sub = ecologySubClump(seedBase, s, carpet, plume, dist);
                if (sub.w <= 0.0) continue;
                VisiblePlant child = record;
                child.sub = sub;
                child.wind = float3(rotateWind2(baseWind, sub.z), 0);
                child.previousWind = float3(rotateWind2(basePrevWind, sub.z), 0);
                ecologyEmitVisible(kinds, item.kind, d2, dist, life, solid, tree, range, child);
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

EcoSurface ecologyVS(PlantInput input,uint instanceId : SV_InstanceID) {
    const VisiblePlant record=ecologyVisible[primitiveBase+instanceId];
    const EcologyInstance item=ecologyInput[record.index];
    float3 baseRight,baseForward;
    ecologyFrame(item,baseRight,baseForward);
    const float3 subOffset=baseRight*record.sub.x+baseForward*record.sub.y;
    const float3 anchor=ecologyRelative(item)+subOffset;
    const float distance=length(anchor);
    float sy,cy;
    sincos(record.sub.z,sy,cy);
    const float3 right=baseRight*cy+baseForward*sy;
    const float3 forward=baseForward*cy-baseRight*sy;
    const float instScale=item.scale*(record.sub.w>0 ? record.sub.w : 1.0);
    float3 p=input.position, n=input.normal;
    const uint pivot=input.keys&65535;
    const bool grass=ecologyGrass(item.kind);
    const float wBoost=grass && record.pad!=0 ? asfloat(record.pad) : 1;
    p.xy*=wBoost;
    float3 old=p,dummy=input.normal;
    if (grass) {
        const bool hasWind = dot(record.wind.xy,record.wind.xy)>1e-10 || dot(record.previousWind.xy,record.previousWind.xy)>1e-10;
        const bool hasInteract = grassInteract.x>0.5 && grassInteract.w>0.5 && distance<grassInteract.y;
        if (hasWind || hasInteract) {
            const EcologyJoint blade=ecologyJoints[pivot];
            if (hasWind) {
                bendGrass(blade,record.wind.xy,p,n);
                bendGrass(blade,record.previousWind.xy,old,dummy);
            }
            if (hasInteract) {
                const float3 bladeRel=anchor+ecologyTransform(float3(blade.center.xy*wBoost,0)*instScale,right,forward,item.up);
                const float2 pushCur=grassInteractionPush(bladeRel,right,forward,item.up,distance,false);
                const float2 pushPrev=grassInteractionPush(bladeRel,right,forward,item.up,distance,true);
                partGrassBlade(blade,pushCur,p,n);
                partGrassBlade(blade,pushPrev,old,dummy);
            }
        }
    } else {
        bendPlant(pivot,record.wind,ecologyWind.x,p,n);
        bendPlant(pivot,record.previousWind,ecologyWind.y,old,dummy);
    }
    EcoSurface result;
    result.local=input.position*instScale;
    const float3 rel=anchor+ecologyTransform(p*instScale,right,forward,item.up);
    const float depth=dot(rel,cameraForward.xyz);
    result.clip=float4(dot(rel,cameraRight.xyz)*projection.x,dot(rel,cameraUp.xyz)*projection.y,projection.z,depth);
    result.clip.xy+=temporalJitter.xy*depth;
    result.farClip=projection.w-depth;
    result.normal=ecologyTransform(n,right,forward,item.up);
    const float effHeight=tsrDisplay.z>0.5 ? tsrDisplay.y : renderParams.y;
    const float pixelMeters=distance/(.5*effHeight*projection.y);
    const float filter=grass?lerp(.14,.72,smoothstep(.015,.11,pixelMeters)):smoothstep(.011,.13,pixelMeters)*.35;
    const float windMag=grass ? length(record.wind.xy) : 0;
    const float sheen=grass ? lerp(.74, 1.32, smoothstep(.08, 1.25, windMag)) : 1;
    const bool solidLeaf=grass || ((item.kind>=5 && item.kind<=8 || ecologyTree(item.kind)) && input.keys>>16==0);
    const bool rock=item.kind>=12 && item.kind<=14;
    result.identity = rock || ecologyTree(item.kind) ? ecologyPixelTag | record.index : 0;
    const uint climate=rock?uint(item.shade):0;
    const float3 substrate=float3(climate&255u,(climate>>8)&255u,(climate>>16)&255u)/255;
    const float colony=item.kind<5 && item.shade>=65536?float((uint(item.shade)>>8)&255u)/255:0;
    const float3 undertone=lerp(float3(1,1,1),float3(1.26,.98,.74),colony);
    const bool snowyPine=item.kind==11u && item.shade>=131072;
    const float tone=grass || snowyPine?ecologyHerbTone(item.shade):item.shade;
    // Deep shadowed canopy base -> sunlit blade crests & luminous silvergrass plumes
    const float rootTone=grass?lerp(.13,1.14,pow(saturate((input.position.z+.05)/.94),1.6)):1;
    result.material=rock?float4(substrate,251.0/255):
        float4(input.color.rgb*undertone*(lerp(tone,.98,filter*.59)*sheen*rootTone),solidLeaf ? 252.0/255 : input.color.a);
    if (snowyPine && input.color.a<253.0/255) {
        const float sheltered=smoothstep(.24,.66,n.z+.34*ecologyNoise(input.position,item.yaw));
        result.material.rgb=lerp(result.material.rgb,float3(.77,.84,.91),sheltered*.91);
    }
    const float3 oldRelative=(anchor+eyeDeltaLo.xyz)+eyeDeltaHi.xyz+ecologyTransform(old*instScale,right,forward,item.up);
    result.previous=previousClip(oldRelative);
    const PlantRanges range=ecologyRanges(item.kind,item.shade);
    const float nearWeight=primitiveCount>=2?(ecologyTree(item.kind)?1-smoothstep(560,760,distance):1):1-smoothstep(range.nearBand.x,range.nearBand.y,distance);
    result.blend=float4(ecologyLife(item)*(1-smoothstep(range.cutoff*(grass?.78:.73),range.cutoff,distance)),
                        nearWeight,1-smoothstep(range.farBand.x,range.farBand.y,distance),item.yaw+record.sub.z);
    if (ecologySelection.y!=0) {
        result.blend.x=ecologyLife(item);
        result.blend.y=ecologySelection.y==2?0:1;
        result.blend.z=ecologySelection.y==3?0:1;
    }
    result.uv=input.uv;
    result.surface=input.keys>>16;
    result.tier=primitiveCount;
    float rockHeight=item.kind==14?.95:item.kind==12?.29:.19;
    result.leafFilter=float4(item.up,rock?rockHeight*instScale:grass?-1-filter:filter);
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
    const float rough=grass ? lerp(.54, .82, filter) : (foliage ? lerp(pbr.b, 0.88, filter * 0.55) : pbr.b);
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
