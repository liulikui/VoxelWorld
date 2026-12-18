StructuredBuffer<EcologyInstance> ecologyInput : register(t34);
StructuredBuffer<VisiblePlant> ecologyVisible : register(t35);
StructuredBuffer<EcologyJoint> ecologyJoints : register(t37);
ByteAddressBuffer ecologyPoseCache : register(t48);
RWByteAddressBuffer ecologyArgs : register(u1);
RWStructuredBuffer<VisiblePlant> ecologyCompact : register(u2);
RWByteAddressBuffer ecologyPoseWork : register(u4);

// Keep these limits in sync with the allocations in dx12_renderer.cpp.
static const uint ecologyPoseJobs = 8192;
static const uint ecologyPoseJobBytes = 32;
static const uint ecologyPoseBytes = 12 * 1024 * 1024;
static const uint noGrassPush = 0xffffffffu;

uint ecologyDispatchOffset() { return (uint)ecologyParams.w * 12u * 32u; }

bool grassFieldOverlaps(float2 at,float reach) {
    if (any(at+reach<grassFieldBounds.xy) || any(at-reach>grassFieldBounds.zw)) return false;
    // The field upload ends with 32 row masks. Each marked tile includes
    // the support of the bilinear samples from both actor positions.
    const float extent=grassField.y;
    const int2 lo=int2(clamp(floor((at-reach+extent)*(16/extent)),0,31));
    const int2 hi=int2(clamp(floor((at+reach+extent)*(16/extent)),0,31));
    const uint columns=(0xffffffffu<<lo.x) & (0xffffffffu>>(31-hi.x));
    [loop] for (int row=lo.y;row<=hi.y;++row) {
        const uint4 rows=asuint(grassFieldNodes[GRASS_FIELD_CELLS*GRASS_FIELD_CELLS+uint(row)/4]);
        if (rows[uint(row)&3]&columns) return true;
    }
    return false;
}

uint2 reserveEcologyPose(EcologyInstance item, VisiblePlant plant, uint tier) {
    if (!ecologySelection.z || tier>=3u) return 0;
    const bool grass=ecologyGrass(item.kind);
    if (grass && (grassInteract.w<.5 || grassField.x<.5)) return 0;
    if (!grass && all(plant.wind==0) && all(plant.previousWind==0)) return 0;
    const uint args=ecologyDispatchOffset();
    const uint3 range=ecologyArgs.Load3(args+16+(tier*(uint)ecologyParams.w+item.kind)*16);
    if (!range.y) return 0;
    if (grass) {
        float3 right,forward;
        ecologyFrame(item,right,forward);
        const float3 anchor=ecologyRelative(item)+right*plant.sub.x+forward*plant.sub.y;
        if (dot(anchor,anchor)>=grassInteract.y*grassInteract.y) return uint2(noGrassPush,0);
        const float3 fieldForward=grassFieldForward();
        const float2 at=float2(dot(anchor,cameraRight.xyz),dot(anchor,fieldForward));
        const float reach=asfloat(range.z)*item.scale*plant.sub.w*asfloat(plant.pad)+.001;
        if (!grassFieldOverlaps(at,reach)) return uint2(noGrassPush,0);
    }
    uint job;
    ecologyArgs.InterlockedAdd(args,1,job);
    if (job>=ecologyPoseJobs) {
        ecologyArgs.InterlockedMin(args,ecologyPoseJobs);
        return 0;
    }
    uint firstByte;
    const uint bytes=range.y*(grass ? 16u : 64u);
    ecologyArgs.InterlockedAdd(args+12,bytes,firstByte);
    const uint queueOffset=job*ecologyPoseJobBytes;
    if (firstByte+bytes>ecologyPoseBytes) {
        ecologyPoseWork.Store4(queueOffset,uint4(0,0,0,0));
        return 0;
    }
    const uint poseOffset=ecologyPoseJobs*ecologyPoseJobBytes+firstByte;
    ecologyPoseWork.Store4(queueOffset,uint4(plant.index,range.x,range.y,poseOffset));
    ecologyPoseWork.Store4(queueOffset+16,grass ? uint4(asuint(plant.sub.xyz),asuint(plant.sub.w*asfloat(plant.pad))) :
                            asuint(float4(plant.wind,plant.previousWind)));
    return uint2(poseOffset,range.x);
}

void ecologyAppend(uint command, uint tier, EcologyInstance item, VisiblePlant input, uint2 tier2Pose) {
    const uint kinds=(uint)ecologyParams.w;
    const uint cap=ecologyArgs.Load((12u*kinds)*28u+4u*command);
    if (!cap) return;
    const uint offset=28u*command;
    uint index;
    ecologyArgs.InterlockedAdd(offset+12,1,index);
    if (index<cap) {
        const uint2 pose=tier==2 && tier2Pose.x!=0 ? tier2Pose : reserveEcologyPose(item,input,tier);
        input.pose=pose.x;
        input.pivotFirst=pose.y;
        ecologyCompact[ecologyArgs.Load(offset)+index]=input;
    } else ecologyArgs.InterlockedMin(offset+12,cap);
}

void ecologyEmitVisible(uint kinds, EcologyInstance item, float d2, float dist, float life, bool solid, bool tree,
                        PlantRanges range, VisiblePlant record, uint2 tier2Pose) {
    const uint kind=item.kind;
    if (ecologySelection.y!=0) {
        const uint tier=ecologySelection.y-1;
        ecologyAppend(((life>=.9999?0u:4u)+tier)*kinds+kind,tier,item,record,tier2Pose);
        return;
    }
    if (d2<range.nearBand.y*range.nearBand.y)
        ecologyAppend((solid && dist<=range.nearBand.x ? 0u : 4u)*kinds+kind,0,item,record,tier2Pose);
    if (d2>range.nearBand.x*range.nearBand.x && d2<range.farBand.y*range.farBand.y)
        ecologyAppend((solid && dist>=range.nearBand.y && dist<=range.farBand.x ? 1u : 5u)*kinds+kind,1,item,record,tier2Pose);
    if (d2>range.farBand.x*range.farBand.x) {
        if (tree) {
            if (dist<760) ecologyAppend((solid && dist>=range.farBand.y && dist<=560 ? 2u : 6u)*kinds+kind,2,item,record,tier2Pose);
            if (dist>560) ecologyAppend((solid && dist>=760 ? 3u : 7u)*kinds+kind,3,item,record,tier2Pose);
        } else {
            ecologyAppend((solid && dist>=range.farBand.y ? 2u : 6u)*kinds+kind,2,item,record,tier2Pose);
        }
    }
}

[numthreads(128,1,1)]
void ecologyCullCS(uint3 thread : SV_DispatchThreadID) {
    if (thread.x >= (uint)ecologyParams.z) return;
    const EcologyInstance item=ecologyInput[thread.x];
    const float life=ecologyLife(item);
    if (life<=.001) return;
    const bool distantPine=ecologyDistantPine(item.kind,item.shade);
    const PlantRanges range=ecologyRanges(item.kind,item.shade);
    const float cutoff=distantPine?distantPineCutoff:range.cutoff;
    const float3 rough=item.hi-cameraEyeHi.xyz;
    if (dot(rough,rough)>(cutoff+2)*(cutoff+2)) return;
    const float3 rel=ecologyRelative(item);
    const float d2=dot(rel,rel);
    if (d2>cutoff*cutoff || (distantPine && d2<distantPineNear.x*distantPineNear.x)) return;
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
    if (distantPine) {
        const bool full=life>=.9999 && dist>=distantPineNear.y && dist<.85*distantPineCutoff;
        ecologyAppend((full?3u:7u)*(uint)ecologyParams.w+item.kind,3,item,record,0);
        return;
    }
    const float windFade=grass ? (1-smoothstep(plume?55:38,plume?145:95,dist)) : (1-smoothstep(90,220,dist));
    if ((item.kind<12 || item.kind>=15) && ecologyWind.z>0 && windFade>.001) {
        float3 right,forward;
        ecologyFrame(item,right,forward);
        const float3 radial=normalize(item.hi+item.lo);
        if (grass) {
            const float3 flow=meadowFlow(radial,rel,ecologyWind.x);
            const float3 oldFlow=meadowFlow(radial,rel,ecologyWind.y);
            record.wind=float2(dot(flow,right),dot(flow,forward))*windFade;
            record.previousWind=float2(dot(oldFlow,right),dot(oldFlow,forward))*windFade;
        } else {
            record.wind=planetaryWind(item,radial,ecologyWind.x,right,forward).xy*windFade;
            record.previousWind=planetaryWind(item,radial,ecologyWind.y,right,forward).xy*windFade;
        }
    }
    const uint kinds=(uint)ecologyParams.w;
    const bool solid=life>=.9999 && dist<=range.cutoff*(grass?.78:.73);
    const bool shadowsNear=casts && dist<=76;
    const bool shadowsFar=casts && (tree || item.kind==14);
    // CSM draws the tier-2 mesh. Reuse its pose when the color draw uses
    // that tier too, including either dither phase and both shadow cascades.
    uint2 tier2Pose=0;
    if (shadowsNear || shadowsFar) tier2Pose=reserveEcologyPose(item,record,2);
    if (visible) {
        ecologyEmitVisible(kinds,item,d2,dist,life,solid,tree,range,record,tier2Pose);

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
                child.wind = rotateWind2(baseWind, sub.z);
                child.previousWind = rotateWind2(basePrevWind, sub.z);
                ecologyEmitVisible(kinds,item,d2,dist,life,solid,tree,range,child,0);
            }
        }
    }
    if (shadowsNear) ecologyAppend((life>=.9999 ? 8u : 9u)*kinds+item.kind,2,item,record,tier2Pose);
    if (shadowsFar) ecologyAppend((life>=.9999 && dist<=125 ? 10u : 11u)*kinds+item.kind,2,item,record,tier2Pose);
}

float3 ecologyRotateQuat(float4 q,float3 v) {
    const float3 twice=2*cross(q.xyz,v);
    return v+q.w*twice+cross(q.xyz,twice);
}

void writeEcologyJointPose(uint pivot,float2 wind,float time,uint address) {
    float4 rotation=float4(0,0,0,1);
    float3 translation=0;
    const float force=length(wind);
    if (force>=.00001) {
        const float3 axis=float3(-wind.y,wind.x,0)/force;
        [loop] for (uint depth=0;depth<4 && pivot!=0;++depth) {
            const EcologyJoint joint=ecologyJoints[pivot];
            const float speed=joint.level==1 ? .83 : joint.level==2 ? 1.61 : joint.level==3 ? 3.8 : 7.9;
            const float wiggle=sin(joint.phase+time*speed)*joint.flutter;
            const float3 bentAxis=normalize(axis+float3(axis.y,-axis.x,.35)*wiggle);
            float s,c;
            sincos(.5*force*joint.response*(.76+wiggle+.13*sin(time*2.04+joint.phase)),s,c);
            const float4 q=float4(bentAxis*s,c);
            translation=joint.center+ecologyRotateQuat(q,translation-joint.center);
            rotation=float4(q.w*rotation.xyz+rotation.w*q.xyz+cross(q.xyz,rotation.xyz),
                            q.w*rotation.w-dot(q.xyz,rotation.xyz));
            pivot=joint.parent;
        }
    }
    ecologyPoseWork.Store4(address,asuint(rotation));
    ecologyPoseWork.Store3(address+16,asuint(translation));
}

[numthreads(32,1,1)]
void ecologyDeformCS(uint3 group : SV_GroupID,uint lane : SV_GroupIndex) {
    const uint offset=group.x*ecologyPoseJobBytes;
    const uint4 job=ecologyPoseWork.Load4(offset);
    if (!job.z) return;
    const EcologyInstance item=ecologyInput[job.x];
    const uint4 data=ecologyPoseWork.Load4(offset+16);
    if (ecologyGrass(item.kind)) {
        const float3 sub=asfloat(data.xyz);
        float3 baseRight,baseForward;
        ecologyFrame(item,baseRight,baseForward);
        const float3 anchor=ecologyRelative(item)+baseRight*sub.x+baseForward*sub.y;
        float sy,cy;
        sincos(sub.z,sy,cy);
        const float3 right=baseRight*cy+baseForward*sy,forward=baseForward*cy-baseRight*sy;
        const float scale=item.scale*asfloat(data.w);
        // The scale factor and width boost both affect the blade root.
        const float3 fieldForward=grassFieldForward();
        const float weight=1-smoothstep(grassInteract.y*.78,grassInteract.y,length(anchor));
        const float fade=weight>.001 && dot(fieldForward,fieldForward)>=.5 ? weight*grassInteract.z : 0;
        const float2 fieldX=float2(dot(cameraRight.xyz,right),dot(cameraRight.xyz,forward));
        const float2 fieldY=float2(dot(fieldForward,right),dot(fieldForward,forward));
        [loop] for (uint p=lane;p<job.z;p+=32) {
            const float2 root=ecologyJoints[job.y+p].center.xy*scale;
            const float3 blade=anchor+right*root.x+forward*root.y;
            const float4 push=grassFieldSample(blade,fieldForward);
            const float4 bend=float4(fieldX*push.x+fieldY*push.y,fieldX*push.z+fieldY*push.w)*fade;
            ecologyPoseWork.Store4(job.w+16*p,asuint(bend));
        }
    } else {
        [loop] for (uint p=lane;p<job.z;p+=32) {
            writeEcologyJointPose(job.y+p,asfloat(data.xy),ecologyWind.x,job.w+64*p);
            writeEcologyJointPose(job.y+p,asfloat(data.zw),ecologyWind.y,job.w+64*p+32);
        }
    }
}

void applyEcologyJointPose(uint address,inout float3 p,inout float3 n) {
    const float4 q=asfloat(ecologyPoseCache.Load4(address));
    p=ecologyRotateQuat(q,p)+asfloat(ecologyPoseCache.Load3(address+16));
    n=ecologyRotateQuat(q,n);
}
