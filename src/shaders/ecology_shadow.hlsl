struct EcoShadow {
    float4 clip : SV_Position;
    float3 local : TEXCOORD0;
    nointerpolation float2 fade : TEXCOORD1;
};
EcoShadow ecologyShadowVS(PlantInput input,uint instanceId : SV_InstanceID) {
    const VisiblePlant record=ecologyVisible[primitiveBase+instanceId];
    const EcologyInstance item=ecologyInput[record.index];
    float3 right,forward;
    ecologyFrame(item,right,forward);
    float3 p=input.position,n=input.normal;
    const uint pivot=input.keys&65535;
    if (record.pose!=0 && pivot!=0) applyEcologyJointPose(record.pose+64*(pivot-record.pivotFirst),p,n);
    else bendPlant(pivot,record.wind,ecologyWind.x,p,n);
    EcoShadow result;
    result.local=input.position*item.scale;
    const float3 anchor=ecologyRelative(item);
    const float4 rel=float4(anchor+ecologyTransform(p*item.scale,right,forward,item.up),1);
    const uint first=cascadeIndex*3;
    result.clip=float4(dot(shadowRows[first],rel),dot(shadowRows[first+1],rel),dot(shadowRows[first+2],rel),1);
    const float fadeOut=smoothstep(125,190,length(anchor));
    result.fade=float2(ecologyLife(item)*(1-fadeOut),item.yaw);
    return result;
}
void ecologyShadowPS(EcoShadow input) {
    clip(input.fade.x-ecologyNoise(input.local,input.fade.y));
}
