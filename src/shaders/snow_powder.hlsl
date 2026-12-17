struct SnowPowderPixel {
    float4 clip : SV_Position;
    float3 shape : TEXCOORD;
    float4 tint : COLOR;
};

SnowPowderPixel snowPowderVS(float3 hi : POSITION0, float3 lo : POSITION1, float3 shape : NORMAL, float4 tint : COLOR) {
    DF3 translated=df3Sub(df3(hi,lo),df3(cameraEyeHi.xyz,cameraEyeLo.xyz));
    float3 relative=translated.hi+translated.lo;
    float viewDepth=dot(relative,cameraForward.xyz);
    SnowPowderPixel result;
    result.clip=float4(dot(relative,cameraRight.xyz)*projection.x,dot(relative,cameraUp.xyz)*projection.y,
                       projection.z,viewDepth);
    result.clip.xy+=temporalJitter.xy*viewDepth;
    result.shape=shape;
    result.tint=tint;
    return result;
}

float4 snowPowderPS(SnowPowderPixel input) : SV_Target {
    float radius=length(input.shape.xy);
    float ageNoise=input.shape.z;
    bool dust=ageNoise>0;
    float edge=1-smoothstep(dust ? .22 : .44,1,radius);
    float grain=.72+.28*sin(dot(input.shape.xy,float2(5.7,8.1))+ageNoise*13
                          +.72*sin(dot(input.shape.xy,float2(7.4,-5.8))));
    float surface=gDepth.Load(int3(int2(input.clip.xy),0));
    float softDepth=surface>0 ? saturate((projection.z/surface-1/input.clip.w)/(dust ? .11 : .033)) : 1;
    float opacity=input.tint.a*edge*(dust ? grain*edge : 1)*softDepth;
    return float4(input.tint.rgb*opacity,opacity);
}
