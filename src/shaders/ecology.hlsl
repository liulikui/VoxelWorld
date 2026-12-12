// Compact the camera-visible instances into separate near and far ranges.
// A third range is shared by the two near shadow cascades.
struct EcologyInstance {
    float3 hi; float scale;
    float3 lo; float yaw;
    float3 up; float shade;
    float transition, fromVisibility, toVisibility; uint kind;
};
StructuredBuffer<EcologyInstance> ecologyInput : register(t34);
StructuredBuffer<uint> ecologyVisible : register(t35);
RWByteAddressBuffer ecologyArgs : register(u1);
RWStructuredBuffer<uint> ecologyCompact : register(u2);

float3 ecologyRelative(EcologyInstance instance) {
    DF3 d = df3Sub(df3(instance.hi, instance.lo), df3(cameraEyeHi.xyz, cameraEyeLo.xyz));
    return d.hi + d.lo;
}
float ecologyLife(EcologyInstance instance) {
    float t = smoothstep(0, ecologyParams.y, ecologyParams.x - instance.transition);
    return lerp(instance.fromVisibility, instance.toVisibility, t);
}
float3 ecologyRanges(uint kind) {
    if (kind < 2) return float3(23, 42, 118);
    if (kind < 5) return float3(40, 72, 218);
    if (kind < 7) return float3(106, 169, 372);
    return float3(38, 69, 205);
}
float ecologyDistanceFade(float distance, float cutoff) {
    return 1 - smoothstep(cutoff * 0.70, cutoff, distance);
}
void ecologyAppend(uint command, uint inputIndex) {
    // Two root constants followed by D3D12_DRAW_ARGUMENTS, stride 24.
    const uint offset = 24 * command;
    uint index;
    ecologyArgs.InterlockedAdd(offset + 12, 1, index);
    ecologyCompact[ecologyArgs.Load(offset) + index] = inputIndex;
}

[numthreads(128,1,1)]
void ecologyCullCS(uint3 thread : SV_DispatchThreadID) {
    if (thread.x >= (uint)ecologyParams.z) return;
    EcologyInstance item = ecologyInput[thread.x];
    if (ecologyLife(item) <= 0.001) return;
    const float3 range = ecologyRanges(item.kind);
    // Earth-scale high-part rounding is sub-meter here. Reject distant
    // invoker populations before using the compensated subtraction.
    const float3 rough = item.hi - cameraEyeHi.xyz;
    if (dot(rough, rough) > (range.z + 2) * (range.z + 2)) return;
    const float3 rel = ecologyRelative(item);
    const float distanceSquared = dot(rel, rel);
    if (distanceSquared > range.z * range.z) return;
    const bool tree = item.kind == 5 || item.kind == 6;
    const float radius = item.scale * (tree ? 5.7 : 1.6);
    const float3 center = rel + item.up * (tree ? item.scale * 4.45 : item.scale * 0.48);
    const float depth = dot(center, cameraForward.xyz);
    const float x = dot(center, cameraRight.xyz) * projection.x;
    const float y = dot(center, cameraUp.xyz) * projection.y;
    const bool visible = depth >= projection.z - radius && depth <= projection.w + radius &&
        abs(x) <= depth + radius * (1 + projection.x) &&
        abs(y) <= depth + radius * (1 + projection.y);
    const uint kinds = (uint)ecologyParams.w;
    if (visible) {
        if (distanceSquared < range.y * range.y) ecologyAppend(item.kind, thread.x);
        if (distanceSquared > range.x * range.x) ecologyAppend(kinds + item.kind, thread.x);
    }
    if (shadowSettings.x > 0 && item.kind >= 2 && distanceSquared < 138 * 138)
        ecologyAppend(2 * kinds + item.kind, thread.x);
}

struct EcoSurface {
    float4 clip : SV_Position;
    float3 normal : NORMAL;
    float4 material : COLOR;
    float4 previous : TEXCOORD0;
    float3 local : TEXCOORD1;
    nointerpolation float4 fade : TEXCOORD2; // residency, spatial fade, near weight, seed
    float farClip : SV_ClipDistance0;
};

void ecologyFrame(EcologyInstance item, out float3 right, out float3 forward) {
    const float3 tangent = normalize(cross(abs(item.up.z) < .9 ? float3(0,0,1) : float3(0,1,0), item.up));
    const float3 across = cross(item.up, tangent);
    float s,c;
    sincos(item.yaw, s, c);
    right = tangent * c + across * s;
    forward = across * c - tangent * s;
}

float3 ecologyTransform(float3 v, float3 x, float3 y, float3 z) {
    return v.x*x + v.y*y + v.z*z;
}

float ecologyNoise(float3 p, float seed) {
    const uint3 cell = asuint(int3(floor(p * 9.7)));
    uint h = (cell.x * 0x8da6b343u) ^ (cell.y * 0xd8163841u) ^ (cell.z * 0xcb1ab31fu) ^ asuint(seed);
    h ^= h >> 16; h *= 0x7feb352du; h ^= h >> 15; h *= 0x846ca68bu; h ^= h >> 16;
    return float(h & 65535u) / 65536.0;
}

EcoSurface ecologyVS(float3 hi : POSITION0, float3 lo : POSITION1, float3 normal : NORMAL, float4 material : COLOR,
                     uint instanceId : SV_InstanceID) {
    const EcologyInstance item = ecologyInput[ecologyVisible[primitiveBase + instanceId]];
    const float3 anchor = ecologyRelative(item);
    const float distance = length(anchor);
    float3 right, forward;
    ecologyFrame(item, right, forward);
    EcoSurface result;
    result.local = (hi + lo) * item.scale;
    const float3 rel = anchor + ecologyTransform(result.local, right, forward, item.up);
    const float depth = dot(rel, cameraForward.xyz);
    result.clip = float4(dot(rel, cameraRight.xyz) * projection.x, dot(rel, cameraUp.xyz) * projection.y, projection.z, depth);
    result.clip.xy += temporalJitter.xy * depth;
    result.farClip = projection.w - depth;
    result.normal = ecologyTransform(normal, right, forward, item.up);
    result.material = float4(material.rgb * item.shade, material.a);
    result.previous = previousClip((rel + eyeDeltaLo.xyz) + eyeDeltaHi.xyz);
    const float3 range = ecologyRanges(item.kind);
    result.fade = float4(ecologyLife(item), ecologyDistanceFade(distance, range.z),
                         1 - smoothstep(range.x, range.y, distance), item.yaw);
    return result;
}

GBuffer ecologyPS(EcoSurface input) {
    clip(input.fade.x * input.fade.y - ecologyNoise(input.local, input.fade.w));
    const float lod = ecologyNoise(input.local + float3(2.1,9.1,.21), input.fade.w);
    clip(primitiveCount == 0 ? input.fade.z - lod : lod - input.fade.z);
    GBuffer result;
    result.albedo = input.material;
    result.normal = float4(normalize(input.normal), 0.70);
    result.motion = float4(clipUv(input.previous), input.previous.z > .5 ? input.previous.w : -1, 254);
    result.primitiveRecord = 0;
    return result;
}

struct EcoShadow {
    float4 clip : SV_Position;
    float3 local : TEXCOORD0;
    nointerpolation float2 fade : TEXCOORD1;
};
EcoShadow ecologyShadowVS(float3 hi : POSITION0, float3 lo : POSITION1, uint instanceId : SV_InstanceID) {
    const EcologyInstance item = ecologyInput[ecologyVisible[primitiveBase + instanceId]];
    float3 right, forward;
    ecologyFrame(item, right, forward);
    EcoShadow result;
    result.local = (hi + lo) * item.scale;
    const float3 anchor = ecologyRelative(item);
    const float4 rel = float4(anchor + ecologyTransform(result.local, right, forward, item.up), 1);
    const uint first = cascadeIndex * 3;
    result.clip = float4(dot(shadowRows[first], rel), dot(shadowRows[first+1], rel), dot(shadowRows[first+2], rel), 1);
    result.fade = float2(ecologyLife(item) * (1 - smoothstep(96, 138, length(anchor))), item.yaw);
    return result;
}
void ecologyShadowPS(EcoShadow input) {
    clip(input.fade.x - ecologyNoise(input.local, input.fade.y));
}
