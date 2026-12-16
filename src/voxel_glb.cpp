#include "voxel_glb.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <functional>
#include <map>
#include <string>
#include <unordered_map>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <wincodec.h>
#include <wrl/client.h>
#pragma comment(lib, "windowscodecs.lib")
#endif

namespace voxel {
namespace {

constexpr std::uint32_t kGlbMagic = 0x46546C67u;   // "glTF"
constexpr std::uint32_t kChunkJson = 0x4E4F534Au;  // "JSON"
constexpr std::uint32_t kChunkBin = 0x004E4942u;   // "BIN\0"
constexpr std::uint32_t kFurMaterialCode = 250u;

// ============================================================================
// Compact Self-Contained JSON Parser for glTF 2.0
// ============================================================================
struct JsonVal {
    enum class Type { Null, Bool, Number, String, Array, Object } type{Type::Null};
    bool b{};
    double num{};
    std::string str;
    std::vector<JsonVal> arr;
    std::map<std::string, JsonVal> obj;

    bool isNull() const { return type == Type::Null; }
    bool isObj() const { return type == Type::Object; }
    bool isArr() const { return type == Type::Array; }

    const JsonVal* get(const std::string& key) const {
        if (type != Type::Object) return nullptr;
        auto it = obj.find(key);
        return it == obj.end() ? nullptr : &it->second;
    }
    int getInt(const std::string& key, int def = -1) const {
        const auto* v = get(key);
        return (v && v->type == Type::Number) ? int(std::llround(v->num)) : def;
    }
    double getDouble(const std::string& key, double def = 0.0) const {
        const auto* v = get(key);
        return (v && v->type == Type::Number) ? v->num : def;
    }
    std::string getStr(const std::string& key, const std::string& def = {}) const {
        const auto* v = get(key);
        return (v && v->type == Type::String) ? v->str : def;
    }
};

struct JsonParser {
    const char* s{};
    std::size_t len{};
    std::size_t pos{};

    void skipWs() {
        while (pos < len && (s[pos] == ' ' || s[pos] == '\t' || s[pos] == '\n' || s[pos] == '\r')) ++pos;
    }
    bool parse(JsonVal& out) {
        skipWs();
        if (pos >= len) return false;
        const char c = s[pos];
        if (c == '{') return parseObj(out);
        if (c == '[') return parseArr(out);
        if (c == '"') return parseStr(out);
        if (c == 't' && pos + 4 <= len && std::memcmp(s + pos, "true", 4) == 0) {
            pos += 4; out.type = JsonVal::Type::Bool; out.b = true; return true;
        }
        if (c == 'f' && pos + 5 <= len && std::memcmp(s + pos, "false", 5) == 0) {
            pos += 5; out.type = JsonVal::Type::Bool; out.b = false; return true;
        }
        if (c == 'n' && pos + 4 <= len && std::memcmp(s + pos, "null", 4) == 0) {
            pos += 4; out.type = JsonVal::Type::Null; return true;
        }
        return parseNum(out);
    }
    bool parseStr(JsonVal& out) {
        if (s[pos++] != '"') return false;
        out.type = JsonVal::Type::String;
        out.str.clear();
        while (pos < len) {
            char c = s[pos++];
            if (c == '"') return true;
            if (c == '\\' && pos < len) {
                char e = s[pos++];
                switch (e) {
                    case '"': out.str.push_back('"'); break;
                    case '\\': out.str.push_back('\\'); break;
                    case '/': out.str.push_back('/'); break;
                    case 'b': out.str.push_back('\b'); break;
                    case 'f': out.str.push_back('\f'); break;
                    case 'n': out.str.push_back('\n'); break;
                    case 'r': out.str.push_back('\r'); break;
                    case 't': out.str.push_back('\t'); break;
                    case 'u': if (pos + 4 <= len) pos += 4; out.str.push_back('?'); break;
                    default: out.str.push_back(e); break;
                }
            } else {
                out.str.push_back(c);
            }
        }
        return false;
    }
    bool parseNum(JsonVal& out) {
        char* endPtr = nullptr;
        out.num = std::strtod(s + pos, &endPtr);
        if (endPtr == s + pos) return false;
        pos = std::size_t(endPtr - s);
        out.type = JsonVal::Type::Number;
        return true;
    }
    bool parseArr(JsonVal& out) {
        ++pos; // '['
        out.type = JsonVal::Type::Array;
        out.arr.clear();
        skipWs();
        if (pos < len && s[pos] == ']') { ++pos; return true; }
        while (pos < len) {
            JsonVal elem;
            if (!parse(elem)) return false;
            out.arr.push_back(std::move(elem));
            skipWs();
            if (pos < len && s[pos] == ',') { ++pos; continue; }
            if (pos < len && s[pos] == ']') { ++pos; return true; }
            return false;
        }
        return false;
    }
    bool parseObj(JsonVal& out) {
        ++pos; // '{'
        out.type = JsonVal::Type::Object;
        out.obj.clear();
        skipWs();
        if (pos < len && s[pos] == '}') { ++pos; return true; }
        while (pos < len) {
            skipWs();
            JsonVal key;
            if (!parseStr(key)) return false;
            skipWs();
            if (pos >= len || s[pos++] != ':') return false;
            JsonVal val;
            if (!parse(val)) return false;
            out.obj.emplace(std::move(key.str), std::move(val));
            skipWs();
            if (pos < len && s[pos] == ',') { ++pos; continue; }
            if (pos < len && s[pos] == '}') { ++pos; return true; }
            return false;
        }
        return false;
    }
};

// ============================================================================
// Embedded Texture Decoding (Windows WIC -> RGBA8)
// ============================================================================
struct DecodedImage {
    int width{};
    int height{};
    std::vector<std::uint8_t> rgba;

    Vec sampleLinear(double u, double v) const {
        if (width <= 0 || height <= 0 || rgba.empty()) return {0.7, 0.7, 0.7};
        u = u - std::floor(u);
        v = v - std::floor(v);
        const int x = std::clamp(int(u * width), 0, width - 1);
        const int y = std::clamp(int(v * height), 0, height - 1);
        const std::size_t off = (std::size_t(y) * std::size_t(width) + std::size_t(x)) * 4;
        auto toLin = [](std::uint8_t c) {
            const double s = double(c) / 255.0;
            return std::pow(s, 2.2);
        };
        return {toLin(rgba[off]), toLin(rgba[off + 1]), toLin(rgba[off + 2])};
    }
};

bool decodeImageBytes(const std::uint8_t* data, std::size_t size, DecodedImage& out) {
#ifdef _WIN32
    if (!data || size == 0) return false;
    // Use STA to stay compatible with Win32 UI threads; RPC_E_CHANGED_MODE means COM is already initialized.
    const HRESULT hrInit = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
    const bool didInit = (hrInit == S_OK || hrInit == S_FALSE);
    bool ok = false;
    {
        Microsoft::WRL::ComPtr<IWICImagingFactory> factory;
        if (SUCCEEDED(CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER,
                                       IID_PPV_ARGS(&factory)))) {
            Microsoft::WRL::ComPtr<IWICStream> stream;
            if (SUCCEEDED(factory->CreateStream(&stream)) &&
                SUCCEEDED(stream->InitializeFromMemory(const_cast<BYTE*>(data), DWORD(size)))) {
                Microsoft::WRL::ComPtr<IWICBitmapDecoder> decoder;
                Microsoft::WRL::ComPtr<IWICBitmapFrameDecode> frame;
                Microsoft::WRL::ComPtr<IWICFormatConverter> conv;
                if (SUCCEEDED(factory->CreateDecoderFromStream(stream.Get(), nullptr, WICDecodeMetadataCacheOnDemand, &decoder)) &&
                    SUCCEEDED(decoder->GetFrame(0, &frame)) &&
                    SUCCEEDED(factory->CreateFormatConverter(&conv)) &&
                    SUCCEEDED(conv->Initialize(frame.Get(), GUID_WICPixelFormat32bppRGBA,
                                               WICBitmapDitherTypeNone, nullptr, 0.0, WICBitmapPaletteTypeCustom))) {
                    UINT w = 0, h = 0;
                    if (SUCCEEDED(conv->GetSize(&w, &h)) && w > 0 && h > 0) {
                        out.width = int(w);
                        out.height = int(h);
                        out.rgba.resize(std::size_t(w) * std::size_t(h) * 4);
                        ok = SUCCEEDED(conv->CopyPixels(nullptr, w * 4, UINT(out.rgba.size()), out.rgba.data()));
                    }
                }
            }
        }
    }
    if (didInit) CoUninitialize();
    return ok;
#else
    (void)data; (void)size; (void)out;
    return false;
#endif
}

// ============================================================================
// glTF Accessor Helpers
// ============================================================================
struct AccessorView {
    const std::uint8_t* data{};
    std::size_t count{};
    std::size_t stride{};
    int componentType{}; // 5120=i8, 5121=u8, 5122=i16, 5123=u16, 5125=u32, 5126=f32
    int numComponents{};
    bool normalized{};

    double readScalar(std::size_t elem, int comp) const {
        const std::uint8_t* p = data + elem * stride;
        switch (componentType) {
            case 5126: { float v; std::memcpy(&v, p + comp * 4, 4); return double(v); }
            case 5123: { std::uint16_t v; std::memcpy(&v, p + comp * 2, 2); return normalized ? double(v) / 65535.0 : double(v); }
            case 5121: { std::uint8_t v = p[comp]; return normalized ? double(v) / 255.0 : double(v); }
            case 5125: { std::uint32_t v; std::memcpy(&v, p + comp * 4, 4); return double(v); }
            case 5122: { std::int16_t v; std::memcpy(&v, p + comp * 2, 2); return normalized ? std::max(-1.0, double(v) / 32767.0) : double(v); }
            case 5120: { std::int8_t v = std::int8_t(p[comp]); return normalized ? std::max(-1.0, double(v) / 127.0) : double(v); }
            default: return 0.0;
        }
    }
};

int typeComponents(const std::string& t) {
    if (t == "SCALAR") return 1;
    if (t == "VEC2") return 2;
    if (t == "VEC3") return 3;
    if (t == "VEC4") return 4;
    if (t == "MAT4") return 16;
    return 0;
}

std::size_t componentBytes(int ct) {
    switch (ct) {
        case 5120: case 5121: return 1;
        case 5122: case 5123: return 2;
        case 5125: case 5126: return 4;
        default: return 0;
    }
}

bool getAccessorView(const JsonVal& root, const std::vector<std::uint8_t>& bin, int accIdx, AccessorView& out) {
    const auto* accs = root.get("accessors");
    const auto* views = root.get("bufferViews");
    if (!accs || !views || accIdx < 0 || std::size_t(accIdx) >= accs->arr.size()) return false;
    const auto& acc = accs->arr[std::size_t(accIdx)];
    const int bvIdx = acc.getInt("bufferView", -1);
    if (bvIdx < 0 || std::size_t(bvIdx) >= views->arr.size()) return false;
    const auto& bv = views->arr[std::size_t(bvIdx)];

    out.componentType = acc.getInt("componentType", 0);
    out.numComponents = typeComponents(acc.getStr("type"));
    out.count = std::size_t(std::max(0, acc.getInt("count", 0)));
    out.normalized = (acc.get("normalized") && acc.get("normalized")->b);
    const std::size_t elemSize = std::size_t(out.numComponents) * componentBytes(out.componentType);
    const int byteStride = bv.getInt("byteStride", 0);
    out.stride = byteStride > 0 ? std::size_t(byteStride) : elemSize;
    const std::size_t offset = std::size_t(std::max(0, bv.getInt("byteOffset", 0))) +
                               std::size_t(std::max(0, acc.getInt("byteOffset", 0)));
    if (elemSize == 0 || offset + (out.count > 0 ? (out.count - 1) * out.stride + elemSize : 0) > bin.size()) return false;
    out.data = bin.data() + offset;
    return true;
}

Transform nodeLocalTransform(const JsonVal& node) {
    Transform t = Transform::identity();
    if (const auto* tr = node.get("translation"); tr && tr->arr.size() == 3) {
        t.translation = {tr->arr[0].num, tr->arr[1].num, tr->arr[2].num};
    }
    if (const auto* rot = node.get("rotation"); rot && rot->arr.size() == 4) {
        t.rotation = Quat{rot->arr[0].num, rot->arr[1].num, rot->arr[2].num, rot->arr[3].num}.normalized();
    }
    if (const auto* sc = node.get("scale"); sc && sc->arr.size() == 3) {
        t.scale = {sc->arr[0].num, sc->arr[1].num, sc->arr[2].num};
    }
    return t;
}

Transform composeTransform(const Transform& parent, const Transform& child) {
    Transform out;
    const Vec scaledChildT{
        parent.scale.x * child.translation.x,
        parent.scale.y * child.translation.y,
        parent.scale.z * child.translation.z,
    };
    out.translation = parent.translation + parent.rotation.rotate(scaledChildT);
    out.rotation = (parent.rotation * child.rotation).normalized();
    out.scale = {
        parent.scale.x * child.scale.x,
        parent.scale.y * child.scale.y,
        parent.scale.z * child.scale.z,
    };
    return out;
}

std::uint32_t packVertexColor(Vec rgb, std::uint32_t code = kFurMaterialCode) {
    auto byte = [](double v) -> std::uint32_t {
        return std::uint32_t(std::lround(std::clamp(v, 0.0, 1.0) * 255.0));
    };
    return byte(rgb.x) | (byte(rgb.y) << 8) | (byte(rgb.z) << 16) | ((code & 0xffu) << 24);
}

// Converts Blender/glTF right-handed (+X right, +Y up, -Z forward) -> VoxelWorld (+X right, +Y forward, +Z up)
// using exact Rx(+90 deg): (x, y, z)_gltf -> (x, -z, y)_voxel (det = +1).
// When rotateYaw180=true (for +Z-forward glTF assets), applies Rz(180 deg) * Rx(+90 deg): (x, y, z) -> (-x, z, y) (det = +1).
Vec convertPos(Vec p, bool yUpToZUp, bool rotateYaw180) {
    Vec r = yUpToZUp ? Vec{p.x, -p.z, p.y} : p;
    if (rotateYaw180) r = {-r.x, -r.y, r.z};
    return r;
}
Quat convertRootQuat(Quat q, bool yUpToZUp, bool rotateYaw180) {
    Quat c = Quat::identity();
    if (yUpToZUp) c = Quat::fromAxisAngle({1, 0, 0}, 1.57079632679489661923).normalized();
    if (rotateYaw180) c = (Quat::fromAxisAngle({0, 0, 1}, 3.14159265358979323846) * c).normalized();
    return (c * q).normalized();
}

}  // namespace

bool loadGlbSkinnedAsset(const std::string& path, GlbSkinnedAsset& outAsset,
                         bool convertYUpToZUp, std::string* outError, bool rotateYaw180) {
    auto fail = [&](const std::string& msg) {
        if (outError) *outError = msg;
        return false;
    };

    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in) return fail("Cannot open GLB file: " + path);
    const std::size_t fileSize = std::size_t(in.tellg());
    if (fileSize < 20) return fail("GLB file too small");
    in.seekg(0);
    std::vector<std::uint8_t> bytes(fileSize);
    in.read(reinterpret_cast<char*>(bytes.data()), std::streamsize(fileSize));

    std::uint32_t magic = 0, version = 0, totalLen = 0;
    std::memcpy(&magic, bytes.data() + 0, 4);
    std::memcpy(&version, bytes.data() + 4, 4);
    std::memcpy(&totalLen, bytes.data() + 8, 4);
    if (magic != kGlbMagic || version != 2 || totalLen > fileSize) return fail("Invalid GLB header");

    std::string jsonStr;
    std::vector<std::uint8_t> bin;
    std::size_t cursor = 12;
    while (cursor + 8 <= totalLen) {
        std::uint32_t chunkLen = 0, chunkType = 0;
        std::memcpy(&chunkLen, bytes.data() + cursor, 4);
        std::memcpy(&chunkType, bytes.data() + cursor + 4, 4);
        cursor += 8;
        if (cursor + chunkLen > totalLen) return fail("Truncated GLB chunk");
        if (chunkType == kChunkJson) {
            jsonStr.assign(reinterpret_cast<const char*>(bytes.data() + cursor), chunkLen);
        } else if (chunkType == kChunkBin) {
            bin.assign(bytes.data() + cursor, bytes.data() + cursor + chunkLen);
        }
        cursor += chunkLen;
    }
    if (jsonStr.empty()) return fail("Missing GLB JSON chunk");

    JsonVal root;
    JsonParser parser{jsonStr.data(), jsonStr.size(), 0};
    if (!parser.parse(root) || !root.isObj()) return fail("Failed to parse GLB JSON");

    const auto* nodes = root.get("nodes");
    const auto* meshes = root.get("meshes");
    const auto* skins = root.get("skins");
    if (!nodes || !meshes || !skins || skins->arr.empty()) {
        return fail("GLB missing required nodes/meshes/skins");
    }

    // 1. Build node parent map & topological joint skeleton from skin[0]
    const std::size_t numNodes = nodes->arr.size();
    std::vector<int> nodeParent(numNodes, -1);
    for (std::size_t n = 0; n < numNodes; ++n) {
        if (const auto* ch = nodes->arr[n].get("children"); ch && ch->isArr()) {
            for (const auto& c : ch->arr) {
                const int ci = int(std::llround(c.num));
                if (ci >= 0 && std::size_t(ci) < numNodes) nodeParent[std::size_t(ci)] = int(n);
            }
        }
    }

    const auto& skin = skins->arr[0];
    const auto* skinJointsArr = skin.get("joints");
    if (!skinJointsArr || skinJointsArr->arr.empty()) return fail("GLB skin has no joints");

    std::vector<int> gltfJointNodes;
    std::unordered_map<int, int> nodeToSkinIdx;
    for (std::size_t i = 0; i < skinJointsArr->arr.size(); ++i) {
        const int ni = int(std::llround(skinJointsArr->arr[i].num));
        gltfJointNodes.push_back(ni);
        nodeToSkinIdx[ni] = int(i);
    }

    // Order skin joints topologically (parents before children)
    std::vector<int> orderedNodes;
    std::unordered_map<int, int> nodeToSkelJoint;
    std::vector<bool> visited(gltfJointNodes.size(), false);
    std::function<void(int)> visitJoint = [&](int skinIdx) {
        if (visited[std::size_t(skinIdx)]) return;
        const int nodeIdx = gltfJointNodes[std::size_t(skinIdx)];
        int p = nodeParent[std::size_t(nodeIdx)];
        while (p >= 0 && nodeToSkinIdx.find(p) == nodeToSkinIdx.end()) p = nodeParent[std::size_t(p)];
        if (p >= 0) visitJoint(nodeToSkinIdx[p]);
        visited[std::size_t(skinIdx)] = true;
        nodeToSkelJoint[nodeIdx] = int(orderedNodes.size());
        orderedNodes.push_back(nodeIdx);
    };
    for (std::size_t i = 0; i < gltfJointNodes.size(); ++i) visitJoint(int(i));

    // Map glTF skin joint index -> our Skeleton joint index
    std::vector<int> skinToSkel(gltfJointNodes.size(), 0);
    for (std::size_t i = 0; i < gltfJointNodes.size(); ++i) {
        skinToSkel[i] = nodeToSkelJoint[gltfJointNodes[i]];
    }

    outAsset = {};
    outAsset.sourcePath = path;
    for (const int nodeIdx : orderedNodes) {
        // Fold any non-joint ancestor transforms (e.g. an Armature wrapper node with Rx(-90 deg))
        // between this joint and its nearest joint ancestor so bind models match skin.inverseBindMatrices.
        Transform local = nodeLocalTransform(nodes->arr[std::size_t(nodeIdx)]);
        int p = nodeParent[std::size_t(nodeIdx)];
        while (p >= 0 && nodeToSkelJoint.find(p) == nodeToSkelJoint.end()) {
            local = composeTransform(nodeLocalTransform(nodes->arr[std::size_t(p)]), local);
            p = nodeParent[std::size_t(p)];
        }
        const int parentSkel = (p >= 0) ? nodeToSkelJoint[p] : -1;
        if (parentSkel < 0 && (convertYUpToZUp || rotateYaw180)) {
            local.translation = convertPos(local.translation, convertYUpToZUp, rotateYaw180);
            local.rotation = convertRootQuat(local.rotation, convertYUpToZUp, rotateYaw180);
        }
        std::string jName = nodes->arr[std::size_t(nodeIdx)].getStr("name");
        if (jName.empty()) jName = "Joint_" + std::to_string(nodeIdx);
        outAsset.skeleton.addJoint(std::move(jName), parentSkel, local);
    }
    outAsset.skeleton.finalize();

    // 2. Decode any embedded base-color textures via Windows WIC
    std::vector<DecodedImage> images;
    if (const auto* imgs = root.get("images"); imgs && imgs->isArr()) {
        images.resize(imgs->arr.size());
        const auto* views = root.get("bufferViews");
        for (std::size_t i = 0; i < imgs->arr.size(); ++i) {
            const int bvIdx = imgs->arr[i].getInt("bufferView", -1);
            if (views && bvIdx >= 0 && std::size_t(bvIdx) < views->arr.size()) {
                const auto& bv = views->arr[std::size_t(bvIdx)];
                const std::size_t off = std::size_t(std::max(0, bv.getInt("byteOffset", 0)));
                const std::size_t len = std::size_t(std::max(0, bv.getInt("byteLength", 0)));
                if (off + len <= bin.size()) decodeImageBytes(bin.data() + off, len, images[i]);
            }
        }
    }

    // 3. Extract skinned mesh triangles across all meshes/primitives
    const auto* materials = root.get("materials");
    const auto* textures = root.get("textures");
    for (const auto& m : meshes->arr) {
        const auto* prims = m.get("primitives");
        if (!prims || !prims->isArr()) continue;
        for (const auto& prim : prims->arr) {
            const auto* attrs = prim.get("attributes");
            if (!attrs || !attrs->isObj()) continue;
            AccessorView posV, normV, uvV, colV, jntV, wgtV, idxV;
            if (!getAccessorView(root, bin, attrs->getInt("POSITION", -1), posV)) continue;
            const bool hasNorm = getAccessorView(root, bin, attrs->getInt("NORMAL", -1), normV);
            const bool hasUv = getAccessorView(root, bin, attrs->getInt("TEXCOORD_0", -1), uvV);
            const bool hasCol = getAccessorView(root, bin, attrs->getInt("COLOR_0", -1), colV);
            const bool hasJnt = getAccessorView(root, bin, attrs->getInt("JOINTS_0", -1), jntV);
            const bool hasWgt = getAccessorView(root, bin, attrs->getInt("WEIGHTS_0", -1), wgtV);
            const bool hasIdx = getAccessorView(root, bin, prim.getInt("indices", -1), idxV);

            Vec baseColorFactor{0.75, 0.72, 0.68};
            const DecodedImage* baseTex = nullptr;
            const int matIdx = prim.getInt("material", -1);
            if (materials && matIdx >= 0 && std::size_t(matIdx) < materials->arr.size()) {
                if (const auto* pbr = materials->arr[std::size_t(matIdx)].get("pbrMetallicRoughness")) {
                    if (const auto* bcf = pbr->get("baseColorFactor"); bcf && bcf->arr.size() >= 3) {
                        baseColorFactor = {bcf->arr[0].num, bcf->arr[1].num, bcf->arr[2].num};
                    }
                    if (const auto* bct = pbr->get("baseColorTexture"); bct && textures) {
                        const int texIdx = bct->getInt("index", -1);
                        if (texIdx >= 0 && std::size_t(texIdx) < textures->arr.size()) {
                            const int srcIdx = textures->arr[std::size_t(texIdx)].getInt("source", -1);
                            if (srcIdx >= 0 && std::size_t(srcIdx) < images.size() && !images[std::size_t(srcIdx)].rgba.empty()) {
                                baseTex = &images[std::size_t(srcIdx)];
                            }
                        }
                    }
                }
            }

            auto makeVert = [&](std::size_t vi) -> SkinnedVertex {
                SkinnedVertex v{};
                v.position = convertPos({posV.readScalar(vi, 0), posV.readScalar(vi, 1), posV.readScalar(vi, 2)}, convertYUpToZUp, rotateYaw180);
                if (hasNorm && vi < normV.count) {
                    v.normal = unit(convertPos({normV.readScalar(vi, 0), normV.readScalar(vi, 1), normV.readScalar(vi, 2)}, convertYUpToZUp, rotateYaw180), {0, 0, 1});
                }
                Vec rgb = baseColorFactor;
                if (baseTex && hasUv && vi < uvV.count) {
                    const Vec tc = baseTex->sampleLinear(uvV.readScalar(vi, 0), uvV.readScalar(vi, 1));
                    rgb = {rgb.x * tc.x, rgb.y * tc.y, rgb.z * tc.z};
                }
                if (hasCol && vi < colV.count) {
                    rgb = {rgb.x * colV.readScalar(vi, 0), rgb.y * colV.readScalar(vi, 1), rgb.z * colV.readScalar(vi, 2)};
                }
                v.color = packVertexColor(rgb, kFurMaterialCode);

                if (hasJnt && hasWgt && vi < jntV.count && vi < wgtV.count) {
                    double sum = 0.0;
                    for (int b = 0; b < 4; ++b) {
                        const int sj = int(std::llround(jntV.readScalar(vi, b)));
                        const double w = std::max(0.0, wgtV.readScalar(vi, b));
                        v.joints[std::size_t(b)] = std::uint8_t(
                            (sj >= 0 && std::size_t(sj) < skinToSkel.size()) ? skinToSkel[std::size_t(sj)] : 0);
                        v.weights[std::size_t(b)] = float(w);
                        sum += w;
                    }
                    if (sum > 1e-6) {
                        for (float& w : v.weights) w = float(double(w) / sum);
                    } else {
                        v.joints = {0, 0, 0, 0};
                        v.weights = {1.0f, 0.0f, 0.0f, 0.0f};
                    }
                }
                return v;
            };

            if (hasIdx) {
                for (std::size_t k = 0; k + 2 < idxV.count; k += 3) {
                    const auto i0 = std::size_t(std::llround(idxV.readScalar(k, 0)));
                    const auto i1 = std::size_t(std::llround(idxV.readScalar(k + 1, 0)));
                    const auto i2 = std::size_t(std::llround(idxV.readScalar(k + 2, 0)));
                    if (i0 < posV.count && i1 < posV.count && i2 < posV.count) {
                        outAsset.mesh.vertices.push_back(makeVert(i0));
                        outAsset.mesh.vertices.push_back(makeVert(i1));
                        outAsset.mesh.vertices.push_back(makeVert(i2));
                    }
                }
            } else {
                for (std::size_t k = 0; k + 2 < posV.count; k += 3) {
                    outAsset.mesh.vertices.push_back(makeVert(k));
                    outAsset.mesh.vertices.push_back(makeVert(k + 1));
                    outAsset.mesh.vertices.push_back(makeVert(k + 2));
                }
            }
        }
    }
    if (outAsset.mesh.vertices.empty()) return fail("GLB contains no valid mesh vertices");

    // 4. Parse all skeletal animation clips
    if (const auto* anims = root.get("animations"); anims && anims->isArr()) {
        for (std::size_t ai = 0; ai < anims->arr.size(); ++ai) {
            const auto& anim = anims->arr[ai];
            const auto* channels = anim.get("channels");
            const auto* samplers = anim.get("samplers");
            if (!channels || !samplers) continue;

            AnimationClip clip;
            clip.name = anim.getStr("name", "Anim_" + std::to_string(ai));
            clip.loop = true;
            clip.duration = 0.0;

            struct ChannelData {
                std::vector<double> tTimes, rTimes, sTimes;
                std::vector<Vec> tVals, sVals;
                std::vector<Quat> rVals;
            };
            std::map<int, ChannelData> jointChannels;

            for (const auto& ch : channels->arr) {
                const int sIdx = ch.getInt("sampler", -1);
                const auto* target = ch.get("target");
                if (!target || sIdx < 0 || std::size_t(sIdx) >= samplers->arr.size()) continue;
                const int nodeIdx = target->getInt("node", -1);
                auto it = nodeToSkelJoint.find(nodeIdx);
                if (it == nodeToSkelJoint.end()) continue;
                const int skelJ = it->second;
                const std::string pathStr = target->getStr("path");

                const auto& samp = samplers->arr[std::size_t(sIdx)];
                AccessorView inV, outV;
                if (!getAccessorView(root, bin, samp.getInt("input", -1), inV) ||
                    !getAccessorView(root, bin, samp.getInt("output", -1), outV)) continue;

                const bool isRoot = (outAsset.skeleton.joint(std::size_t(skelJ)).parent < 0);
                auto& cd = jointChannels[skelJ];
                for (std::size_t k = 0; k < inV.count && k < outV.count; ++k) {
                    const double t = inV.readScalar(k, 0);
                    clip.duration = std::max(clip.duration, t);
                    if (pathStr == "translation" && outV.numComponents == 3) {
                        Vec v{outV.readScalar(k, 0), outV.readScalar(k, 1), outV.readScalar(k, 2)};
                        if (isRoot && (convertYUpToZUp || rotateYaw180)) v = convertPos(v, convertYUpToZUp, rotateYaw180);
                        cd.tTimes.push_back(t);
                        cd.tVals.push_back(v);
                    } else if (pathStr == "rotation" && outV.numComponents == 4) {
                        Quat q = Quat{outV.readScalar(k, 0), outV.readScalar(k, 1), outV.readScalar(k, 2), outV.readScalar(k, 3)}.normalized();
                        if (isRoot && (convertYUpToZUp || rotateYaw180)) q = convertRootQuat(q, convertYUpToZUp, rotateYaw180);
                        cd.rTimes.push_back(t);
                        cd.rVals.push_back(q);
                    } else if (pathStr == "scale" && outV.numComponents == 3) {
                        cd.sTimes.push_back(t);
                        cd.sVals.push_back({outV.readScalar(k, 0), outV.readScalar(k, 1), outV.readScalar(k, 2)});
                    }
                }
            }

            if (clip.duration <= 1e-5) clip.duration = 1.0;
            const int sampleSteps = std::clamp(int(std::ceil(clip.duration * 30.0)), 8, 240);
            for (const auto& [skelJ, cd] : jointChannels) {
                const Transform bind = outAsset.skeleton.joint(std::size_t(skelJ)).bindLocal;
                JointTrack track;
                track.joint = skelJ;
                track.keys.reserve(std::size_t(sampleSteps + 1));

                auto sampleVec = [](const std::vector<double>& ts, const std::vector<Vec>& vs, double t, Vec def) {
                    if (ts.empty()) return def;
                    if (t <= ts.front()) return vs.front();
                    if (t >= ts.back()) return vs.back();
                    auto it = std::upper_bound(ts.begin(), ts.end(), t);
                    const std::size_t b = std::size_t(it - ts.begin()), a = b - 1;
                    const double u = std::clamp((t - ts[a]) / std::max(1e-9, ts[b] - ts[a]), 0.0, 1.0);
                    return vs[a] + (vs[b] - vs[a]) * u;
                };
                auto sampleQuat = [](const std::vector<double>& ts, const std::vector<Quat>& qs, double t, Quat def) {
                    if (ts.empty()) return def;
                    if (t <= ts.front()) return qs.front();
                    if (t >= ts.back()) return qs.back();
                    auto it = std::upper_bound(ts.begin(), ts.end(), t);
                    const std::size_t b = std::size_t(it - ts.begin()), a = b - 1;
                    const double u = std::clamp((t - ts[a]) / std::max(1e-9, ts[b] - ts[a]), 0.0, 1.0);
                    return Quat::slerp(qs[a], qs[b], u);
                };

                for (int s = 0; s <= sampleSteps; ++s) {
                    const double t = (double(s) / double(sampleSteps)) * clip.duration;
                    Transform tr;
                    tr.translation = sampleVec(cd.tTimes, cd.tVals, t, bind.translation);
                    tr.rotation = sampleQuat(cd.rTimes, cd.rVals, t, bind.rotation);
                    tr.scale = sampleVec(cd.sTimes, cd.sVals, t, bind.scale);
                    track.keys.push_back({t, tr});
                }
                clip.tracks.push_back(std::move(track));
            }
            if (!clip.tracks.empty()) outAsset.clips.push_back(std::move(clip));
        }
    }

    return true;
}

}  // namespace voxel
