#pragma once

// VPERF v1. Little endian, fixed-width words and zero-terminated UTF-8 metadata.
// Never write pointers, OS handles, native bool/size_t, or compiler-specific enums.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace voxel::perf {
using Word = std::uint64_t;
enum Lane { Copy, Compute, Direct, LaneCount };
enum Cpu { Messages, Physics, Terrain, Status, Objects, Wildlife, Birds, Ecology, Record, Upload, Present, CpuCount };
enum Pass { Setup, Shadows, Ground, Plants, Atlas, Shade, Clouds, Deferred, Post,
            Cascade0, Cascade1, Cascade2, Cascade3, PlantShadow0, PlantShadow1, Opaque, Dither, PassCount };
inline constexpr const char* laneNames[] = {"Copy", "Compute", "Direct"};
inline constexpr const char* cpuNames[] = {"Input / UI", "Physics", "Terrain", "Status", "Objects", "Wildlife",
                                            "Birds", "Ecology stream", "DX12 record", "Object upload", "Present"};
inline constexpr const char* passNames[] = {"Setup", "Shadows (CSM)", "Terrain G-Buffer", "Ecology G-Buffer",
    "Material atlas", "Material shade", "Clouds", "Deferred / sky", "TAA / tone map",
    "CSM 0", "CSM 1", "CSM 2", "CSM 3", "CSM 0 plants", "CSM 1 plants", "Ecology opaque", "Ecology dither"};
static_assert(std::size(passNames) == PassCount && std::size(cpuNames) == CpuCount);
struct Range { Word start, end; };
struct Submission {
    Word submit, signal, fence;                // CPU QPC before API, signalled fence value
    Word wait, producer, value;                // GPU Wait call, origin lane, required fence
    Word hz, gpuAnchor, qpcAnchor;             // independent calibration per submission
    Range ticks;                               // raw GPU clock
};
struct Counters {
    Word valid, iaVertices, primitives, vs, rasterIn, rasterOut, ps, cs, samples;
};
struct Sample {
    Word qpc, working, commit, peak, available, physical, gpuBytes, gpuBudget, gpuShared;
    Word handles, gdi, user, threads, pageFaults, readBytes, writeBytes;
};
struct Frame {
    Word id;
    Range wall, cpuWait;
    Word cpuFence, cpuProducer;
    Range cpu[CpuCount];
    Submission queue[LaneCount];
    Range pass[PassCount];
    Counters stats[PassCount];
    Sample sample;
    Word kernel100ns, user100ns, processQpc;
    Word terrain, invokers, selected, width, height, csmResolution, vsync, wolves, birds, vertices, pages, candidates;
    Word cullThreads, flags;
};
struct Header {
    char magic[8];
    Word version, frameBytes, hz, cpuCount, startUtc, dedicatedBytes, vendor, device, seed;
    char build[64], adapter[512], cpu[192];
};
static_assert(std::is_trivially_copyable_v<Frame> && sizeof(Word) == 8 && sizeof(Header) == 848);
static_assert(sizeof(Frame) == (7 + CpuCount*2 + LaneCount*11 + PassCount*11 + 16 + 17)*8);

inline double delta(Word end, Word start, Word hz) {
    return (end >= start ? double(end-start) : -double(start-end)) * 1000.0 / double(hz);
}
inline double duration(Range r, Word hz) {
    return hz && r.start && r.end >= r.start ? delta(r.end, r.start, hz) : -1;
}
inline double offset(const Frame& f, const Submission& q, Word tick, Word hz) {
    return delta(q.qpcAnchor, f.wall.start, hz) + delta(tick, q.gpuAnchor, q.hz);
}
inline double gpuSpan(const Frame& f, Word hz) {
    double lo = 1e100, hi = -1e100;
    for (auto& q : f.queue) if (q.submit) {
        if (!q.qpcAnchor || duration(q.ticks,q.hz)<0) return -1;
        lo = std::min(lo,offset(f,q,q.ticks.start,hz));
        hi = std::max(hi,offset(f,q,q.ticks.end,hz));
    }
    return hi < lo ? -1 : hi-lo;
}
inline double passMs(const Frame& f, int i) { return duration(f.pass[i],f.queue[Direct].hz); }

template<class T> Word checksum(const T& record) {
    const auto* bytes = reinterpret_cast<const unsigned char*>(&record);
    Word h = 14695981039346656037ull;
    for (std::size_t i=0; i<sizeof(T); ++i) h=(h^bytes[i])*1099511628211ull;
    return h;
}
// Optional Nsight GPU Trace records. All values are percent of sustained
// peak over the marked interval, not occupancy. -1 denotes an absent metric.
inline constexpr const char* units[]{"sm", "raster", "crop", "zrop", "l1tex", "lts", "dramc", "vaf", "pes"};
struct Hardware {
    Word frame, pass;
    double pct[std::size(units)];
};
using Metrics=std::map<std::pair<Word,Word>,Hardware>;
inline constexpr Word hardwareTag=0x3157485856ull;

class Writer {
    std::ofstream out;
    Word count{};
    template<class T> void write(const T& t) {
        out.write(reinterpret_cast<const char*>(&t), sizeof(t));
    }
public:
    void open(const std::filesystem::path& path, Header header) {
        out.exceptions(std::ios::badbit | std::ios::failbit);
        out.open(path, std::ios::binary | std::ios::trunc);
        std::memcpy(header.magic,"VXPERF1",8);
        header.version=1;
        header.frameBytes=sizeof(Frame);
        write(header);
        write(checksum(header));
    }
    void append(const Frame& frame) {
        if (frame.id != count+1 || !frame.queue[Direct].signal)
            throw std::runtime_error("Incomplete GPU frame");
        write(frame);
        write(checksum(frame));
        if (++count%60==0 || (frame.flags & 1)) out.flush();
    }
    void finish(const Metrics& metrics={}) {
        write(Word{0});
        write(count);
        if (!metrics.empty()) {
            write(hardwareTag);
            write(Word(metrics.size()));
            for (auto& entry:metrics) {
                write(entry.second);
                write(checksum(entry.second));
            }
        }
        out.close();
    }
};

struct Trace {
    Header header{};
    std::vector<Frame> frames;
    Metrics hardware;
    bool complete{};
    const Hardware* counters(Word frame, Word pass) const {
        const auto it=hardware.find({frame,pass});
        return it==hardware.end() ? nullptr : &it->second;
    }
};

inline Trace load(const std::filesystem::path& path) {
    Trace t;
    auto& h=t.header;
    std::ifstream in(path,std::ios::binary);
    if (!in) throw std::runtime_error("Cannot open performance file");
    Word hash{};
    const auto read=[&](auto& v) { return bool(in.read(reinterpret_cast<char*>(&v),sizeof(v))); };
    if (!read(h) || std::memcmp(h.magic,"VXPERF1",8) || h.version!=1 || h.frameBytes!=sizeof(Frame) ||
        !read(hash) || hash!=checksum(h) || !h.hz || h.adapter[sizeof(h.adapter)-1] ||
        h.cpu[sizeof(h.cpu)-1] || h.build[sizeof(h.build)-1])
        throw std::runtime_error("Unknown or damaged VPERF header");
    for (;;) {
        Frame f{};
        if (!read(f.id)) break;
        if (!f.id) {
            Word count{};
            if (!read(count)) break;
            if (count!=t.frames.size()) throw std::runtime_error("Frame count mismatch");
            if (in.peek()!=EOF) {
                Word tag{},n{};
                if (!read(tag) || tag!=hardwareTag || !read(n) || n>count*(PassCount+1))
                    throw std::runtime_error("Invalid metrics header");
                for (Word i=0;i<n;++i) {
                    Hardware m{};
                    if (!read(m) || !read(hash) || checksum(m)!=hash || m.pass>PassCount || !m.frame || m.frame>count)
                        throw std::runtime_error("Invalid hardware counters");
                    for (auto v:m.pct) if (!std::isfinite(v)) throw std::runtime_error("Invalid percentage");
                    t.hardware[{m.frame,m.pass}]=m;
                }
                if (in.peek()!=EOF) throw std::runtime_error("Unexpected trailing data");
            }
            t.complete=true;
            break;
        }
        if (!in.read(reinterpret_cast<char*>(&f)+sizeof(Word),sizeof(f)-sizeof(Word)) || !read(hash)) break;
        if (checksum(f)!=hash || f.id!=t.frames.size()+1 || duration(f.wall,h.hz)<0 ||
            !f.queue[Direct].submit || f.cpuProducer>=LaneCount)
            throw std::runtime_error("Invalid performance frame");
        for (auto& q : f.queue)
            if (q.producer>=LaneCount || (q.wait && (!q.submit || !q.value || q.value!=f.queue[q.producer].fence)))
                throw std::runtime_error("Broken fence reference");
        t.frames.push_back(f);
    }
    if (t.frames.empty()) throw std::runtime_error("No complete frames");
    return t;
}
} // namespace voxel::perf
