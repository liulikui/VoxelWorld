#pragma once
#include "perf_format.hpp"

#include <iomanip>
#include <sstream>
#include <string>

namespace voxel::perf {
struct Summary {
    double mean{-1}, p95{-1}, peak{-1};
    std::size_t worst{}, samples{};
};
template<class Fn> Summary summarize(const Trace& t, Fn value) {
    Summary s;
    std::vector<double> values;
    double total=0;
    for (const auto& f:t.frames) {
        const auto ms=value(f);
        if (ms<0) continue;
        if (ms>s.peak) { s.peak=ms; s.worst=std::size_t(f.id-1); }
        values.push_back(ms);
        total+=ms;
    }
    s.samples=values.size();
    if (s.samples) {
        s.mean=total/double(s.samples);
        auto pos=values.begin()+(s.samples*95-1)/100;
        std::nth_element(values.begin(),pos,values.end());
        s.p95=*pos;
    }
    return s;
}
inline double processPercent(const Trace& t, const Frame& f) {
    if (f.id<=1 || !t.header.cpuCount) return -1;
    // GetProcessTimes is quantized. Average over the last quarter second.
    auto first=std::size_t(f.id-2);
    while (first && f.processQpc-t.frames[first].processQpc<t.header.hz/4) --first;
    const auto& prev=t.frames[first];
    if (!prev.processQpc || f.processQpc<=prev.processQpc) return -1;
    return delta(f.kernel100ns+f.user100ns,prev.kernel100ns+prev.user100ns,10000000)*100.0/
        (delta(f.processQpc,prev.processQpc,t.header.hz)*double(t.header.cpuCount));
}
inline double rate(Word count, double ms) { return ms>0 ? double(count)/ms/1e6 : -1; } // billions/s

inline double csmBeforeDrawMs(const Frame& f,int cascade) {
    const Word start=f.pass[Cascade0+cascade].start;
    Word previous=f.pass[Shadows].start;
    for (int i=0;i<cascade;++i)
        if (f.pass[Cascade0+i].end) previous=f.pass[Cascade0+i].end;
    return duration({previous,start},f.queue[Direct].hz);
}

inline std::string csmReasonText(Word reasons) {
    constexpr std::pair<Word,const char*> labels[]{
        {CsmNear,"Near redraw"}, {CsmTerrainUpload,"Terrain upload"}, {CsmTerrainBlend,"Terrain transition"},
        {CsmInspection,"Capture inspection"}, {CsmCold,"No cached map"}, {CsmCameraMove,"Camera movement"},
        {CsmCameraTurn,"Camera rotation"}, {CsmSunMove,"Sun direction"}, {CsmScheduled,"Scheduled refresh"},
        {CsmStaticReuse,"Static reuse"}, {CsmStaggeredReuse,"Staggered reuse"}, {CsmDisabled,"Shadows disabled"}
    };
    std::string result;
    for (const auto& [bit,label]:labels) if (reasons&bit) {
        if (!result.empty()) result+=" / ";
        result+=label;
    }
    return result;
}

// ngfx writes tab-delimited text with an .xls extension. It can repeat a
// metric once per traced frame. Match the leaf PIX tag, never the row index.
inline Metrics readNsight(std::istream& in, const Trace& t) {
    std::string line;
    std::getline(in,line);
    std::istringstream columns(line);
    std::string name;
    std::vector<int> index;
    while (std::getline(columns,name,'\t')) {
        int unit=-1;
        for (int i=0;i<int(std::size(units));++i) {
            const auto key=std::string(units[i])+"__throughput.avg.pct_of_peak_sustained_elapsed";
            const auto p=name.find(key);
            if (p!=std::string::npos && (p==0 || name[p-1]=='.')) unit=i;
        }
        index.push_back(unit);
    }
    Metrics result;
    while (std::getline(in,line)) {
        std::istringstream record(line);
        std::getline(record,name,'\t');
        auto tag=name.substr(name.rfind('/')+1);
        if (tag.compare(0,3,"VX_")!=0) continue;
        std::istringstream ids(tag.substr(3));
        Hardware m{};
        char underscore{};
        if (!(ids>>m.frame>>underscore>>m.pass) || underscore!='_' || !ids.eof() || m.pass>PassCount ||
            !m.frame || m.frame>t.frames.size() || !(t.frames[std::size_t(m.frame-1)].flags&1)) continue;
        std::fill(std::begin(m.pct),std::end(m.pct),-1.);
        bool found=false;
        for (std::size_t i=1;i<index.size() && std::getline(record,name,'\t');++i) {
            if (index[i]<0) continue;
            double value{};
            std::istringstream field(name);
            if (!(field>>value) || !std::isfinite(value) || value<0) continue;
            auto& v=m.pct[index[i]];
            if (v>=0 && v!=value) throw std::runtime_error("Ambiguous Nsight metric for one tagged pass");
            v=value;
            found=true;
        }
        if (found) result[{m.frame,m.pass}]=m;
    }
    if (result.empty()) throw std::runtime_error("No matching VX markers with supported Nsight throughput counters");
    return result;
}

inline void merge(const Trace& t, const std::filesystem::path& source, const std::filesystem::path& output) {
    std::ifstream in(source);
    auto metrics=readNsight(in,t);
    Writer file;
    file.open(output,t.header);
    // The profiler may terminate its target after exporting. Retain only
    // complete, checksummed frames. The last in-flight frame has no results.
    for (const auto& f:t.frames) file.append(f);
    file.finish(metrics);
}

inline void exportCsv(const Trace& t, const std::filesystem::path& path) {
    std::ofstream out(path);
    out.exceptions(std::ios::badbit|std::ios::failbit);
    out << std::setprecision(14);
    auto row=[&](const Frame& f,bool header) {
        bool first=true;
        const auto col=[&](const std::string& label, auto v) {
            if (!first) out << ',';
            if (header) out << label;
            else if constexpr (std::is_arithmetic_v<decltype(v)>) { if (v>=0) out << v; }
            else out << v;
            first=false;
        };
        const auto hz=t.header.hz;
        col("frame",f.id);
        col("seed",t.header.seed);
        col("vendor",t.header.vendor);
        col("device",t.header.device);
        col("dedicated_bytes",t.header.dedicatedBytes);
        col("logical_cpus",t.header.cpuCount);
        col("capture_start_filetime",t.header.startUtc);
        col("qpc_hz",hz);
        col("start_qpc",f.wall.start);
        col("end_qpc",f.wall.end);
        col("wall_ms",duration(f.wall,hz));
        col("gpu_span_ms",gpuSpan(f,hz));
        col("cpu_wait_start",f.cpuWait.start);
        col("cpu_wait_end",f.cpuWait.end);
        col("cpu_wait_ms",std::max(0.,duration(f.cpuWait,hz)));
        col("cpu_wait_queue",f.cpuFence ? int(f.cpuProducer) : -1);
        col("cpu_fence",f.cpuFence);
        col("process_cpu_pct",processPercent(t,f));
        col("kernel_100ns",f.kernel100ns);
        col("user_100ns",f.user100ns);
        col("process_qpc",f.processQpc);
        col("terrain",f.terrain);
        col("invokers",f.invokers);
        col("selected",f.selected);
        col("width",f.width);
        col("height",f.height);
        col("vsync",f.vsync);
        col("shadow_resolution",f.csmResolution);
        col("wolves",f.wolves);
        col("birds",f.birds);
        col("vertices",f.vertices);
        col("visible_pages",f.pages);
        col("candidates",f.candidates);
        col("cull_dispatched_threads",f.cullThreads);
        const auto& s=f.sample;
        col("sample_qpc",s.qpc);
        col("working_set",s.working);
        col("private_commit",s.commit);
        col("peak_working_set",s.peak);
        col("available_ram",s.available);
        col("physical_ram",s.physical);
        col("gpu_bytes",s.gpuBytes);
        col("gpu_budget",s.gpuBudget);
        col("gpu_shared",s.gpuShared);
        col("handles",s.handles);
        col("gdi",s.gdi);
        col("user",s.user);
        col("threads",s.threads);
        col("page_faults",s.pageFaults);
        col("read_bytes",s.readBytes);
        col("write_bytes",s.writeBytes);
        for (int i=0;i<CpuCount;++i) {
            const std::string key=std::string("CPU ")+cpuNames[i];
            col(key+"_start",f.cpu[i].start);
            col(key+"_end",f.cpu[i].end);
            col(key+"_ms",duration(f.cpu[i],hz));
        }
        for (int i=0;i<LaneCount;++i) {
            const std::string key=laneNames[i];
            auto& q=f.queue[i];
            col(key+"_submit_qpc",q.submit);
            col(key+"_signal_qpc",q.signal);
            col(key+"_fence",q.fence);
            col(key+"_wait_qpc",q.wait);
            col(key+"_producer",q.wait ? int(q.producer) : -1);
            col(key+"_required",q.value);
            col(key+"_hz",q.hz);
            col(key+"_anchor_gpu",q.gpuAnchor);
            col(key+"_anchor_qpc",q.qpcAnchor);
            col(key+"_start_tick",q.ticks.start);
            col(key+"_end_tick",q.ticks.end);
            col(key+"_ms",duration(q.ticks,q.hz));
            if (!header && q.qpcAnchor && duration(q.ticks,q.hz)>=0) {
                out << ',' << offset(f,q,q.ticks.start,hz) << ',' << offset(f,q,q.ticks.end,hz);
            } else {
                col(key+"_start_ms",-1);
                col(key+"_end_ms",-1);
            }
        }
        for (int i=0;i<=PassCount;++i) {
            const std::string key=i==PassCount ? "Compute" : passNames[i];
            if (i<PassCount) {
                const auto& c=f.stats[i];
                const auto ms=passMs(f,i);
                col(key+"_start_tick",f.pass[i].start);
                col(key+"_end_tick",f.pass[i].end);
                col(key+"_ms",ms);
                col(key+"_valid",c.valid);
                col(key+"_ia_vertices",c.iaVertices);
                col(key+"_primitives",c.primitives);
                col(key+"_vs",c.vs);
                col(key+"_raster_in",c.rasterIn);
                col(key+"_raster_out",c.rasterOut);
                col(key+"_ps",c.ps);
                col(key+"_cs",c.cs);
                col(key+"_passed_samples",c.samples);
                col(key+"_Gsamples_s",c.valid ? rate(c.samples,ms) : -1.);
                col(key+"_Gprimitives_s",c.valid ? rate(c.rasterOut,ms) : -1.);
            }
            auto m=t.counters(f.id,i);
            for (std::size_t j=0;j<std::size(units);++j) col(key+"_"+units[j]+"_pct",m ? m->pct[j] : -1.);
        }
        const auto& csm=f.csm;
        const auto gpuHz=f.queue[Direct].hz;
        const auto value=[&](Word count) { return csm.recorded ? std::int64_t(count) : -1; };
        col("csm_to_depth_ms",duration(csm.toDepth,gpuHz));
        col("csm_to_shader_ms",duration(csm.toShader,gpuHz));
        for (int i=0;i<csmCascades;++i) {
            col("csm_pages_drawn_in_"+std::to_string(i+1)+"_cascades",value(csm.pagesByCascadeCount[i]));
            const auto& c=csm.cascades[i];
            const auto key="csm_"+std::to_string(i);
            col(key+"_before_draw_ms",csmBeforeDrawMs(f,i));
            col(key+"_reason",csmReasonText(c.reasons));
            col(key+"_reason_mask",value(c.reasons));
            col(key+"_clear_ms",duration(c.clear,gpuHz));
            col(key+"_terrain_models_ms",duration(c.terrain,gpuHz));
            col(key+"_rigid_objects_ms",duration(c.rigid,gpuHz));
            col(key+"_skinned_ms",duration(c.skinned,gpuHz));
            col(key+"_plants_ms",i<2 ? passMs(f,PlantShadow0+i) : -1.);
            col(key+"_tested_pages",value(c.testedPages));
            col(key+"_submitted_pages",value(c.submittedPages));
            col(key+"_shared_pages",value(c.sharedPages));
            col(key+"_terrain_unknown_lod_triangles",value(c.unknownTerrain));
            col(key+"_model_triangles",value(c.modelTriangles));
            col(key+"_snow_extra_triangles",value(c.snowExtraTriangles));
            for (int lod=0;lod<csmLods;++lod)
                col(key+"_lod"+std::to_string(lod)+"_triangles",value(c.terrainLod[lod]));
        }
        out << '\n';
    };
    row(t.frames.front(),true);
    for (auto& f:t.frames) row(f,false);
    out.close();
}
} // namespace voxel::perf
