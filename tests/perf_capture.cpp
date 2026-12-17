#include "perf_analysis.hpp"
#include <iostream>

namespace {
using namespace voxel::perf;
namespace fs=std::filesystem;

void check(bool ok,const char* what) {
    if (!ok) throw std::runtime_error(what);
}
void reject(const fs::path& file) {
    try { load(file); }
    catch (const std::runtime_error&) { return; }
    throw std::runtime_error("Invalid trace accepted");
}

void test() {
    const fs::path raw="test-perf.vperf", enhanced="test-enhanced.vperf", table="test-perf.csv", legacy="test-v1.vperf";
    Header h{};
    h.hz=1000;
    Frame f{};
    f.id=1;
    f.flags=1;
    f.wall={100,140};
    f.queue[Copy]={101,102,4,0,0,0,2000,210,110,{200,206}};
    f.queue[Compute]={104,105,7,103,Copy,4,3000,330,110,{327,339}};
    f.queue[Direct]={107,141,25,106,Compute,7,1000,100,100,{114,135}};
    f.pass[Plants]={115,125};
    f.pass[Shadows]={114,123};
    f.pass[Cascade0]={118,123};
    f.csm.recorded=1;
    f.csm.toDepth={114,115};
    f.csm.cascades[0].clear={116,118};
    f.csm.cascades[0].terrain={118,122};
    f.csm.cascades[0].reasons=CsmNear;
    f.csm.cascades[0].terrainLod[3]=420;
    f.csm.pagesByCascadeCount[1]=2;
    check(gpuSpan(f,h.hz)==30,"GPU span includes idle gaps and uses signed clock differences");
    check(duration(f.queue[Compute].ticks,3000)==4,"Compute frequency");
    check(passMs(f,Plants)==10,"Pass duration");
    check(rate(10000000,10)==1,"Billion samples per second");
    auto noCopy=f;
    noCopy.queue[Copy].hz=0;
    check(gpuSpan(noCopy,h.hz)<0,"Uncalibrated queues must not imply zero time");
    Writer file;
    file.open(raw,h);
    for (int i=1;i<=20;++i) {
        f.id=i;
        f.pass[Plants].end=115+i;
        file.append(f);
    }
    file.finish();
    const auto t=load(raw);
    check(t.complete && t.frames.size()==20 && t.frames.back().queue[Direct].fence==25,"Serialized fence");
    const auto& csm=t.frames.front().csm;
    check(t.header.version==2 && csm.recorded==1 && csm.toDepth.end==115 &&
          csm.cascades[0].terrainLod[3]==420 && csm.pagesByCascadeCount[1]==2,"Serialized CSM data");
    check(csmBeforeDrawMs(t.frames.front(),0)==4 && csmBeforeDrawMs(t.frames.front(),1)<0,"Derived cascade gaps");
    check(csmReasonText(CsmTerrainUpload|CsmCameraMove)=="Terrain upload / Camera movement","CSM reasons");
    Header old=h;
    old.version=1;
    Writer oldFile;
    oldFile.open(legacy,old);
    oldFile.append(t.frames.front());
    oldFile.finish();
    const auto oldTrace=load(legacy);
    check(oldTrace.complete && oldTrace.header.frameBytes==v1FrameBytes &&
          !oldTrace.frames.front().csm.recorded && csmBeforeDrawMs(oldTrace.frames.front(),0)==4,"V1 without CSM details");
    const auto stats=summarize(t,[](const Frame& frame){return passMs(frame,Plants);});
    check(stats.mean==10.5 && stats.p95==19 && stats.peak==20 && stats.worst==19,"Summary");
    std::istringstream tsv("flattened_event_name\tTriage.sm__throughput.avg.pct_of_peak_sustained_elapsed\t"
                           "GPC.raster__throughput.avg.pct_of_peak_sustained_elapsed\n"
                           "VX_3_3/VX_3_15\t75.5\t43.2\nVX_99_1\t1\t1\n");
    auto metrics=readNsight(tsv,t);
    check(metrics.size()==1 && metrics.at({3,Opaque}).pct[0]==75.5,"Hardware match by leaf tag");
    Writer writer;
    writer.open(enhanced,h);
    for (auto& frame:t.frames) writer.append(frame);
    writer.finish(metrics);
    auto joined=load(enhanced);
    auto counters=joined.counters(3,Opaque);
    check(counters && counters->pct[1]==43.2 && counters->pct[2]<0 && !joined.counters(2,Opaque),"Sparse counters");
    check(joined.frames[2].csm.cascades[0].terrainLod[3]==420,"Nsight merge preserves CSM details");
    exportCsv(joined,table);
    {
        std::ifstream input(table);
        std::string line;
        std::getline(input,line);
        auto columns=std::count(line.begin(),line.end(),',');
        check(line.find("Ecology opaque_sm_pct")!=std::string::npos,"Missing hardware columns");
        check(line.find("csm_0_clear_ms")!=std::string::npos && line.find("csm_0_lod3_triangles")!=std::string::npos,
              "Missing CSM columns");
        while (std::getline(input,line))
            check(std::count(line.begin(),line.end(),',')==columns,"CSV column count");
    }
    fs::resize_file(raw,fs::file_size(raw)-32);
    auto partial=load(raw);
    check(!partial.complete && partial.frames.size()==19,"Recover only verified frames");
    {
        std::fstream bad(raw,std::ios::binary|std::ios::in|std::ios::out);
        bad.seekp(sizeof(Header)+sizeof(Word)+10);
        bad.put('x');
    }
    reject(raw);
    fs::resize_file(enhanced,fs::file_size(enhanced)-1);
    reject(enhanced);
    fs::resize_file(raw,10);
    reject(raw);
    fs::remove(raw);
    fs::remove(table);
    fs::remove(enhanced);
    fs::remove(legacy);
}
}
int main() {
    try { test(); }
    catch (const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
    return 0;
}
