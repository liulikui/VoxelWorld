// Included inside Dx12Renderer::Impl only in instrumented builds.
perf::Frame* trace{};
ComPtr<ID3D12QueryHeap> pipelineQueries, sampleQueries;
ComPtr<ID3D12Resource> pipelineResults, sampleResults;
static_assert(shadowCascadeCount==perf::csmCascades && lodCount<=perf::csmLods);
static constexpr UINT detailCount = perf::PassCount - perf::Cascade0;
static constexpr UINT detailQueries=detailCount*2+shadowCascadeCount*8+4;
static constexpr UINT maxTimingQueries=gpuTimingQueryCount+detailQueries;
std::array<perf::Word*,detailQueries> detailDestinations{};
std::array<UINT, perf::PassCount> statsIndex{};
UINT detailUsed{}, statsUsed{};

void preparePerf() {
    detailUsed=statsUsed=0;
    trace->csm.recorded=1;
    if (pipelineQueries) return;
    const auto readback=heap(D3D12_HEAP_TYPE_READBACK);
    auto create=[&](D3D12_QUERY_HEAP_TYPE type, UINT stride, auto& queries, auto& result) {
        D3D12_QUERY_HEAP_DESC desc{type,perf::PassCount,0};
        require(device->CreateQueryHeap(&desc,IID_PPV_ARGS(&queries)),"Create performance queries");
        const auto bytes=buffer(stride*perf::PassCount);
        require(device->CreateCommittedResource(&readback,D3D12_HEAP_FLAG_NONE,&bytes,D3D12_RESOURCE_STATE_COPY_DEST,
            nullptr,IID_PPV_ARGS(&result)),"Create performance readback");
    };
    create(D3D12_QUERY_HEAP_TYPE_PIPELINE_STATISTICS,sizeof(D3D12_QUERY_DATA_PIPELINE_STATISTICS),pipelineQueries,pipelineResults);
    create(D3D12_QUERY_HEAP_TYPE_OCCLUSION,sizeof(UINT64),sampleQueries,sampleResults);
}
void perfEvent(ID3D12GraphicsCommandList* commandList, UINT id) {
    char label[64]{};
    std::snprintf(label,sizeof(label),"VX_%llu_%u",static_cast<unsigned long long>(trace->id),id);
    commandList->BeginEvent(1,label,UINT(std::strlen(label)+1)); // PIX ANSI event
}
void perfDetailStamp(perf::Word& destination) {
    detailDestinations[detailUsed]=&destination;
    list->EndQuery(materialTimestamps.Get(),D3D12_QUERY_TYPE_TIMESTAMP,gpuTimingQueryCount+detailUsed++);
}
void perfShadowPage(const TerrainPage& page,unsigned cascadeMask,bool refined) {
    const auto coverage=std::bitset<shadowCascadeCount>(cascadeMask).count();
    if (!coverage || !page.staging.count) return;
    ++trace->csm.pagesByCascadeCount[coverage-1];
    for (int i=0;i<shadowCascadeCount;++i) {
        if (!(cascadeMask&(1u<<i))) continue;
        auto& c=trace->csm.cascades[i];
        ++c.submittedPages;
        c.sharedPages+=coverage>1;
        const perf::Word base=page.staging.count/3;
        if (page.profileModel) c.modelTriangles+=base;
        else {
            perf::Word classified=0;
            for (int lod=0;lod<lodCount;++lod) {
                c.terrainLod[lod]+=page.lodTriangles[lod];
                classified+=page.lodTriangles[lod];
            }
            c.unknownTerrain+=base>classified ? base-classified : 0;
        }
        if (refined && page.snowMesh.count>page.staging.count)
            c.snowExtraTriangles+=(page.snowMesh.count-page.staging.count)/3;
    }
}
void perfBoundary(UINT pass, bool begin) {
    if (!trace) return;
    if (pass>=perf::Cascade0)
        perfDetailStamp(begin ? trace->pass[pass].start : trace->pass[pass].end);
    if (trace->flags & 1) {
        if (begin) perfEvent(list.Get(),pass);
        else list->EndEvent();
    }
    // Only leaf scopes use pipeline counters. D3D12 disallows nested
    // occlusion queries and pipeline statistics on compute command lists.
    if (pass==perf::Shadows || pass==perf::Plants || pass==perf::PlantShadow0 || pass==perf::PlantShadow1) return;
    if (begin) {
        statsIndex[statsUsed]=pass;
        list->BeginQuery(pipelineQueries.Get(),D3D12_QUERY_TYPE_PIPELINE_STATISTICS,statsUsed);
        list->BeginQuery(sampleQueries.Get(),D3D12_QUERY_TYPE_OCCLUSION,statsUsed);
    } else {
        list->EndQuery(sampleQueries.Get(),D3D12_QUERY_TYPE_OCCLUSION,statsUsed);
        list->EndQuery(pipelineQueries.Get(),D3D12_QUERY_TYPE_PIPELINE_STATISTICS,statsUsed++);
    }
}
void resolvePerf() {
    if (!statsUsed) return;
    list->ResolveQueryData(pipelineQueries.Get(),D3D12_QUERY_TYPE_PIPELINE_STATISTICS,0,statsUsed,pipelineResults.Get(),0);
    list->ResolveQueryData(sampleQueries.Get(),D3D12_QUERY_TYPE_OCCLUSION,0,statsUsed,sampleResults.Get(),0);
}
void readPerf(perf::Frame& f, const UINT64* ticks) {
    constexpr UINT order[]{6,8,0,9,1,2,3,10,4,7};
    for (UINT i=0;i<perf::Cascade0;++i) f.pass[i]={ticks[order[i]],ticks[order[i+1]]};
    for (UINT i=0;i<detailUsed;++i) *detailDestinations[i]=ticks[gpuTimingQueryCount+i];
    f.queue[perf::Direct].ticks={ticks[6],ticks[7]};
    const D3D12_RANGE noWrites{0,0};
    void* data{};
    require(pipelineResults->Map(0,nullptr,&data),"Read performance counters");
    const auto* pipeline=static_cast<const D3D12_QUERY_DATA_PIPELINE_STATISTICS*>(data);
    for (UINT i=0;i<statsUsed;++i) {
        const auto& s=pipeline[i];
        f.stats[statsIndex[i]]={1,s.IAVertices,s.IAPrimitives,s.VSInvocations,s.CInvocations,s.CPrimitives,
                                s.PSInvocations,s.CSInvocations,0};
    }
    pipelineResults->Unmap(0,&noWrites);
    require(sampleResults->Map(0,nullptr,&data),"Read passed samples");
    for (UINT i=0;i<statsUsed;++i) f.stats[statsIndex[i]].samples=static_cast<const UINT64*>(data)[i];
    sampleResults->Unmap(0,&noWrites);
    for (UINT i=perf::Cascade0;i<=perf::Dither;++i) {
        if (i==perf::PlantShadow0 || i==perf::PlantShadow1) continue;
        const auto& s=f.stats[i];
        if (!s.valid) continue;
        auto& sum=f.stats[i<=perf::Cascade3 ? perf::Shadows : perf::Plants];
        sum.valid=1;
        sum.iaVertices+=s.iaVertices;
        sum.primitives+=s.primitives;
        sum.vs+=s.vs;
        sum.rasterIn+=s.rasterIn;
        sum.rasterOut+=s.rasterOut;
        sum.ps+=s.ps;
        sum.cs+=s.cs;
        sum.samples+=s.samples;
    }
}
void perfSubmit(perf::Lane lane, ID3D12CommandQueue* target, UINT64 hz) {
    if (!trace) return;
    auto& q=trace->queue[lane];
    q.hz=hz;
    UINT64 gpu{},cpu{};
    if (hz && SUCCEEDED(target->GetClockCalibration(&gpu,&cpu))) {
        q.gpuAnchor=gpu;
        q.qpcAnchor=cpu;
    }
    q.submit=perf::now();
}
void perfWait(perf::Lane lane, perf::Lane source, UINT64 value) {
    if (!trace) return;
    auto& q=trace->queue[lane];
    q.producer=source;
    q.value=value;
    q.wait=perf::now();
}
static void perfSignal(perf::Frame* f, perf::Lane lane, UINT64 value) {
    if (!f) return;
    f->queue[lane].fence=value;
    f->queue[lane].signal=perf::now();
}
