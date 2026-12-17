#include "perf_nvidia.hpp"
#include <windows.h>
#include <windowsx.h>
#include <shellapi.h>
#include <commdlg.h>

namespace {
using namespace voxel::perf;
using W=std::wstring;
using Path=std::filesystem::path;
using std::to_wstring;
constexpr auto bg=RGB(14,20,29), panel=RGB(23,32,44), line=RGB(43,56,72), ink=RGB(225,234,246),
    muted=RGB(151,172,197), mint=RGB(79,220,187), blue=RGB(84,169,254), amber=RGB(255,181,86),
    rose=RGB(242,127,152), lavender=RGB(169,150,245);
constexpr COLORREF colors[]{muted,amber,blue,mint,lavender,rose,RGB(90,197,230),RGB(245,214,117),RGB(130,161,238)};
W utf8(const char* str) {
    wchar_t buffer[512]{};
    MultiByteToWideChar(CP_UTF8,0,str,-1,buffer,512);
    return buffer;
}
W num(double v,int digits=3) {
    if (v<0 || !std::isfinite(v)) return L"--";
    std::wostringstream out;
    out<<std::fixed<<std::setprecision(digits)<<v;
    return out.str();
}
W mib(Word bytes) { return num(double(bytes)/1048576,1); }
W relative(Word t,const Frame& f,Word hz) {
    return t ? (t<f.wall.start ? L"-"+num(delta(f.wall.start,t,hz),4) : num(delta(t,f.wall.start,hz),4)) : L"--";
}
bool sameFile(const Path& input,const Path& output) {
    return std::filesystem::exists(output) && std::filesystem::equivalent(input,output);
}
struct Canvas {
    HDC dc;
    HFONT body,title,mono;
    void box(int x,int y,int w,int h,COLORREF color) const {
        RECT r{x,y,x+w,y+h};
        SetDCBrushColor(dc,color);
        FillRect(dc,&r,static_cast<HBRUSH>(GetStockObject(DC_BRUSH)));
    }
    void label(int x,int y,int w,const W& value,COLORREF color=ink,HFONT font=nullptr,bool right=false) const {
        RECT r{x,y,x+w,y+22};
        SetTextColor(dc,color);
        SelectObject(dc,font ? font : body);
        DrawTextW(dc,value.c_str(),-1,&r,DT_NOPREFIX|DT_VCENTER|DT_SINGLELINE|DT_END_ELLIPSIS|(right?DT_RIGHT:DT_LEFT));
    }
    void wire(int x,int y,int X,int Y,COLORREF color) const {
        SelectObject(dc,GetStockObject(DC_PEN));
        SetDCPenColor(dc,color);
        MoveToEx(dc,x,y,nullptr);
        LineTo(dc,X,Y);
    }
};

class App {
    HWND hwnd{};
    HFONT body{},title{},mono{};
    Trace trace;
    Path path;
    std::unique_ptr<NvidiaCapture> capture;
    W captureStatus;
    static constexpr UINT_PTR captureTimer=1;
    int selected{},tab{},width{},height{},scroll{},hoverX{-1},hoverY{-1};
    double zoom{1},center{.5};
    Summary wall,span,wait,cpu[CpuCount],passes[PassCount],queues[LaneCount];
    std::vector<double> spans;
    static constexpr int tableTop=350, rowHeight=22;
    int count() const { return int(trace.frames.size()); }
    Word hz() const { return trace.header.hz; }
    void resetView() { zoom=1; center=.5; }
    void redraw() const { InvalidateRect(hwnd,nullptr,FALSE); }
    void choose(int frame) {
        if (!count()) return;
        selected=std::clamp(frame,0,count()-1);
        if (tab==4) scroll=std::min(scroll,maxScroll());
        redraw();
    }
    void changeTab(int which) {
        tab=which;
        scroll=0;
        if (tab==3 && !trace.hardware.empty() && !trace.counters(selected+1,Shadows))
            choose(int(trace.hardware.begin()->first.first)-1);
        redraw();
    }
    void open(const Path& file) {
        auto data=load(file);
        trace=std::move(data);
        path=file;
        spans.clear();
        for (auto& f:trace.frames) spans.push_back(gpuSpan(f,hz()));
        wall=summarize(trace,[&](auto& f){return duration(f.wall,hz());});
        span=summarize(trace,[&](auto& f){return spans[std::size_t(f.id-1)];});
        wait=summarize(trace,[&](auto& f){return std::max(0.,duration(f.cpuWait,hz()));});
        for (int i=0;i<PassCount;++i) passes[i]=summarize(trace,[&](auto& f){return passMs(f,i);});
        for (int i=0;i<CpuCount;++i) cpu[i]=summarize(trace,[&](auto& f){return duration(f.cpu[i],hz());});
        for (int i=0;i<LaneCount;++i) queues[i]=summarize(trace,[&](auto& f){return duration(f.queue[i].ticks,f.queue[i].hz);});
        SetWindowTextW(hwnd,(file.filename().wstring()+L"  |  VoxelPerfViewer").c_str());
        resetView();
        choose(trace.hardware.empty() ? int(passes[Plants].worst) : int(trace.hardware.begin()->first.first)-1);
        changeTab(trace.hardware.empty()?0:3);
    }
    void browse(bool save) {
        if (save && !count()) return;
        wchar_t name[32768]{};
        OPENFILENAMEW d{};
        d.lStructSize=sizeof(d); d.hwndOwner=hwnd;
        d.lpstrFile=name; d.nMaxFile=DWORD(std::size(name));
        d.Flags=OFN_NOCHANGEDIR|OFN_PATHMUSTEXIST|(save?OFN_OVERWRITEPROMPT:OFN_FILEMUSTEXIST);
        d.lpstrFilter=save?L"CSV file\0*.csv\0":L"Voxel capture\0*.vperf\0All files\0*.*\0";
        d.lpstrDefExt=save?L"csv":L"vperf";
        if (save) {
            if (GetSaveFileNameW(&d)) {
                if (sameFile(path,name)) throw std::runtime_error("Choose a separate CSV file");
                exportCsv(trace,name);
            }
        } else if (GetOpenFileNameW(&d)) open(name);
    }
    void captureError(const std::exception& e,const NvidiaCapture& session) {
        W message=utf8(e.what());
        if (!session.diagnostics.empty()) message+=L"\n\nDiagnostics\n"+session.diagnostics.wstring();
        MessageBoxW(hwnd,message.c_str(),L"NVIDIA capture",MB_ICONERROR);
    }
    void startCapture() {
        if (capture) return;
        const auto viewer=NvidiaCapture::worldViewer();
        auto ngfx=NvidiaCapture::findNsight();
        wchar_t file[32768]{};
        OPENFILENAMEW d{};
        d.lStructSize=sizeof(d); d.hwndOwner=hwnd;
        d.lpstrFile=file; d.nMaxFile=DWORD(std::size(file));
        if (ngfx.empty()) {
            d.lpstrTitle=L"Locate NVIDIA Nsight Graphics (ngfx.exe)";
            d.lpstrFilter=L"Nsight Graphics CLI\0ngfx.exe\0";
            d.Flags=OFN_NOCHANGEDIR|OFN_FILEMUSTEXIST;
            if (!GetOpenFileNameW(&d)) return;
            ngfx=file;
        }
        lstrcpyW(file,L"Ecology5060.vperf");
        d.lpstrTitle=L"Capture Ecology / Invoker 1    -    180 warm-up frames, 12 GPU trace frames";
        d.lpstrFilter=L"Voxel capture\0*.vperf\0";
        d.lpstrDefExt=L"vperf";
        d.Flags=OFN_NOCHANGEDIR|OFN_PATHMUSTEXIST;
        if (!GetSaveFileNameW(&d)) return;
        auto session=std::make_unique<NvidiaCapture>();
        try {
            session->start(ngfx,viewer,file);
            captureStatus=session->status();
            if (!SetTimer(hwnd,captureTimer,250,nullptr)) throw std::runtime_error("Cannot monitor GPU capture.");
            capture=std::move(session);
            redraw();
        } catch (const std::exception& e) { captureError(e,*session); }
    }
    void pollCapture() {
        if (!capture) return;
        try {
            if (!capture->finishIfReady()) {
                const auto status=capture->status();
                if (status!=captureStatus) { captureStatus=status; redraw(); }
                return;
            }
            open(capture->output);
        } catch (const std::exception& e) {
            captureError(e,*capture);
        }
        KillTimer(hwnd,captureTimer);
        capture.reset();
        redraw();
    }
    bool cancelCapture() {
        if (!capture) return true;
        if (MessageBoxW(hwnd,L"Stop this capture and its Ecology window?",L"NVIDIA capture",
                        MB_YESNO|MB_DEFBUTTON2|MB_ICONQUESTION)!=IDYES) return false;
        KillTimer(hwnd,captureTimer);
        capture.reset();
        redraw();
        return true;
    }
    void history(Canvas c,const Frame& f) const {
        const auto area=width-40;
        c.box(20,84,area,62,panel);
        const double peak=std::max({1.,wall.p95,span.p95})*1.25;
        for (int i=0;i<count();++i) {
            int left=20+int(double(area)*i/count());
            int w=std::max(1,20+int(double(area)*(i+1)/count())-left-1);
            const auto cpuMs=duration(trace.frames[i].wall,hz());
            int h=std::max(1,int(std::min(1.,cpuMs/peak)*58));
            c.box(left,145-h,w,h,RGB(70,118,178));
            if (spans[i]>=0) c.box(left,143-int(std::min(1.,spans[i]/peak)*58),w,2,mint);
            if (cpuMs>peak || spans[i]>peak) c.box(left,84,w,3,rose);
        }
        c.box(20+int(area*(selected+.5)/count()),82,2,66,ink);
        c.label(20,54,150,L"Frame  "+to_wstring(f.id)+L"  /  "+to_wstring(count()),ink,title);
        c.label(180,54,150,L"Frame  "+num(duration(f.wall,hz()))+L" ms",blue);
        c.label(330,54,185,L"GPU span  "+num(spans[selected])+L" ms",mint);
        c.label(520,54,165,L"Fence  "+num(std::max(0.,duration(f.cpuWait,hz())))+L" ms",amber);
        c.label(690,54,160,L"Present  "+num(duration(f.cpu[Present],hz()))+L" ms",lavender);
        c.label(855,54,width-875,L"P95   Frame "+num(wall.p95)+L"   GPU "+num(span.p95)+L" ms",muted,nullptr,true);
    }
    void timeline(Canvas c,const Frame& f) const {
        const int left=144,right=width-30;
        double limit=std::max(.01,duration(f.wall,hz()));
        for (auto& q:f.queue) if (q.qpcAnchor && q.hz && q.ticks.end)
            limit=std::max(limit,offset(f,q,q.ticks.end,hz()));
        limit*=1.025;
        double lo=(center-.5/zoom)*limit, range=limit/zoom;
        const auto x=[&](double t){return left+int(std::clamp((t-lo)/range,-2.,3.)*(right-left));};
        c.box(left,176,right-left,116,panel);
        for (int i=0;i<=6;++i) {
            const auto at=lo+i*range/6;
            c.label(x(at)-30,151,74,num(at,range>6 ? 2:4)+L" ms",muted);
            c.box(x(at),176,1,116,line);
        }
        c.label(20,151,88,num(zoom,1)+L"x",muted,mono);
        c.label(20,177,125,L"CPU thread",ink);
        for (int i=0;i<LaneCount;++i)
            c.label(20,206+i*29,124,utf8(laneNames[i])+L"   "+(f.queue[i].submit?num(duration(f.queue[i].ticks,f.queue[i].hz)):L"idle"),ink);
        W tip;
        int state=SaveDC(c.dc);
        IntersectClipRect(c.dc,left,176,right,292);
        auto bar=[&](int y,double a,double b,COLORREF color,const W& label) {
            if (b<a) return;
            const int l=x(a),w=std::max(2,x(b)-l);
            c.box(l,y,w,20,color);
            if (w>46) c.label(l+4,y-1,w-6,label,bg);
            if (hoverY>=y && hoverY<=y+20 && hoverX>=l && hoverX<l+w)
                tip=label+L"    "+num(a,5)+L" .. "+num(b,5)+L" ms    ("+num(b-a,5)+L" ms)";
        };
        auto cpuBar=[&](Range r,COLORREF color,const W& label){
            if (r.start) bar(178,delta(r.start,f.wall.start,hz()),delta(r.end,f.wall.start,hz()),color,label);
        };
        for (int i=0;i<CpuCount;++i) cpuBar(f.cpu[i],i==Present ? lavender : colors[i%9],utf8(cpuNames[i]));
        cpuBar(f.cpuWait,amber,L"CPU fence "+to_wstring(f.cpuFence));
        // Include adjacent GPU work on the same QPC axis so a CPU stall can
        // be inspected against the submission it actually waited for.
        for (int k=std::max(0,selected-1);k<=std::min(count()-1,selected+1);++k) {
            for (int i=0;i<LaneCount;++i) {
                const auto& q=trace.frames[k].queue[i];
                if (!q.submit || !q.qpcAnchor || duration(q.ticks,q.hz)<0) {
                    if (selected==k && q.submit) c.label(left+8,206+i*29,330,L"Uncalibrated   /   see Queue events",muted);
                    continue;
                }
                const auto at=[&](Word t){return offset(f,q,t,hz());};
                const int y=207+i*29;
                if (k!=selected) {
                    bar(y,at(q.ticks.start),at(q.ticks.end),RGB(89,103,124),L"Frame "+to_wstring(k+1));
                    continue;
                }
                if (i==Direct) {
                    for (int j=0;j<Cascade0;++j)
                        bar(y,at(f.pass[j].start),at(f.pass[j].end),colors[j],utf8(passNames[j]));
                } else bar(y,at(q.ticks.start),at(q.ticks.end),i==Copy?amber:lavender,i==Copy?L"Upload":L"Ecology cull");
                if (q.wait) {
                    const auto& src=f.queue[q.producer];
                    if (src.qpcAnchor && src.hz && src.ticks.end) {
                        int a=x(offset(f,src,src.ticks.end,hz())), b=x(at(q.ticks.start));
                        c.wire(a,227+int(q.producer)*29,b,y,ink);
                        c.wire(b-3,y-5,b,y,ink);
                        c.wire(b+3,y-5,b,y,ink);
                    }
                }
            }
        }
        RestoreDC(c.dc,state);
        c.label(20,294,width-40,tip.empty() ? L"Pink = above 1.25x P95   /   Wheel over timeline to zoom   /   Double-click to reset   /   White links show fence dependencies   /   Grey bars show adjacent frames" : tip,muted);
    }
    static constexpr int order[]{Setup,Shadows,Cascade0,PlantShadow0,Cascade1,PlantShadow1,Cascade2,Cascade3,
                                  Ground,Plants,Opaque,Dither,Atlas,Shade,Clouds,Deferred,Post,PassCount};
    void grid(Canvas c,int y,const W& key,const std::vector<W>& items,COLORREF color=ink,int accent=-1) const {
        const int w=(width-225)/int(items.size());
        c.label(30,y,178,key,color);
        for (int i=0;i<int(items.size());++i)
            c.label(206+i*w,y,w-5,items[i],i==accent ? mint : color, c.mono,true);
    }
    int maxScroll() const {
        int rows=tab==3 ? PassCount+1 : tab==0 ? PassCount : tab==1 ? 16 :
            tab==4 && count() ? int(csmRows(trace.frames[selected]).size()) : 10;
        if (tab==4) return std::max(0,rows-(height-tableTop-98)/rowHeight);
        return std::max(0,rows-(height-tableTop-62)/rowHeight);
    }
    struct CsmRow { W label; std::vector<W> cells; };
    std::vector<CsmRow> csmRows(const Frame& f) const {
        std::vector<CsmRow> rows;
        const auto add=[&](const W& label,const auto& value) {
            auto& r=rows.emplace_back(CsmRow{label,{}});
            for (int i=0;i<csmCascades;++i) r.cells.push_back(value(i));
        };
        add(L"State",[&](int i) -> W {
            if (passMs(f,Cascade0+i)>=0) return L"Redrawn";
            if (!f.csm.recorded) return L"--";
            return f.csm.cascades[i].reasons&CsmDisabled ? L"Disabled" : L"Reused";
        });
        if (f.csm.recorded)
            add(L"Cache decision",[&](int i) { return utf8(csmReasonText(f.csm.cascades[i].reasons).c_str()); });
        add(L"Before draw (ms)",[&](int i) { return num(csmBeforeDrawMs(f,i)); });
        add(L"Cascade draw (ms)",[&](int i) { return num(passMs(f,Cascade0+i)); });
        if (f.csm.recorded) {
            const auto timing=[&](const wchar_t* label,Range CsmCascade::*stage) {
                add(label,[&](int i) { return num(duration(f.csm.cascades[i].*stage,f.queue[Direct].hz)); });
            };
            timing(L"Depth clear (ms)",&CsmCascade::clear);
            timing(L"Terrain / models (ms)",&CsmCascade::terrain);
            timing(L"Rigid objects (ms)",&CsmCascade::rigid);
            timing(L"Skinned objects (ms)",&CsmCascade::skinned);
        }
        add(L"Vegetation (ms)",[&](int i) { return num(i<2 ? passMs(f,PlantShadow0+i) : -1.); });
        add(L"Input triangles",[&](int i) { const auto& s=f.stats[Cascade0+i]; return s.valid ? to_wstring(s.primitives) : L"--"; });
        add(L"Clipped output",[&](int i) { const auto& s=f.stats[Cascade0+i]; return s.valid ? to_wstring(s.rasterOut) : L"--"; });
        if (f.csm.recorded) {
            const auto number=[&](const wchar_t* label,Word CsmCascade::*field) {
                add(label,[&](int i) { return to_wstring(f.csm.cascades[i].*field); });
            };
            number(L"Pages tested",&CsmCascade::testedPages);
            number(L"Pages submitted",&CsmCascade::submittedPages);
            number(L"Pages shared",&CsmCascade::sharedPages);
            for (int lod=0;lod<csmLods;++lod) {
                const auto& cascades=f.csm.cascades;
                if (std::none_of(std::begin(cascades),std::end(cascades),
                                 [lod](const CsmCascade& c) { return c.terrainLod[lod]!=0; })) continue;
                add(L"Terrain LOD "+to_wstring(lod),[&](int i) { return to_wstring(cascades[i].terrainLod[lod]); });
            }
            number(L"Unclassified terrain",&CsmCascade::unknownTerrain);
            number(L"Paged model triangles",&CsmCascade::modelTriangles);
            number(L"Extra snow triangles",&CsmCascade::snowExtraTriangles);
        }
        return rows;
    }
    void shadows(Canvas c,const Frame& f) const {
        const auto& d=f.csm;
        if (d.recorded) {
            const auto gpuHz=f.queue[Direct].hz;
            c.label(30,tableTop,width-60,L"Shadow-array transitions    To depth write  "+
                num(duration(d.toDepth,gpuHz))+L" ms    To shader read  "+num(duration(d.toShader,gpuHz))+L" ms",mint);
            W pages=L"Submitted page versions by number of cascades";
            for (int i=0;i<csmCascades;++i)
                pages+=L"    "+to_wstring(i+1)+L"x  "+to_wstring(d.pagesByCascadeCount[i]);
            c.label(30,tableTop+rowHeight,width-60,pages,muted);
        } else {
            c.label(30,tableTop,width-60,L"This trace contains cascade draw timings and derived gaps.",mint);
            c.label(30,tableTop+rowHeight,width-60,L"A current Release recording includes depth clears, draw categories, and cache decisions.",muted);
        }
        grid(c,tableTop+2*rowHeight,L"Cascade details",{L"CSM 0",L"CSM 1",L"CSM 2",L"CSM 3"},muted);
        const auto rows=csmRows(f);
        const int first=std::min(scroll,int(rows.size()));
        for (int i=first;i<int(rows.size());++i) {
            const int y=tableTop+rowHeight*(3+i-first);
            if (y>=height-32) break;
            if (i%2==0) c.box(20,y,width-40,rowHeight,panel);
            grid(c,y,rows[i].label,rows[i].cells);
        }
    }
    void pipeline(Canvas c,const Frame& f) const {
        bool hw=tab==3;
        if (hw && trace.hardware.empty()) {
            c.label(32,386,width-64,L"Hardware throughput requires an NVIDIA GPU Trace capture.",ink,title);
            c.label(32,420,width-64,L"Choose NVIDIA capture (Ctrl+N) on the recording PC. Pipeline shows portable D3D12 counts and sample rates.",muted);
            return;
        }
        if (hw) grid(c,tableTop,L"Peak throughput %",{L"SM",L"Raster",L"Color",L"Depth",L"L1/TEX",L"L2",L"DRAM",L"VAF",L"PES"},muted);
        else grid(c,tableTop,L"Direct passes",{L"ms",L"Avg",L"P95",L"Max",L"IA prim",L"VS",L"Raster in",L"Out",L"PS",L"CS",L"Passed",L"GSmpl/s"},muted);
        for (int r=scroll;r<PassCount+int(hw);++r) {
            const int i=order[r], y=tableTop+(r-scroll+1)*rowHeight;
            if (y+22>height-34) break;
            auto key=i==PassCount ? W(L"Compute / cull") : utf8(passNames[i]);
            if (i>=Cascade0 && i<PassCount) key=(i==PlantShadow0 || i==PlantShadow1 ? L"         " : L"    ")+key;
            const auto color=i==Plants ? mint : i==Shadows ? amber : ink;
            if (r%2==0) c.box(20,y,width-40,22,panel);
            if (hw) {
                auto m=trace.counters(f.id,i);
                std::vector<W> cells;
                int high=-1;
                for (int j=0;j<int(std::size(units));++j) {
                    cells.push_back(m ? num(m->pct[j],2) : L"--");
                    if (m && m->pct[j]>=0 && (high<0 || m->pct[j]>m->pct[high])) high=j;
                }
                grid(c,y,key,cells,color,high);
            } else {
                const auto& a=passes[i];
                const auto& s=f.stats[i];
                auto val=[&](Word n){return s.valid ? to_wstring(n) : L"--";};
                grid(c,y,key,{num(passMs(f,i)),num(a.mean),num(a.p95),num(a.peak),
                    val(s.primitives),val(s.vs),val(s.rasterIn),val(s.rasterOut),val(s.ps),val(s.cs),val(s.samples),
                    s.valid?num(rate(s.samples,passMs(f,i))):L"--"},color);
            }
        }
    }
    void processor(Canvas c,const Frame& f) const {
        const int middle=width*53/100,w=(middle-210)/4;
        const auto& s=f.sample;
        const W labels[]{L"CPU stages",L"ms",L"Avg",L"P95",L"Max"};
        for (int i=0;i<5;++i) c.label(i ? 185+(i-1)*w : 28,tableTop,i?w-4:150,labels[i],muted,body,i>0);
        auto timing=[&](int r,const W& key,double ms,const Summary& a) {
            if (r<scroll) return;
            int y=tableTop+rowHeight*(1+r-scroll);
            c.label(28,y,155,key);
            const double data[]{ms,a.mean,a.p95,a.peak};
            for (int i=0;i<4;++i) c.label(185+i*w,y,w-4,num(data[i]),i?ink:mint,mono,true);
        };
        timing(0,L"Frame wall",duration(f.wall,hz()),wall);
        timing(1,L"Fence wait",std::max(0.,duration(f.cpuWait,hz())),wait);
        for (int i=0;i<CpuCount;++i) {
            W key=utf8(cpuNames[i]);
            if (i==Wildlife || i==Birds || i==Upload) key=L"    "+key;
            timing(i+2,key,duration(f.cpu[i],hz()),cpu[i]);
        }
        const auto& h=trace.header;
        const std::vector<W> lines{
            utf8(h.cpu)+L"   /   "+to_wstring(h.cpuCount)+L" logical",
            L"Process CPU (~250 ms)     "+num(processPercent(trace,f),2)+L"% of system",
            L"RAM   "+mib(s.working)+L" MiB     Peak   "+mib(s.peak)+L" MiB",
            L"Private commit   "+mib(s.commit)+L" MiB",
            L"System free   "+mib(s.available)+L" / "+mib(s.physical)+L" MiB",
            W(s.gpuShared?L"Shared GPU   ":L"Local GPU   ")+(s.gpuBudget ? mib(s.gpuBytes)+L" / "+mib(s.gpuBudget)+L" MiB budget" : L"--"),
            L"Threads   "+to_wstring(s.threads)+L"     Handles   "+to_wstring(s.handles),
            L"GDI objects   "+to_wstring(s.gdi)+L"     USER objects   "+to_wstring(s.user),
            L"Page faults   "+to_wstring(s.pageFaults)+L"  (cumulative)",
            L"I/O read / written   "+mib(s.readBytes)+L" / "+mib(s.writeBytes)+L" MiB",
            L"Sample at   "+num(delta(s.qpc,trace.frames[0].wall.start,hz()))+L" ms",
            L"Ecology candidates   "+to_wstring(f.candidates)+L"     Pages   "+to_wstring(f.pages),
            L"Wolves   "+to_wstring(f.wolves)+L"     Birds   "+to_wstring(f.birds)+L"     Vertices   "+to_wstring(f.vertices),
            L"Cull threads dispatched   "+to_wstring(f.cullThreads),
            L"Build   "+utf8(h.build)+L"     Seed   "+to_wstring(h.seed)
        };
        for (int i=scroll;i<int(lines.size());++i)
            c.label(middle+16,tableTop+rowHeight*(i-scroll),width-middle-38,lines[i],i==0 ? mint:ink);
    }
    void events(Canvas c,const Frame& f) const {
        grid(c,tableTop,L"CPU calls  /  ms",{L"Wait",L"Needs",L"Submit",L"Signal",L"Fence",L"GPU start",L"GPU end",L"GPU ms",L"P95"},muted);
        for (int i=0;i<LaneCount;++i) {
            const auto& q=f.queue[i];
            auto cpuTime=[&](Word t){return relative(t,f,hz());};
            auto gpuTime=[&](Word t){return q.qpcAnchor && q.hz && t ? num(offset(f,q,t,hz()),5) : L"--";};
            grid(c,tableTop+rowHeight*(i+1),utf8(laneNames[i]),{cpuTime(q.wait),
                q.wait?utf8(laneNames[q.producer])+L" "+to_wstring(q.value):L"--",cpuTime(q.submit),cpuTime(q.signal),
                q.fence?to_wstring(q.fence):L"--",gpuTime(q.ticks.start),gpuTime(q.ticks.end),num(duration(q.ticks,q.hz),5),num(queues[i].p95)});
        }
        int y=tableTop+106;
        c.label(30,y,width-60,f.cpuFence ?
            L"CPU blocked on "+utf8(laneNames[f.cpuProducer])+L" fence "+to_wstring(f.cpuFence)+L" from "+relative(f.cpuWait.start,f,hz())+L" to "+relative(f.cpuWait.end,f,hz())+L" ms"
            : L"No blocking CPU fence wait",amber);
        c.label(30,y+30,width-60,L"Wait and Signal mark API calls. GPU ranges use each queue's calibration. Gaps may include scheduling, idle time and clock drift.",muted);
        c.label(30,y+60,width-60,L"QPC  "+to_wstring(hz())+L" Hz      Frame start  "+to_wstring(f.wall.start)+L"      CPU thread end  "+to_wstring(f.wall.end),mint,mono);
        for (int i=0;i<LaneCount;++i) {
            auto& q=f.queue[i];
            if (q.submit) c.label(30,y+90+25*i,width-60,utf8(laneNames[i])+L"   "+to_wstring(q.hz)+L" Hz    GPU ticks  "+to_wstring(q.ticks.start)+L" .. "+to_wstring(q.ticks.end)+L"    Anchor QPC  "+to_wstring(q.qpcAnchor),ink,mono);
        }
    }
    void draw(Canvas c) {
        c.box(0,0,width,height,bg);
        c.box(0,0,width,44,panel);
        c.label(20,11,200,L"VoxelPerfViewer",mint,title);
        c.box(width-458,7,190,30,capture?amber:mint);
        c.label(width-446,11,170,capture?L"Cancel capture":L"NVIDIA capture   Ctrl+N",bg);
        if (capture) c.label(210,11,width-680,captureStatus+L"   /   "+capture->output.filename().wstring(),amber);
        c.label(width-244,11,114,L"Open   Ctrl+O");
        c.label(width-122,11,120,L"CSV   Ctrl+E");
        if (!count()) {
            c.label(40,118,width-80,L"Open a .vperf capture or drop it anywhere in this window.",ink,title);
            c.label(40,152,width-80,L"Record with Ctrl+Shift+P in VoxelWorldViewer.",muted);
            c.label(40,221,width-80,L"NVIDIA GPU Trace   /   Ecology, Invoker 1",mint,title);
            if (capture) c.label(40,254,width-80,L"Saving to "+capture->output.wstring(),ink);
            else c.label(40,254,width-80,L"Press Ctrl+N to launch Ecology and open the hardware counters automatically after capture.",ink);
            c.label(40,281,width-80,L"180 warm-up frames   /   12 trace frames   /   Requires Nsight Graphics and the Release game on this PC.",muted);
            return;
        }
        const auto& f=trace.frames[selected];
        const wchar_t* terrains[]{L"Classic",L"Mars",L"Volcanic",L"Ecology"};
        if (!capture) c.label(190,11,width-660,utf8(trace.header.adapter)+L"   /   "+
            (f.terrain<4?terrains[f.terrain]:L"Other")+(f.selected ? L"   /   Invoker "+to_wstring(f.selected)+L" of "+to_wstring(f.invokers) :
            L"   /   Free target, "+to_wstring(f.invokers)+L" invokers")+
            L"   /   "+to_wstring(f.width)+L" x "+to_wstring(f.height)+L"   /   CSM "+to_wstring(f.csmResolution)+
            (f.vsync?L"   /   VSync":L"   /   Uncapped"),muted);
        history(c,f);
        timeline(c,f);
        const wchar_t* tabs[]{L"1   Pipeline",L"2   CPU & memory",L"3   Queue events",L"4   Hardware %",L"5   CSM details"};
        for (int i=0;i<int(std::size(tabs));++i) {
            int x=20+i*156;
            c.box(x,319,152,28,i==tab?RGB(40,71,83):panel);
            c.label(x+12,322,140,tabs[i],i==tab?mint:muted);
        }
        W guide=tab==0? L"Click a pass to jump to its slowest frame" : tab==1?L"Indented stages are included in their parent" :
            tab==2?L"Times relative to CPU frame start" : tab==3?L"Nsight throughput   /   -- unavailable" :
            L"Timing intervals and submitted geometry";
        if (tab==3 && !trace.hardware.empty()) guide=L"Nsight GPU Trace   /   Frames "+to_wstring(trace.hardware.begin()->first.first)+L" - "+to_wstring(trace.hardware.rbegin()->first.first);
        c.label(810,322,width-834,guide,muted,nullptr,true);
        int state=SaveDC(c.dc);
        IntersectClipRect(c.dc,0,tableTop,width,height-32);
        if (tab==0 || tab==3) pipeline(c,f);
        if (tab==1) processor(c,f);
        if (tab==2) events(c,f);
        if (tab==4) shadows(c,f);
        RestoreDC(c.dc,state);
        c.box(0,height-32,width,32,panel);
        c.label(20,height-27,width-40,trace.complete ?
            W(L"Left / Right   Step frame       Home / End   First / last       Drag chart   Scrub       ")+
            (maxScroll()>0 ? L"Wheel over table   Scroll rows       " : L"")+
            (tab==3?L"Green = highest measured unit throughput, % of sustained peak":L"Ctrl+E   Export full trace")
            : L"Incomplete file    /    Showing verified frames only",trace.complete ? muted:amber);
    }
    void click(int x,int y) {
        if (y>=7 && y<37 && x>=width-458 && x<width-268) {
            if (capture) cancelCapture(); else startCapture();
            return;
        }
        if (y<44 && x>=width-256) { browse(x>=width-132); return; }
        if (!count()) return;
        if (y>=82 && y<=148) { SetCapture(hwnd); scrub(x); }
        if (y>=319 && y<347 && x>=20 && x<800) changeTab((x-20)/156);
        if (tab==0 && y>=tableTop+rowHeight && y<height-32) {
            const int r=(y-tableTop)/rowHeight-1+scroll;
            if (r<PassCount && passes[order[r]].samples) choose(int(passes[order[r]].worst));
        }
    }
    void scrub(int x) { choose(int(double(x-20)*count()/std::max(1,width-40))); }
    void wheel(int x,int y,int direction) {
        if (!count()) return;
        if (y>=tableTop && maxScroll()>0) scroll=std::clamp(scroll-direction*3,0,maxScroll());
        else if (y>=150 && y<316) {
            double focus=std::clamp(double(x-144)/std::max(1,width-174),0.,1.)-.5;
            double next=std::clamp(zoom*(direction>0?2.:.5),1.,4096.);
            center=std::clamp(center+focus*(1/zoom-1/next),.5/next,1.-.5/next);
            zoom=next;
        } else choose(selected-direction);
        redraw();
    }
    void key(WPARAM k) {
        if (k>='1' && k<='5') changeTab(int(k-'1'));
        if (GetKeyState(VK_CONTROL)&0x8000) {
            if (k=='N') startCapture();
            if (k=='O') browse(false);
            if (k=='E') browse(true);
        }
        if (k==VK_LEFT || k==VK_RIGHT) choose(selected+(k==VK_RIGHT?1:-1));
        if (k==VK_HOME || k==VK_END) choose(k==VK_HOME?0:count()-1);
        if (k==VK_UP || k==VK_DOWN) { scroll=std::clamp(scroll+(k==VK_DOWN?1:-1),0,maxScroll()); redraw(); }
    }
    LRESULT dispatch(UINT msg,WPARAM w,LPARAM l) {
        int x=GET_X_LPARAM(l),y=GET_Y_LPARAM(l);
        switch (msg) {
        // A modal save or cancellation dialog runs its own message loop.
        case WM_TIMER: if (w==captureTimer && IsWindowEnabled(hwnd)) pollCapture(); return 0;
        case WM_CLOSE: if (cancelCapture()) DestroyWindow(hwnd); return 0;
        case WM_GETMINMAXINFO: reinterpret_cast<MINMAXINFO*>(l)->ptMinTrackSize={1130,690}; return 0;
        case WM_ERASEBKGND: return 1;
        case WM_SIZE: width=LOWORD(l); height=HIWORD(l); scroll=std::min(scroll,maxScroll()); redraw(); return 0;
        case WM_KEYDOWN: key(w); return 0;
        case WM_MOUSEMOVE:
            if (GetCapture()==hwnd) scrub(x);
            if ((hoverY>=176 && hoverY<292) || (y>=176 && y<292)) redraw();
            hoverX=x; hoverY=y; return 0;
        case WM_LBUTTONDOWN: click(x,y); return 0;
        case WM_LBUTTONUP: if (GetCapture()==hwnd) ReleaseCapture(); return 0;
        case WM_LBUTTONDBLCLK: resetView(); redraw(); return 0;
        case WM_MOUSEWHEEL: {
            POINT pt{x,y}; ScreenToClient(hwnd,&pt);
            wheel(pt.x,pt.y,GET_WHEEL_DELTA_WPARAM(w)>0?1:-1);
            return 0;
        }
        case WM_DROPFILES: {
            HDROP drop=reinterpret_cast<HDROP>(w);
            wchar_t file[32768]{};
            DragQueryFileW(drop,0,file,DWORD(std::size(file)));
            DragFinish(drop);
            open(file); return 0;
        }
        case WM_PAINT: {
            PAINTSTRUCT ps{};
            auto dc=BeginPaint(hwnd,&ps);
            auto mem=CreateCompatibleDC(dc);
            auto bmp=CreateCompatibleBitmap(dc,width,height);
            auto old=SelectObject(mem,bmp);
            SetBkMode(mem,TRANSPARENT);
            draw({mem,body,title,mono});
            BitBlt(dc,0,0,width,height,mem,0,0,SRCCOPY);
            SelectObject(mem,old); DeleteObject(bmp); DeleteDC(mem);
            EndPaint(hwnd,&ps); return 0;
        }
        case WM_DESTROY: PostQuitMessage(0); return 0;
        }
        return DefWindowProcW(hwnd,msg,w,l);
    }
    static LRESULT CALLBACK proc(HWND window,UINT msg,WPARAM w,LPARAM l) {
        auto app=reinterpret_cast<App*>(GetWindowLongPtrW(window,GWLP_USERDATA));
        if (msg==WM_NCCREATE) {
            app=static_cast<App*>(reinterpret_cast<CREATESTRUCTW*>(l)->lpCreateParams);
            app->hwnd=window;
            SetWindowLongPtrW(window,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(app));
        }
        if (!app) return DefWindowProcW(window,msg,w,l);
        try {return app->dispatch(msg,w,l);}
        catch (const std::exception& e) {MessageBoxA(window,e.what(),"VoxelPerfViewer",MB_ICONERROR); return 0;}
    }
public:
    ~App() { DeleteObject(body); DeleteObject(mono); DeleteObject(title); }
    int run(HINSTANCE instance,const Path& file) {
        auto font=[](int size,int weight,const wchar_t* face) {
            return CreateFontW(-size,0,0,0,weight,0,0,0,DEFAULT_CHARSET,0,0,CLEARTYPE_QUALITY,0,face);
        };
        body=font(15,FW_NORMAL,L"Segoe UI");
        mono=font(14,FW_NORMAL,L"Consolas");
        title=font(18,FW_SEMIBOLD,L"Segoe UI");
        WNDCLASSW wc{};
        wc.lpszClassName=L"VoxelPerfWindow"; wc.hInstance=instance; wc.lpfnWndProc=proc;
        wc.hCursor=LoadCursorW(nullptr,IDC_ARROW); wc.style=CS_DBLCLKS;
        RegisterClassW(&wc);
        RECT r{}; SystemParametersInfoW(SPI_GETWORKAREA,0,&r,0);
        if (!CreateWindowExW(WS_EX_ACCEPTFILES,wc.lpszClassName,L"VoxelPerfViewer",WS_OVERLAPPEDWINDOW,
            r.left+12,r.top+12,std::min(1440L,r.right-r.left-24),std::min(920L,r.bottom-r.top-24),
            nullptr,nullptr,instance,this)) throw std::runtime_error("Failed to create performance viewer");
        if (!file.empty()) open(file);
        ShowWindow(hwnd,SW_SHOWNORMAL);
        MSG msg{};
        while (GetMessageW(&msg,nullptr,0,0)>0) {TranslateMessage(&msg); DispatchMessageW(&msg);}
        return 0;
    }
};
} // namespace

int WINAPI wWinMain(HINSTANCE instance,HINSTANCE,PWSTR,int) {
    SetProcessDPIAware();
    int argc{};
    auto argv=CommandLineToArgvW(GetCommandLineW(),&argc);
    if (!argv) return 1;
    std::vector<W> args(argv,argv+argc);
    LocalFree(argv);
    try {
        if (argc==4 && args[1]==L"--csv") {
            if (sameFile(args[2],args[3])) return 1;
            auto trace=load(args[2]);
            exportCsv(trace,args[3]);
            return trace.complete ? 0 : 2;
        }
        if (argc==5 && args[1]==L"--merge-ngfx") {
            if (sameFile(args[2],args[4]) || sameFile(args[3],args[4])) return 1;
            merge(load(args[2]),args[3],args[4]);
            return 0;
        }
        if (argc>2) return 1;
        App app;
        return app.run(instance,argc==2?args[1]:L"");
    } catch (const std::exception& e) {
        if (argc>2) OutputDebugStringA(e.what());
        else MessageBoxA(nullptr,e.what(),"VoxelPerfViewer",MB_ICONERROR);
        return 1;
    }
}
