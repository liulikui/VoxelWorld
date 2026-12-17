#include "perf_capture.hpp"
#include "dx12_renderer.hpp"

#include <psapi.h>
#include <tlhelp32.h>
#include <cstdio>

namespace voxel::perf {
namespace {
Word ticks(FILETIME t) { return (Word(t.dwHighDateTime)<<32) | t.dwLowDateTime; }
Sample sampleSystem(Dx12Renderer& renderer) {
    Sample s{};
    s.qpc=now();
    HANDLE process=GetCurrentProcess();
    PROCESS_MEMORY_COUNTERS_EX memory{};
    if (GetProcessMemoryInfo(process,reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&memory),sizeof(memory))) {
        s.working=memory.WorkingSetSize;
        s.peak=memory.PeakWorkingSetSize;
        s.commit=memory.PrivateUsage;
        s.pageFaults=memory.PageFaultCount;
    }
    MEMORYSTATUSEX system{};
    system.dwLength=sizeof(system);
    if (GlobalMemoryStatusEx(&system)) {
        s.available=system.ullAvailPhys;
        s.physical=system.ullTotalPhys;
    }
    DWORD handles{};
    if (GetProcessHandleCount(process,&handles)) s.handles=handles;
    s.gdi=GetGuiResources(process,GR_GDIOBJECTS);
    s.user=GetGuiResources(process,GR_USEROBJECTS);
    IO_COUNTERS io{};
    if (GetProcessIoCounters(process,&io)) {
        s.readBytes=io.ReadTransferCount;
        s.writeBytes=io.WriteTransferCount;
    }
    const auto snapshot=CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS,0);
    if (snapshot!=INVALID_HANDLE_VALUE) {
        PROCESSENTRY32W entry{};
        entry.dwSize=sizeof(entry);
        if (Process32FirstW(snapshot,&entry)) do {
            if (entry.th32ProcessID==GetCurrentProcessId()) {
                s.threads=entry.cntThreads;
                break;
            }
        } while (Process32NextW(snapshot,&entry));
        CloseHandle(snapshot);
    }
    auto gpu=renderer.gpuMemoryInfo();
    s.gpuBytes=gpu.usage;
    s.gpuBudget=gpu.budget;
    s.gpuShared=gpu.shared;
    return s;
}
} // namespace

Recorder::Recorder(const std::filesystem::path& path, Dx12Renderer& renderer, Word seed, bool external)
    : markers(external) {
    Header h{};
    LARGE_INTEGER frequency{};
    QueryPerformanceFrequency(&frequency);
    h.hz=hz=frequency.QuadPart;
    h.cpuCount=GetActiveProcessorCount(ALL_PROCESSOR_GROUPS);
    FILETIME utc{};
    GetSystemTimeAsFileTime(&utc);
    h.startUtc=ticks(utc);
    h.seed=seed;
    std::snprintf(h.build,sizeof(h.build),"%s %s %s",VOXEL_APP_VERSION,VOXEL_GIT_SHA,VOXEL_BUILD_CONFIG);
    wchar_t name[128]{};
    DWORD bytes=sizeof(name);
    if (RegGetValueW(HKEY_LOCAL_MACHINE,L"HARDWARE\\DESCRIPTION\\System\\CentralProcessor\\0",
        L"ProcessorNameString",RRF_RT_REG_SZ,nullptr,name,&bytes)==ERROR_SUCCESS)
        WideCharToMultiByte(CP_UTF8,0,name,-1,h.cpu,sizeof(h.cpu),nullptr,nullptr);
    renderer.describePerfDevice(h);
    file.open(path,h);
}

Frame* Recorder::begin(Word start) {
    auto& f=slots[count%2];
    f={};
    f.id=count+1;
    f.wall.start=start;
    f.flags=markers ? 1 : 0;
    return &f;
}

Word Recorder::submit(Dx12Renderer& renderer) {
    renderer.setPerfFrame(nullptr);
    auto& f=slots[count%2];
    if (!f.queue[Direct].submit) return count; // e.g. zero-size viewport
    FILETIME created{}, exited{}, kernel{}, user{};
    if (GetProcessTimes(GetCurrentProcess(),&created,&exited,&kernel,&user)) {
        f.processQpc=now();
        f.kernel100ns=ticks(kernel);
        f.user100ns=ticks(user);
    }
    if (!sample.qpc || f.processQpc-sample.qpc >= hz/4) sample=sampleSystem(renderer);
    f.sample=sample;
    if (count) file.append(slots[(count-1)%2]);
    return ++count;
}

void Recorder::finish(Dx12Renderer& renderer) {
    renderer.setPerfFrame(nullptr);
    renderer.drainPerfFrame();
    if (count) file.append(slots[(count-1)%2]);
    file.finish();
}
} // namespace voxel::perf
