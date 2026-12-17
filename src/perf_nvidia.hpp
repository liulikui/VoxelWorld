#pragma once

#include "perf_analysis.hpp"
#include <windows.h>
#include <shlobj.h>
#include <memory>

namespace voxel::perf {
// Run the same Ecology / Invoker 1 scenario as capture-nvidia.ps1 without
// requiring a script, a shell, or an NVIDIA library on the analysis machine.
class NvidiaCapture {
    using Path=std::filesystem::path;
    struct Close {
        void operator()(HANDLE h) const noexcept {
            if (h!=INVALID_HANDLE_VALUE) CloseHandle(h);
        }
    };
    using Handle=std::unique_ptr<void,Close>;
    Handle job,process;
    Path raw;
    static constexpr int warmup=180, frames=12;

    static Path findFile(const Path& dir,const wchar_t* name) {
        namespace fs=std::filesystem;
        for (const auto& entry:fs::recursive_directory_iterator(dir,fs::directory_options::skip_permission_denied))
            if (entry.path().filename()==name && entry.is_regular_file()) return entry.path();
        return {};
    }
public:
    Path output, diagnostics;

    static Path findNsight() {
        namespace fs=std::filesystem;
        wchar_t folder[MAX_PATH]{};
        if (FAILED(SHGetFolderPathW(nullptr,CSIDL_PROGRAM_FILES,nullptr,0,folder))) return {};
        const auto root=Path(folder)/L"NVIDIA Corporation";
        if (!fs::is_directory(root)) return {};
        Path best;
        for (const auto& dir:fs::directory_iterator(root)) {
            if (!dir.is_directory() || dir.path().filename().wstring().find(L"Nsight Graphics ")!=0) continue;
            auto exe=findFile(dir.path(),L"ngfx.exe");
            if (!exe.empty() && (best.empty() || fs::last_write_time(exe)>fs::last_write_time(best))) best=exe;
        }
        return best;
    }

    static Path worldViewer() {
        wchar_t exe[32768]{};
        const auto n=GetModuleFileNameW(nullptr,exe,DWORD(std::size(exe)));
        if (!n || n>=std::size(exe)) throw std::runtime_error("Cannot locate VoxelPerfViewer.");
        auto viewer=Path(exe).parent_path()/L"VoxelWorldViewer.exe";
        if (!std::filesystem::is_regular_file(viewer))
            throw std::runtime_error("Capture requires the Release VoxelWorldViewer.exe beside VoxelPerfViewer.exe. "
                                     "Use the complete Release package on the recording PC.");
        return viewer;
    }

    void start(const Path& ngfx,const Path& viewer,const Path& destination) {
        namespace fs=std::filesystem;
        if (fs::exists(destination)) throw std::runtime_error("Choose a new capture filename. This file already exists.");
        output=destination;
        diagnostics=fs::temp_directory_path()/(L"vperf-"+std::to_wstring(GetCurrentProcessId())+L"-"+std::to_wstring(GetTickCount64()));
        if (!fs::create_directory(diagnostics)) throw std::runtime_error("Cannot create capture directory.");
        raw=diagnostics/L"recording.vperf";
        // ngfx receives the full viewer command line as one argument. Keep
        // the inner quotes around the trace path when TEMP contains spaces.
        std::wstring cmd=L"\""+ngfx.wstring()+L"\" --activity \"GPU Trace Profiler\" --platform Windows"
            L" --exe \""+viewer.wstring()+L"\" --dir \""+viewer.parent_path().wstring()+
            L"\" --args \"--terrain ecology --invokers 1 --perf-invoker 1 --perf-markers"
            L" --perf-capture \\\""+raw.wstring()+L"\\\" --perf-frames "+std::to_wstring(warmup+frames+600)+
            L"\" --output-dir \""+diagnostics.wstring()+L"\" --start-after-frames "+std::to_wstring(warmup)+
            L" --limit-to-frames "+std::to_wstring(frames)+L" --max-duration-ms 5000 --set-gpu-clocks unaltered --auto-export";

        // Limit cancellation to the profiler and the viewer it launches.
        job.reset(CreateJobObjectW(nullptr,nullptr));
        JOBOBJECT_EXTENDED_LIMIT_INFORMATION info{};
        info.BasicLimitInformation.LimitFlags=JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
        if (!job || !SetInformationJobObject(job.get(),JobObjectExtendedLimitInformation,&info,sizeof(info)))
            throw std::runtime_error("Cannot create the GPU capture job.");
        SECURITY_ATTRIBUTES sa{sizeof(sa),nullptr,TRUE};
        Handle log(CreateFileW((diagnostics/L"ngfx.log").c_str(),GENERIC_WRITE,FILE_SHARE_READ,&sa,CREATE_NEW,0,nullptr));
        Handle input(CreateFileW(L"NUL",GENERIC_READ,FILE_SHARE_READ|FILE_SHARE_WRITE,&sa,OPEN_EXISTING,0,nullptr));
        if (log.get()==INVALID_HANDLE_VALUE || input.get()==INVALID_HANDLE_VALUE)
            throw std::runtime_error("Cannot create Nsight diagnostic log.");
        STARTUPINFOW startup{};
        startup.cb=sizeof(startup);
        startup.dwFlags=STARTF_USESTDHANDLES;
        startup.hStdInput=input.get();
        startup.hStdOutput=startup.hStdError=log.get();
        PROCESS_INFORMATION pi{};
        if (!CreateProcessW(ngfx.c_str(),cmd.data(),nullptr,nullptr,TRUE,CREATE_NO_WINDOW|CREATE_SUSPENDED,
                            nullptr,diagnostics.c_str(),&startup,&pi))
            throw std::runtime_error("Could not launch Nsight Graphics.");
        process.reset(pi.hProcess);
        Handle thread(pi.hThread);
        if (!AssignProcessToJobObject(job.get(),process.get()) || ResumeThread(thread.get())==DWORD(-1)) {
            TerminateProcess(process.get(),1);
            throw std::runtime_error("Could not start the GPU capture job.");
        }
    }

    std::wstring status() const {
        std::error_code ec;
        const auto size=std::filesystem::file_size(raw,ec);
        if (ec || size<=sizeof(Header)+sizeof(Word)) return L"Starting Nsight Graphics...";
        Header header{};
        std::ifstream in(raw,std::ios::binary);
        if (!in.read(reinterpret_cast<char*>(&header),sizeof(header)) ||
            (header.frameBytes!=v1FrameBytes && header.frameBytes!=sizeof(Frame)))
            return L"Starting Nsight Graphics...";
        const auto n=(size-sizeof(Header)-sizeof(Word))/(header.frameBytes+sizeof(Word));
        if (n<warmup) return L"Ecology  /  Warm-up "+std::to_wstring(n)+L" of "+std::to_wstring(warmup);
        return L"Recording and exporting GPU trace...";
    }

    bool finishIfReady() const {
        const auto state=WaitForSingleObject(process.get(),0);
        if (state==WAIT_TIMEOUT) return false;
        if (state!=WAIT_OBJECT_0) throw std::runtime_error("Could not monitor Nsight Graphics.");
        // Some ngfx versions return an error when tearing down a successful
        // session. Validate the actual trace and exported counters instead.
        const auto report=findFile(diagnostics,L"GPUTRACE_REGIMES.xls");
        if (report.empty() || !std::filesystem::is_regular_file(raw))
            throw std::runtime_error("GPU Trace export failed. Check NVIDIA counter access, Nsight GPU Trace support "
                                     "and that VoxelWorldViewer was built with profiling enabled.");
        const auto merged=diagnostics/L"merged.vperf";
        merge(load(raw),report,merged);
        // Do not overwrite a file created while the profiler was running.
        if (!MoveFileExW(merged.c_str(),output.c_str(),MOVEFILE_COPY_ALLOWED))
            throw std::runtime_error("Cannot save the selected file. The capture is available as merged.vperf in diagnostics.");
        return true;
    }
};
} // namespace voxel::perf
