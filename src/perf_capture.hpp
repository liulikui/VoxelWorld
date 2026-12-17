#pragma once
#if VOXEL_PROFILING
#include "perf_format.hpp"
#include <windows.h>

namespace voxel {
class Dx12Renderer;
namespace perf {
inline Word now() {
    LARGE_INTEGER q;
    QueryPerformanceCounter(&q);
    return q.QuadPart;
}

// The renderer owns at most one outstanding submission. Its frame stays in the
// previous slot until the real frame fence and all query readbacks complete.
class Recorder {
    Writer file;
    Word hz{}, count{};
    Frame slots[2]{};
    Sample sample{};
    bool markers{};
public:
    Recorder(const std::filesystem::path& path, Dx12Renderer& renderer, Word seed, bool external);
    Frame* begin(Word start);
    Word submit(Dx12Renderer& renderer);
    void finish(Dx12Renderer& renderer);
};
} // namespace perf
} // namespace voxel
#define PERF_STAMP(target) do { if (trace) trace->target = perf::now(); } while (false)
#else
#define PERF_STAMP(target) ((void)0)
#endif
