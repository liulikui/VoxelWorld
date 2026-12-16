#pragma once

#include <windows.h>

#include <array>
#include <chrono>
#include <cstddef>

namespace voxel {

struct CpuFrameTiming {
    // Active CPU stage durations (ms), excluding GPU fence wait & Present/VSync wait.
    double physicsInputMs{};
    double terrainStreamMs{};
    double ecologyStreamMs{};
    double wildlifeMs{};
    double birdsMs{};
    double objectUploadMs{};
    double dx12RecordMs{};
    double uiStatusMs{};
    double otherCpuMs{};

    // Summary totals (ms).
    double cpuWorkMs{};
    double fenceWaitMs{};
    double presentMs{};
    double wallFrameMs{};

    // Contextual workload counters for instant bottleneck diagnosis.
    std::size_t activeWolves{};
    std::size_t activeBirds{};
    std::size_t dynamicVertices{};
    std::size_t visiblePages{};
    bool vsyncEnabled{true};
};

class CpuProfilerWindow {
public:
    explicit CpuProfilerWindow(HWND owner);
    ~CpuProfilerWindow();

    CpuProfilerWindow(const CpuProfilerWindow&) = delete;
    CpuProfilerWindow& operator=(const CpuProfilerWindow&) = delete;

    void toggle();
    bool visible() const;
    void push(const CpuFrameTiming& timing, double fps);

private:
    static constexpr std::size_t kHistorySize = 240;
    static constexpr std::size_t kSummaryCount = 3;
    static constexpr std::size_t kStageCount = 9;

    struct Sample {
        std::array<double, kSummaryCount> summary{};
        std::array<double, kStageCount> stages{};
        double cpuWorkMs{};
        double wallFrameMs{};
        double fenceWaitMs{};
        double presentMs{};
        double fps{};
        std::size_t activeWolves{};
        std::size_t activeBirds{};
        std::size_t dynamicVertices{};
        std::size_t visiblePages{};
        bool vsync{};
    };

    static LRESULT CALLBACK windowProc(HWND hwnd, UINT message, WPARAM wParam, LPARAM lParam);
    void paint(HDC hdc);
    void ensureWindow();

    HWND owner_{};
    HWND hwnd_{};
    HFONT uiFont_{};
    HFONT monoFont_{};
    std::array<Sample, kHistorySize> history_{};
    std::size_t head_{};
    std::size_t count_{};
    std::chrono::steady_clock::time_point lastRepaint_{};
};

}  // namespace voxel
