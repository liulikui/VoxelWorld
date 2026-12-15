#pragma once

#include "dx12_renderer.hpp"

#include <windows.h>

#include <array>
#include <chrono>

namespace voxel {

class GpuProfilerWindow {
public:
    explicit GpuProfilerWindow(HWND owner);
    ~GpuProfilerWindow();

    GpuProfilerWindow(const GpuProfilerWindow&) = delete;
    GpuProfilerWindow& operator=(const GpuProfilerWindow&) = delete;

    void toggle();
    bool visible() const;
    void push(const MaterialGpuTiming& timing, double fps);

private:
    static constexpr std::size_t kHistorySize = 240;
    static constexpr std::size_t kQueueCount = 3;
    static constexpr std::size_t kPassCount = 9;

    struct Sample {
        std::array<double, kQueueCount> queues{};
        std::array<double, kPassCount> passes{};
        double totalMs{};
        double presentMs{};
        double fenceWaitMs{};
        double fps{};
        bool vsync{};
        bool copyTimingSupported{};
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
