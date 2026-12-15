#include "gpu_profiler_window.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace voxel {
namespace {

constexpr wchar_t kProfilerClass[] = L"VoxelWorldGpuProfilerWindow";

struct PassMeta {
    const wchar_t* name;
    COLORREF color;
};

constexpr std::array<PassMeta, 3> kQueues{{
    {L"Direct Queue", RGB(66, 165, 245)},
    {L"Compute Queue", RGB(38, 198, 218)},
    {L"Copy Queue", RGB(255, 183, 77)},
}};

constexpr std::array<PassMeta, 9> kPasses{{
    {L"Upload / Cull", RGB(120, 144, 156)},
    {L"Shadows (CSM)", RGB(255, 167, 38)},
    {L"Terrain G-Buf", RGB(66, 165, 245)},
    {L"Ecology G-Buf", RGB(102, 187, 106)},
    {L"Material Atlas", RGB(171, 71, 188)},
    {L"Material Shade", RGB(38, 198, 218)},
    {L"Clouds", RGB(129, 212, 250)},
    {L"Deferred / Sky", RGB(255, 213, 79)},
    {L"TAA / ToneMap", RGB(236, 64, 122)},
}};

double clampNonNeg(double v) { return std::isfinite(v) && v > 0 ? v : 0.0; }

double percentile95(std::vector<double>& values) {
    if (values.empty()) return 0.0;
    const std::size_t idx = std::min(values.size() - 1, std::size_t(std::ceil(values.size() * 0.95)) - 1);
    std::nth_element(values.begin(), values.begin() + idx, values.end());
    return values[idx];
}

double niceCeiling(double maxMs) {
    constexpr double steps[]{4.0, 8.5, 17.5, 25.0, 35.0, 50.0, 75.0, 100.0, 150.0};
    for (double s : steps) {
        if (maxMs <= s * 0.92) return s;
    }
    return std::ceil(maxMs / 25.0) * 25.0;
}

}  // namespace

GpuProfilerWindow::GpuProfilerWindow(HWND owner) : owner_(owner) {
    uiFont_ = CreateFontW(-13, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE, DEFAULT_CHARSET, OUT_DEFAULT_PRECIS,
                          CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY, DEFAULT_PITCH | FF_DONTCARE, L"Segoe UI");
    monoFont_ = CreateFontW(-13, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE, DEFAULT_CHARSET, OUT_DEFAULT_PRECIS,
                            CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY, FIXED_PITCH | FF_MODERN, L"Consolas");
}

GpuProfilerWindow::~GpuProfilerWindow() {
    if (hwnd_ && IsWindow(hwnd_)) DestroyWindow(hwnd_);
    if (uiFont_) DeleteObject(uiFont_);
    if (monoFont_) DeleteObject(monoFont_);
}

void GpuProfilerWindow::ensureWindow() {
    if (hwnd_ && IsWindow(hwnd_)) return;
    HINSTANCE instance = GetModuleHandleW(nullptr);
    WNDCLASSEXW wc{};
    wc.cbSize = sizeof(wc);
    wc.style = CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc = windowProc;
    wc.hInstance = instance;
    wc.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    wc.lpszClassName = kProfilerClass;
    RegisterClassExW(&wc);

    RECT ownerRect{};
    GetWindowRect(owner_, &ownerRect);
    const int width = 640, height = 520;
    const int x = std::max(0, int(ownerRect.right) - width - 24);
    const int y = std::max(0, int(ownerRect.top) + 72);
    hwnd_ = CreateWindowExW(WS_EX_TOOLWINDOW, kProfilerClass,
                            L"GPU Timing Profiler  [Ctrl+Shift+G]",
                            WS_POPUP | WS_CAPTION | WS_SYSMENU | WS_THICKFRAME,
                            x, y, width, height, owner_, nullptr, instance, this);
}

void GpuProfilerWindow::toggle() {
    ensureWindow();
    if (!hwnd_) return;
    if (IsWindowVisible(hwnd_)) {
        ShowWindow(hwnd_, SW_HIDE);
    } else {
        ShowWindow(hwnd_, SW_SHOWNOACTIVATE);
        InvalidateRect(hwnd_, nullptr, FALSE);
    }
}

bool GpuProfilerWindow::visible() const {
    return hwnd_ && IsWindow(hwnd_) && IsWindowVisible(hwnd_);
}

void GpuProfilerWindow::push(const MaterialGpuTiming& timing, double fps) {
    Sample s{};
    s.queues[0] = clampNonNeg(timing.directQueueMs);
    s.queues[1] = clampNonNeg(timing.computeQueueMs);
    s.queues[2] = clampNonNeg(timing.copyQueueMs);
    s.passes[0] = clampNonNeg(timing.uploadMs);
    s.passes[1] = clampNonNeg(timing.shadowMs);
    s.passes[2] = clampNonNeg(timing.terrainMs);
    s.passes[3] = clampNonNeg(timing.ecologyMs);
    s.passes[4] = clampNonNeg(timing.atlasMs);
    s.passes[5] = clampNonNeg(timing.materialMs);
    s.passes[6] = clampNonNeg(timing.cloudsMs);
    s.passes[7] = clampNonNeg(timing.deferredMs);
    s.passes[8] = clampNonNeg(timing.postMs);
    s.totalMs = clampNonNeg(timing.totalMs);
    s.presentMs = clampNonNeg(timing.presentMs);
    s.fenceWaitMs = clampNonNeg(timing.fenceWaitMs);
    s.fps = clampNonNeg(fps);
    s.vsync = timing.vsyncEnabled;
    s.copyTimingSupported = timing.copyQueueTimingSupported;

    history_[head_] = s;
    head_ = (head_ + 1) % kHistorySize;
    if (count_ < kHistorySize) ++count_;

    if (visible()) {
        const auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration<double, std::milli>(now - lastRepaint_).count() >= 50.0) {
            lastRepaint_ = now;
            InvalidateRect(hwnd_, nullptr, FALSE);
        }
    }
}

LRESULT CALLBACK GpuProfilerWindow::windowProc(HWND hwnd, UINT message, WPARAM wParam, LPARAM lParam) {
    if (message == WM_NCCREATE) {
        auto* create = reinterpret_cast<CREATESTRUCTW*>(lParam);
        SetWindowLongPtrW(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(create->lpCreateParams));
        return TRUE;
    }
    auto* self = reinterpret_cast<GpuProfilerWindow*>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));
    if (!self) return DefWindowProcW(hwnd, message, wParam, lParam);
    if (message == WM_CLOSE) {
        ShowWindow(hwnd, SW_HIDE);
        return 0;
    }
    if (message == WM_KEYDOWN && wParam == 'G' &&
        (GetKeyState(VK_CONTROL) & 0x8000) && (GetKeyState(VK_SHIFT) & 0x8000)) {
        ShowWindow(hwnd, SW_HIDE);
        return 0;
    }
    if (message == WM_ERASEBKGND) return 1;
    if (message == WM_PAINT) {
        PAINTSTRUCT ps{};
        HDC hdc = BeginPaint(hwnd, &ps);
        self->paint(hdc);
        EndPaint(hwnd, &ps);
        return 0;
    }
    return DefWindowProcW(hwnd, message, wParam, lParam);
}

void GpuProfilerWindow::paint(HDC hdc) {
    RECT rc{};
    GetClientRect(hwnd_, &rc);
    const int W = std::max(1, int(rc.right - rc.left));
    const int H = std::max(1, int(rc.bottom - rc.top));

    HDC mem = CreateCompatibleDC(hdc);
    HBITMAP bmp = CreateCompatibleBitmap(hdc, W, H);
    HGDIOBJ oldBmp = SelectObject(mem, bmp);

    const COLORREF bgColor = RGB(15, 20, 27);
    const COLORREF panelColor = RGB(22, 30, 40);
    const COLORREF borderColor = RGB(46, 61, 76);
    const COLORREF textColor = RGB(232, 238, 244);
    const COLORREF mutedColor = RGB(155, 174, 191);

    HBRUSH bgBrush = CreateSolidBrush(bgColor);
    FillRect(mem, &rc, bgBrush);
    DeleteObject(bgBrush);
    SetBkMode(mem, TRANSPARENT);

    // Aggregate statistics over the rolling window
    double sumTotal = 0.0, maxTotal = 0.0;
    std::array<double, kQueueCount> sumQueues{};
    std::array<double, kPassCount> sumPasses{};
    std::vector<double> totalSamples;
    std::array<std::vector<double>, kQueueCount> queueSamples;
    std::array<std::vector<double>, kPassCount> passSamples;
    totalSamples.reserve(count_);
    for (auto& v : queueSamples) v.reserve(count_);
    for (auto& v : passSamples) v.reserve(count_);

    const std::size_t oldest = (head_ + kHistorySize - count_) % kHistorySize;
    for (std::size_t i = 0; i < count_; ++i) {
        const auto& s = history_[(oldest + i) % kHistorySize];
        sumTotal += s.totalMs;
        maxTotal = std::max(maxTotal, s.totalMs);
        totalSamples.push_back(s.totalMs);
        for (std::size_t q = 0; q < kQueueCount; ++q) {
            sumQueues[q] += s.queues[q];
            queueSamples[q].push_back(s.queues[q]);
        }
        for (std::size_t p = 0; p < kPassCount; ++p) {
            sumPasses[p] += s.passes[p];
            passSamples[p].push_back(s.passes[p]);
        }
    }
    const Sample latest = count_ ? history_[(head_ + kHistorySize - 1) % kHistorySize] : Sample{};
    const double avgTotal = count_ ? sumTotal / double(count_) : 0.0;
    const double p95Total = percentile95(totalSamples);

    // Header summary
    SelectObject(mem, monoFont_);
    SetTextColor(mem, textColor);
    std::wostringstream hdr;
    hdr << std::fixed << std::setprecision(2)
        << L"GPU " << latest.totalMs << L" ms  (Avg " << avgTotal << L" | P95 " << p95Total << L" | Max " << maxTotal
        << L")   " << std::setprecision(0) << latest.fps << L" FPS";
    RECT hdrRect{12, 8, W - 12, 26};
    DrawTextW(mem, hdr.str().c_str(), -1, &hdrRect, DT_LEFT | DT_SINGLELINE | DT_VCENTER);

    SetTextColor(mem, mutedColor);
    std::wostringstream sub;
    sub << std::fixed << std::setprecision(2)
        << L"Present " << latest.presentMs << L" ms  |  Fence wait " << latest.fenceWaitMs
        << L" ms  |  VSync " << (latest.vsync ? L"On" : L"Off")
        << L"  |  Window " << count_ << L" frames";
    RECT subRect{12, 26, W - 12, 42};
    DrawTextW(mem, sub.str().c_str(), -1, &subRect, DT_LEFT | DT_SINGLELINE | DT_VCENTER);

    // Layout: stacked history graph on top, 3-queue panel in middle, pass breakdown below
    const int margin = 12;
    const int queueHeight = int(kQueueCount) * 19 + 26;
    const int breakdownHeight = int(kPassCount) * 19 + 26;
    const int graphTop = 48;
    const int graphBottom = std::max(graphTop + 72, H - breakdownHeight - queueHeight - margin - 14);
    const int graphLeft = margin + 42;
    const int graphRight = W - margin;

    RECT graphBox{margin, graphTop, graphRight, graphBottom};
    HBRUSH panelBrush = CreateSolidBrush(panelColor);
    HPEN borderPen = CreatePen(PS_SOLID, 1, borderColor);
    HGDIOBJ oldBrush = SelectObject(mem, panelBrush);
    HGDIOBJ oldPen = SelectObject(mem, borderPen);
    Rectangle(mem, graphBox.left, graphBox.top, graphBox.right, graphBox.bottom);

    const double ceilMs = niceCeiling(std::max(maxTotal, 4.0));
    const int plotTop = graphTop + 8;
    const int plotBottom = graphBottom - 8;
    const int plotH = std::max(1, plotBottom - plotTop);
    const int plotW = std::max(1, graphRight - 6 - graphLeft);

    auto yForMs = [&](double ms) {
        const double frac = std::clamp(ms / ceilMs, 0.0, 1.0);
        return plotBottom - int(std::lround(frac * plotH));
    };

    // Reference budget lines (30 / 60 / 120 FPS)
    const std::array<std::pair<double, COLORREF>, 3> budgets{{
        {8.33, RGB(56, 130, 145)},
        {16.67, RGB(70, 150, 95)},
        {33.33, RGB(180, 125, 45)},
    }};
    SelectObject(mem, monoFont_);
    for (const auto& [bMs, bCol] : budgets) {
        if (bMs > ceilMs * 1.02) continue;
        const int y = yForMs(bMs);
        HPEN pen = CreatePen(PS_DOT, 1, bCol);
        SelectObject(mem, pen);
        MoveToEx(mem, graphLeft, y, nullptr);
        LineTo(mem, graphRight - 4, y);
        DeleteObject(pen);
        SetTextColor(mem, bCol);
        std::wostringstream lbl;
        lbl << std::fixed << std::setprecision(1) << bMs;
        RECT lr{margin + 2, y - 7, graphLeft - 4, y + 7};
        DrawTextW(mem, lbl.str().c_str(), -1, &lr, DT_RIGHT | DT_SINGLELINE | DT_VCENTER);
    }
    // Top & zero labels
    SetTextColor(mem, mutedColor);
    {
        std::wostringstream topLbl;
        topLbl << std::fixed << std::setprecision(0) << ceilMs << L"ms";
        RECT lr{margin + 2, plotTop - 2, graphLeft - 4, plotTop + 12};
        DrawTextW(mem, topLbl.str().c_str(), -1, &lr, DT_RIGHT | DT_SINGLELINE);
    }

    // Stacked frame history bars
    if (count_ > 0) {
        std::array<HBRUSH, kPassCount> passBrushes{};
        for (std::size_t p = 0; p < kPassCount; ++p) passBrushes[p] = CreateSolidBrush(kPasses[p].color);
        for (std::size_t i = 0; i < count_; ++i) {
            const int x0 = graphLeft + int((i * std::size_t(plotW)) / kHistorySize);
            const int x1 = std::max(x0 + 1, graphLeft + int(((i + 1) * std::size_t(plotW)) / kHistorySize));
            const auto& s = history_[(oldest + i) % kHistorySize];
            double acc = 0.0;
            for (std::size_t p = 0; p < kPassCount; ++p) {
                const double next = acc + s.passes[p];
                const int y0 = yForMs(next);
                const int y1 = yForMs(acc);
                if (y1 > y0) {
                    RECT bar{x0, y0, x1, y1};
                    FillRect(mem, &bar, passBrushes[p]);
                }
                acc = next;
            }
        }
        for (HBRUSH b : passBrushes) DeleteObject(b);
    }

    // Middle panel: 3 DX12 hardware queues (Direct / Compute / Copy)
    const int queueTop = graphBottom + 8;
    const int queueBottom = queueTop + queueHeight;
    SelectObject(mem, panelBrush);
    SelectObject(mem, borderPen);
    Rectangle(mem, margin, queueTop, W - margin, queueBottom);

    SelectObject(mem, monoFont_);
    SetTextColor(mem, mutedColor);
    RECT qHdr{margin + 26, queueTop + 4, W - margin - 8, queueTop + 20};
    DrawTextW(mem, L"Hardware Queue     Avg ms   P95 ms   Share", -1, &qHdr, DT_LEFT | DT_SINGLELINE);

    const int barAreaLeft = margin + 315;
    const int barAreaRight = W - margin - 10;
    const int barAreaW = std::max(20, barAreaRight - barAreaLeft);

    for (std::size_t q = 0; q < kQueueCount; ++q) {
        const int rowY = queueTop + 22 + int(q) * 19;
        if (rowY + 16 > queueBottom) break;
        const double avg = count_ ? sumQueues[q] / double(count_) : 0.0;
        const double p95 = percentile95(queueSamples[q]);
        const double share = avgTotal > 1e-6 ? (avg / avgTotal) * 100.0 : 0.0;

        RECT swatch{margin + 10, rowY + 3, margin + 20, rowY + 13};
        HBRUSH sb = CreateSolidBrush(kQueues[q].color);
        FillRect(mem, &swatch, sb);
        DeleteObject(sb);

        SetTextColor(mem, textColor);
        std::wostringstream row;
        if (q == 2 && count_ > 0 && !latest.copyTimingSupported) {
            row << std::left << std::setw(15) << kQueues[q].name << L"     N/A      N/A    N/A";
        } else {
            row << std::left << std::setw(15) << kQueues[q].name
                << std::right << std::fixed << std::setprecision(2)
                << std::setw(8) << avg << std::setw(9) << p95
                << std::setprecision(1) << std::setw(6) << share << L"%";
        }
        RECT textRect{margin + 26, rowY, barAreaLeft - 8, rowY + 16};
        DrawTextW(mem, row.str().c_str(), -1, &textRect, DT_LEFT | DT_SINGLELINE | DT_VCENTER);

        RECT track{barAreaLeft, rowY + 4, barAreaRight, rowY + 12};
        HBRUSH tb = CreateSolidBrush(RGB(34, 45, 58));
        FillRect(mem, &track, tb);
        DeleteObject(tb);

        const int fillW = int(std::lround(std::clamp(share / 100.0, 0.0, 1.0) * barAreaW));
        if (fillW > 0) {
            RECT fill{barAreaLeft, rowY + 4, barAreaLeft + fillW, rowY + 12};
            HBRUSH fb = CreateSolidBrush(kQueues[q].color);
            FillRect(mem, &fill, fb);
            DeleteObject(fb);
        }
    }

    // Lower panel: per-pass breakdown bars
    const int breakTop = queueBottom + 8;
    const int breakBottom = H - margin;
    SelectObject(mem, panelBrush);
    SelectObject(mem, borderPen);
    Rectangle(mem, margin, breakTop, W - margin, breakBottom);

    SelectObject(mem, monoFont_);
    SetTextColor(mem, mutedColor);
    RECT colHdr{margin + 26, breakTop + 4, W - margin - 8, breakTop + 20};
    DrawTextW(mem, L"Render Pass        Avg ms   P95 ms   Share", -1, &colHdr, DT_LEFT | DT_SINGLELINE);

    for (std::size_t p = 0; p < kPassCount; ++p) {
        const int rowY = breakTop + 22 + int(p) * 19;
        if (rowY + 16 > breakBottom) break;
        const double avgP = count_ ? sumPasses[p] / double(count_) : 0.0;
        const double p95P = percentile95(passSamples[p]);
        const double share = avgTotal > 1e-6 ? (100.0 * avgP / avgTotal) : 0.0;

        HBRUSH swBrush = CreateSolidBrush(kPasses[p].color);
        RECT swatch{margin + 10, rowY + 3, margin + 20, rowY + 13};
        FillRect(mem, &swatch, swBrush);

        SelectObject(mem, uiFont_);
        SetTextColor(mem, textColor);
        RECT nameRect{margin + 26, rowY, margin + 140, rowY + 17};
        DrawTextW(mem, kPasses[p].name, -1, &nameRect, DT_LEFT | DT_SINGLELINE | DT_VCENTER);

        SelectObject(mem, monoFont_);
        SetTextColor(mem, mutedColor);
        std::wostringstream num;
        num << std::fixed << std::setprecision(2) << std::setw(6) << avgP
            << L"   " << std::setw(6) << p95P
            << L"   " << std::setprecision(1) << std::setw(4) << share << L"%";
        RECT numRect{margin + 142, rowY, barAreaLeft - 8, rowY + 17};
        DrawTextW(mem, num.str().c_str(), -1, &numRect, DT_LEFT | DT_SINGLELINE | DT_VCENTER);

        // Background track + proportional fill bar
        HBRUSH trackBrush = CreateSolidBrush(RGB(32, 43, 56));
        RECT track{barAreaLeft, rowY + 4, barAreaRight, rowY + 13};
        FillRect(mem, &track, trackBrush);
        DeleteObject(trackBrush);

        const int fillW = int(std::lround(std::clamp(share / 100.0, 0.0, 1.0) * barAreaW));
        if (fillW > 0) {
            RECT fill{barAreaLeft, rowY + 4, barAreaLeft + fillW, rowY + 13};
            FillRect(mem, &fill, swBrush);
        }
        DeleteObject(swBrush);
    }

    SelectObject(mem, oldBrush);
    SelectObject(mem, oldPen);
    DeleteObject(panelBrush);
    DeleteObject(borderPen);

    BitBlt(hdc, 0, 0, W, H, mem, 0, 0, SRCCOPY);
    SelectObject(mem, oldBmp);
    DeleteObject(bmp);
    DeleteDC(mem);
}

}  // namespace voxel
