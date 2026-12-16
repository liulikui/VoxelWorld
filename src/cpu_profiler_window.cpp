#include "cpu_profiler_window.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace voxel {
namespace {

constexpr wchar_t kCpuProfilerClass[] = L"VoxelWorldCpuProfilerWindow";

struct StageMeta {
    const wchar_t* name;
    COLORREF color;
};

constexpr std::array<StageMeta, 3> kSummary{{
    {L"CPU Active Work", RGB(66, 165, 245)},
    {L"GPU Fence Wait",  RGB(255, 167, 38)},
    {L"Present / VSync", RGB(156, 163, 175)},
}};

constexpr std::array<StageMeta, 9> kStages{{
    {L"Physics / Input", RGB(120, 144, 156)},
    {L"Terrain Stream",  RGB(66, 165, 245)},
    {L"Ecology Stream",  RGB(102, 187, 106)},
    {L"Wildlife (MANN)", RGB(255, 167, 38)},
    {L"Birds (Flocks)",  RGB(38, 198, 218)},
    {L"Obj / Motion Up", RGB(236, 64, 122)},
    {L"DX12 Record",     RGB(171, 71, 188)},
    {L"UI / Status",     RGB(255, 213, 79)},
    {L"Other CPU",       RGB(141, 160, 178)},
}};

double clampNonNeg(double v) { return std::isfinite(v) && v > 0.0 ? v : 0.0; }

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

CpuProfilerWindow::CpuProfilerWindow(HWND owner) : owner_(owner) {
    uiFont_ = CreateFontW(-13, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE, DEFAULT_CHARSET, OUT_DEFAULT_PRECIS,
                          CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY, DEFAULT_PITCH | FF_DONTCARE, L"Segoe UI");
    monoFont_ = CreateFontW(-13, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE, DEFAULT_CHARSET, OUT_DEFAULT_PRECIS,
                            CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY, FIXED_PITCH | FF_MODERN, L"Consolas");
}

CpuProfilerWindow::~CpuProfilerWindow() {
    if (hwnd_ && IsWindow(hwnd_)) DestroyWindow(hwnd_);
    if (uiFont_) DeleteObject(uiFont_);
    if (monoFont_) DeleteObject(monoFont_);
}

void CpuProfilerWindow::ensureWindow() {
    if (hwnd_ && IsWindow(hwnd_)) return;
    HINSTANCE instance = GetModuleHandleW(nullptr);
    WNDCLASSEXW wc{};
    wc.cbSize = sizeof(wc);
    wc.style = CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc = windowProc;
    wc.hInstance = instance;
    wc.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    wc.lpszClassName = kCpuProfilerClass;
    RegisterClassExW(&wc);

    RECT ownerRect{};
    GetWindowRect(owner_, &ownerRect);
    const int width = 650, height = 528;
    const int x = std::max(0, int(ownerRect.left) + 24);
    const int y = std::max(0, int(ownerRect.top) + 72);
    hwnd_ = CreateWindowExW(WS_EX_TOOLWINDOW, kCpuProfilerClass,
                            L"CPU Timing Profiler  [Ctrl+Shift+C]",
                            WS_POPUP | WS_CAPTION | WS_SYSMENU | WS_THICKFRAME,
                            x, y, width, height, owner_, nullptr, instance, this);
}

void CpuProfilerWindow::toggle() {
    ensureWindow();
    if (!hwnd_) return;
    if (IsWindowVisible(hwnd_)) {
        ShowWindow(hwnd_, SW_HIDE);
    } else {
        ShowWindow(hwnd_, SW_SHOWNOACTIVATE);
        InvalidateRect(hwnd_, nullptr, FALSE);
    }
}

bool CpuProfilerWindow::visible() const {
    return hwnd_ && IsWindow(hwnd_) && IsWindowVisible(hwnd_);
}

void CpuProfilerWindow::push(const CpuFrameTiming& timing, double fps) {
    Sample s{};
    s.stages[0] = clampNonNeg(timing.physicsInputMs);
    s.stages[1] = clampNonNeg(timing.terrainStreamMs);
    s.stages[2] = clampNonNeg(timing.ecologyStreamMs);
    s.stages[3] = clampNonNeg(timing.wildlifeMs);
    s.stages[4] = clampNonNeg(timing.birdsMs);
    s.stages[5] = clampNonNeg(timing.objectUploadMs);
    s.stages[6] = clampNonNeg(timing.dx12RecordMs);
    s.stages[7] = clampNonNeg(timing.uiStatusMs);
    s.stages[8] = clampNonNeg(timing.otherCpuMs);

    double stageSum = 0.0;
    for (double v : s.stages) stageSum += v;
    s.cpuWorkMs = std::max(clampNonNeg(timing.cpuWorkMs), stageSum);
    s.fenceWaitMs = clampNonNeg(timing.fenceWaitMs);
    s.presentMs = clampNonNeg(timing.presentMs);
    s.wallFrameMs = std::max(clampNonNeg(timing.wallFrameMs), s.cpuWorkMs + s.fenceWaitMs + s.presentMs);

    s.summary[0] = s.cpuWorkMs;
    s.summary[1] = s.fenceWaitMs;
    s.summary[2] = s.presentMs;
    s.fps = clampNonNeg(fps);
    s.activeWolves = timing.activeWolves;
    s.activeBirds = timing.activeBirds;
    s.dynamicVertices = timing.dynamicVertices;
    s.visiblePages = timing.visiblePages;
    s.vsync = timing.vsyncEnabled;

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

LRESULT CALLBACK CpuProfilerWindow::windowProc(HWND hwnd, UINT message, WPARAM wParam, LPARAM lParam) {
    if (message == WM_NCCREATE) {
        auto* create = reinterpret_cast<CREATESTRUCTW*>(lParam);
        SetWindowLongPtrW(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(create->lpCreateParams));
        return TRUE;
    }
    auto* self = reinterpret_cast<CpuProfilerWindow*>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));
    if (!self) return DefWindowProcW(hwnd, message, wParam, lParam);
    if (message == WM_CLOSE) {
        ShowWindow(hwnd, SW_HIDE);
        return 0;
    }
    if (message == WM_KEYDOWN && wParam == 'C' &&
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

void CpuProfilerWindow::paint(HDC hdc) {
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

    double sumCpu = 0.0, maxCpu = 0.0, sumWall = 0.0;
    std::array<double, kSummaryCount> sumSummary{};
    std::array<double, kStageCount> sumStages{};
    std::vector<double> cpuSamples;
    std::array<std::vector<double>, kSummaryCount> summarySamples;
    std::array<std::vector<double>, kStageCount> stageSamples;
    cpuSamples.reserve(count_);
    for (auto& v : summarySamples) v.reserve(count_);
    for (auto& v : stageSamples) v.reserve(count_);

    const std::size_t oldest = (head_ + kHistorySize - count_) % kHistorySize;
    for (std::size_t i = 0; i < count_; ++i) {
        const auto& s = history_[(oldest + i) % kHistorySize];
        sumCpu += s.cpuWorkMs;
        maxCpu = std::max(maxCpu, s.cpuWorkMs);
        sumWall += s.wallFrameMs;
        cpuSamples.push_back(s.cpuWorkMs);
        for (std::size_t q = 0; q < kSummaryCount; ++q) {
            sumSummary[q] += s.summary[q];
            summarySamples[q].push_back(s.summary[q]);
        }
        for (std::size_t p = 0; p < kStageCount; ++p) {
            sumStages[p] += s.stages[p];
            stageSamples[p].push_back(s.stages[p]);
        }
    }
    const Sample latest = count_ ? history_[(head_ + kHistorySize - 1) % kHistorySize] : Sample{};
    const double avgCpu = count_ ? sumCpu / double(count_) : 0.0;
    const double avgWall = count_ ? sumWall / double(count_) : 0.0;
    const double p95Cpu = percentile95(cpuSamples);

    // Header summary
    SelectObject(mem, monoFont_);
    SetTextColor(mem, textColor);
    std::wostringstream hdr;
    hdr << std::fixed << std::setprecision(2)
        << L"CPU " << latest.cpuWorkMs << L" ms  (Avg " << avgCpu << L" | P95 " << p95Cpu << L" | Max " << maxCpu
        << L")   " << std::setprecision(0) << latest.fps << L" FPS";
    RECT hdrRect{12, 8, W - 12, 26};
    DrawTextW(mem, hdr.str().c_str(), -1, &hdrRect, DT_LEFT | DT_SINGLELINE | DT_VCENTER);

    SetTextColor(mem, mutedColor);
    std::wostringstream sub;
    sub << std::fixed << std::setprecision(2)
        << L"Wall " << latest.wallFrameMs << L" ms | Wolves " << latest.activeWolves
        << L" | Birds " << latest.activeBirds << L" | DynVerts " << latest.dynamicVertices
        << L" | Pages " << latest.visiblePages;
    RECT subRect{12, 26, W - 12, 42};
    DrawTextW(mem, sub.str().c_str(), -1, &subRect, DT_LEFT | DT_SINGLELINE | DT_VCENTER);

    // Layout: stacked history graph on top, 3-row frame budget panel in middle, 9-stage breakdown below
    const int margin = 12;
    const int summaryHeight = int(kSummaryCount) * 19 + 26;
    const int breakdownHeight = int(kStageCount) * 19 + 26;
    const int graphTop = 48;
    const int graphBottom = std::max(graphTop + 72, H - breakdownHeight - summaryHeight - margin - 14);
    const int graphLeft = margin + 42;
    const int graphRight = W - margin;

    RECT graphBox{margin, graphTop, graphRight, graphBottom};
    HBRUSH panelBrush = CreateSolidBrush(panelColor);
    HPEN borderPen = CreatePen(PS_SOLID, 1, borderColor);
    HGDIOBJ oldBrush = SelectObject(mem, panelBrush);
    HGDIOBJ oldPen = SelectObject(mem, borderPen);
    Rectangle(mem, graphBox.left, graphBox.top, graphBox.right, graphBox.bottom);

    const double ceilMs = niceCeiling(std::max(maxCpu, 4.0));
    const int plotTop = graphTop + 8;
    const int plotBottom = graphBottom - 8;
    const int plotH = std::max(1, plotBottom - plotTop);
    const int plotW = std::max(1, graphRight - 6 - graphLeft);

    auto yForMs = [&](double ms) {
        const double frac = std::clamp(ms / ceilMs, 0.0, 1.0);
        return plotBottom - int(std::lround(frac * plotH));
    };

    // Reference budget lines (120 / 60 / 30 FPS)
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
    SetTextColor(mem, mutedColor);
    {
        std::wostringstream topLbl;
        topLbl << std::fixed << std::setprecision(0) << ceilMs << L"ms";
        RECT lr{margin + 2, plotTop - 2, graphLeft - 4, plotTop + 12};
        DrawTextW(mem, topLbl.str().c_str(), -1, &lr, DT_RIGHT | DT_SINGLELINE);
    }

    // Stacked CPU stage history bars
    if (count_ > 0) {
        std::array<HBRUSH, kStageCount> stageBrushes{};
        for (std::size_t p = 0; p < kStageCount; ++p) stageBrushes[p] = CreateSolidBrush(kStages[p].color);
        for (std::size_t i = 0; i < count_; ++i) {
            const int x0 = graphLeft + int((i * std::size_t(plotW)) / kHistorySize);
            const int x1 = std::max(x0 + 1, graphLeft + int(((i + 1) * std::size_t(plotW)) / kHistorySize));
            const auto& s = history_[(oldest + i) % kHistorySize];
            double acc = 0.0;
            for (std::size_t p = 0; p < kStageCount; ++p) {
                const double next = acc + s.stages[p];
                const int y0 = yForMs(next);
                const int y1 = yForMs(acc);
                if (y1 > y0) {
                    RECT bar{x0, y0, x1, y1};
                    FillRect(mem, &bar, stageBrushes[p]);
                }
                acc = next;
            }
        }
        for (HBRUSH b : stageBrushes) DeleteObject(b);
    }

    // Middle panel: Wall Frame Budget (Active CPU vs GPU Fence Wait vs Present/VSync)
    const int sumTop = graphBottom + 8;
    const int sumBottom = sumTop + summaryHeight;
    SelectObject(mem, panelBrush);
    SelectObject(mem, borderPen);
    Rectangle(mem, margin, sumTop, W - margin, sumBottom);

    SelectObject(mem, monoFont_);
    SetTextColor(mem, mutedColor);
    RECT qHdr{margin + 26, sumTop + 4, W - margin - 8, sumTop + 20};
    DrawTextW(mem, L"Frame Budget       Avg ms   P95 ms   Share", -1, &qHdr, DT_LEFT | DT_SINGLELINE);

    const int barAreaLeft = margin + 325;
    const int barAreaRight = W - margin - 10;
    const int barAreaW = std::max(20, barAreaRight - barAreaLeft);

    for (std::size_t q = 0; q < kSummaryCount; ++q) {
        const int rowY = sumTop + 22 + int(q) * 19;
        if (rowY + 16 > sumBottom) break;
        const double avg = count_ ? sumSummary[q] / double(count_) : 0.0;
        const double p95 = percentile95(summarySamples[q]);
        const double share = avgWall > 1e-6 ? (avg / avgWall) * 100.0 : 0.0;

        RECT swatch{margin + 10, rowY + 3, margin + 20, rowY + 13};
        HBRUSH sb = CreateSolidBrush(kSummary[q].color);
        FillRect(mem, &swatch, sb);
        DeleteObject(sb);

        SetTextColor(mem, textColor);
        std::wostringstream row;
        row << std::left << std::setw(16) << kSummary[q].name
            << std::right << std::fixed << std::setprecision(2)
            << std::setw(8) << avg << std::setw(9) << p95
            << std::setprecision(1) << std::setw(6) << share << L"%";
        RECT textRect{margin + 26, rowY, barAreaLeft - 8, rowY + 16};
        DrawTextW(mem, row.str().c_str(), -1, &textRect, DT_LEFT | DT_SINGLELINE | DT_VCENTER);

        RECT track{barAreaLeft, rowY + 4, barAreaRight, rowY + 12};
        HBRUSH tb = CreateSolidBrush(RGB(34, 45, 58));
        FillRect(mem, &track, tb);
        DeleteObject(tb);

        const int fillW = int(std::lround(std::clamp(share / 100.0, 0.0, 1.0) * barAreaW));
        if (fillW > 0) {
            RECT fill{barAreaLeft, rowY + 4, barAreaLeft + fillW, rowY + 12};
            HBRUSH fb = CreateSolidBrush(kSummary[q].color);
            FillRect(mem, &fill, fb);
            DeleteObject(fb);
        }
    }

    // Lower panel: per-stage CPU breakdown bars
    const int breakTop = sumBottom + 8;
    const int breakBottom = H - margin;
    SelectObject(mem, panelBrush);
    SelectObject(mem, borderPen);
    Rectangle(mem, margin, breakTop, W - margin, breakBottom);

    SelectObject(mem, monoFont_);
    SetTextColor(mem, mutedColor);
    RECT colHdr{margin + 26, breakTop + 4, W - margin - 8, breakTop + 20};
    DrawTextW(mem, L"CPU Stage          Avg ms   P95 ms   Share", -1, &colHdr, DT_LEFT | DT_SINGLELINE);

    for (std::size_t p = 0; p < kStageCount; ++p) {
        const int rowY = breakTop + 22 + int(p) * 19;
        if (rowY + 16 > breakBottom) break;
        const double avgP = count_ ? sumStages[p] / double(count_) : 0.0;
        const double p95P = percentile95(stageSamples[p]);
        const double share = avgCpu > 1e-6 ? (100.0 * avgP / avgCpu) : 0.0;

        HBRUSH swBrush = CreateSolidBrush(kStages[p].color);
        RECT swatch{margin + 10, rowY + 3, margin + 20, rowY + 13};
        FillRect(mem, &swatch, swBrush);

        SelectObject(mem, uiFont_);
        SetTextColor(mem, textColor);
        RECT nameRect{margin + 26, rowY, margin + 148, rowY + 17};
        DrawTextW(mem, kStages[p].name, -1, &nameRect, DT_LEFT | DT_SINGLELINE | DT_VCENTER);

        SelectObject(mem, monoFont_);
        SetTextColor(mem, mutedColor);
        std::wostringstream num;
        num << std::fixed << std::setprecision(2) << std::setw(6) << avgP
            << L"   " << std::setw(6) << p95P
            << L"   " << std::setprecision(1) << std::setw(4) << share << L"%";
        RECT numRect{margin + 150, rowY, barAreaLeft - 8, rowY + 17};
        DrawTextW(mem, num.str().c_str(), -1, &numRect, DT_LEFT | DT_SINGLELINE | DT_VCENTER);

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
