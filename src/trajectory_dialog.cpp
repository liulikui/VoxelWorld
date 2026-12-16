#include "trajectory_dialog.hpp"

#include <cwchar>
#include <sstream>
#include <stdexcept>

namespace voxel {
namespace {

enum Field {
    DirLabel = 1400,
    ListBox,
    InfoText,
    PlayBtn,
    StopPlayBtn,
    DeleteBtn,
    NameLabel,
    NameEdit,
    RecordBtn,
    OrbitCtrl6Btn,
    StatusText,
    CloseBtn
};

struct DialogState {
    const std::vector<TrajectoryEntry>* entries{};
    std::filesystem::path directory;
    bool isPlaying{};
    bool isRecording{};
    double recordSeconds{};
    std::size_t recordFrames{};
    std::wstring defaultSaveName;
    bool allowOrbitToCtrl6{};
    TrajectoryDialogResult result{};
};

DialogState& state(HWND dialog) {
    return *reinterpret_cast<DialogState*>(GetWindowLongPtrW(dialog, DWLP_USER));
}

void addControl(HWND dialog, const wchar_t* type, const wchar_t* text, DWORD style,
                int id, int x, int y, int width, int height) {
    RECT rect{x, y, x + width, y + height};
    MapDialogRect(dialog, &rect);
    const auto control = CreateWindowExW(
        0, type, text, WS_CHILD | WS_VISIBLE | style,
        rect.left, rect.top, rect.right - rect.left, rect.bottom - rect.top,
        dialog, reinterpret_cast<HMENU>(INT_PTR(id)), GetModuleHandleW(nullptr), nullptr);
    SendMessageW(control, WM_SETFONT, reinterpret_cast<WPARAM>(GetStockObject(DEFAULT_GUI_FONT)), FALSE);
}

std::wstring formatEntryRow(const TrajectoryEntry& e) {
    wchar_t buf[256]{};
    std::swprintf(buf, std::size(buf), L"%-32ls  |  %5.1f s  |  %5zu frames  |  Alt %.1f km -> %.2f km",
                  e.name.c_str(), e.durationSeconds, e.frameCount, e.startAltKm, e.endAltKm);
    return buf;
}

void refreshSelection(HWND dialog) {
    auto& st = state(dialog);
    const LRESULT sel = SendDlgItemMessageW(dialog, ListBox, LB_GETCURSEL, 0, 0);
    const bool valid = sel >= 0 && std::size_t(sel) < st.entries->size();
    EnableWindow(GetDlgItem(dialog, PlayBtn), valid ? TRUE : FALSE);
    EnableWindow(GetDlgItem(dialog, DeleteBtn), valid ? TRUE : FALSE);
    if (!valid) {
        SetDlgItemTextW(dialog, InfoText,
                        st.entries->empty()
                            ? L"No saved trajectories found yet. Click 'Start Recording [Ctrl+R]' or 'Generate Orbit -> Ctrl+6 (60s)'."
                            : L"Select a trajectory from the list to inspect or play.");
        return;
    }
    const auto& e = (*st.entries)[std::size_t(sel)];
    wchar_t info[512]{};
    std::swprintf(info, std::size(info),
                  L"File: %ls\r\nDuration: %.2f s (%zu keyframes) | Altitude: %.2f km -> %.3f km\r\nPath: %ls",
                  e.name.c_str(), e.durationSeconds, e.frameCount, e.startAltKm, e.endAltKm, e.path.c_str());
    SetDlgItemTextW(dialog, InfoText, info);
}

std::wstring readSaveName(HWND dialog) {
    wchar_t buf[128]{};
    GetDlgItemTextW(dialog, NameEdit, buf, int(std::size(buf)));
    return buf;
}

INT_PTR CALLBACK trajectoryDialogProc(HWND dialog, UINT message, WPARAM w, LPARAM l) {
    if (message == WM_INITDIALOG) {
        SetWindowLongPtrW(dialog, DWLP_USER, l);
        auto& st = state(dialog);
        SetWindowTextW(dialog, L"Camera trajectories");

        const std::wstring dirText = L"Saved trajectories folder: " + st.directory.wstring();
        addControl(dialog, L"STATIC", dirText.c_str(), SS_PATHELLIPSIS, DirLabel, 10, 8, 420, 11);

        addControl(dialog, L"LISTBOX", L"",
                   WS_TABSTOP | WS_BORDER | WS_VSCROLL | LBS_NOTIFY | LBS_NOINTEGRALHEIGHT,
                   ListBox, 10, 22, 420, 116);
        // Use a crisp monospace font in the list box so columns align neatly.
        SendDlgItemMessageW(dialog, ListBox, WM_SETFONT, reinterpret_cast<WPARAM>(GetStockObject(ANSI_FIXED_FONT)), FALSE);
        for (const auto& entry : *st.entries) {
            const std::wstring row = formatEntryRow(entry);
            SendDlgItemMessageW(dialog, ListBox, LB_ADDSTRING, 0, reinterpret_cast<LPARAM>(row.c_str()));
        }
        if (!st.entries->empty()) SendDlgItemMessageW(dialog, ListBox, LB_SETCURSEL, 0, 0);

        addControl(dialog, L"STATIC", L"", 0, InfoText, 10, 144, 420, 32);

        addControl(dialog, L"BUTTON", L"Play Selected", WS_TABSTOP | BS_DEFPUSHBUTTON, PlayBtn, 10, 182, 86, 16);
        addControl(dialog, L"BUTTON", L"Stop Playback", WS_TABSTOP | BS_PUSHBUTTON, StopPlayBtn, 102, 182, 82, 16);
        addControl(dialog, L"BUTTON", L"Generate Orbit -> Ctrl+6 (60s)", WS_TABSTOP | BS_PUSHBUTTON, OrbitCtrl6Btn, 190, 182, 148, 16);
        addControl(dialog, L"BUTTON", L"Delete", WS_TABSTOP | BS_PUSHBUTTON, DeleteBtn, 344, 182, 86, 16);

        EnableWindow(GetDlgItem(dialog, StopPlayBtn), st.isPlaying ? TRUE : FALSE);
        EnableWindow(GetDlgItem(dialog, OrbitCtrl6Btn), st.allowOrbitToCtrl6 ? TRUE : FALSE);

        addControl(dialog, L"STATIC", L"Record save name:", 0, NameLabel, 10, 210, 74, 11);
        addControl(dialog, L"EDIT", st.defaultSaveName.c_str(), WS_TABSTOP | WS_BORDER | ES_AUTOHSCROLL,
                   NameEdit, 86, 208, 174, 14);
        SendDlgItemMessageW(dialog, NameEdit, EM_SETLIMITTEXT, 64, 0);

        const wchar_t* recLabel = st.isRecording ? L"Stop & Save Recording [Ctrl+R]" : L"Start Recording [Ctrl+R]";
        addControl(dialog, L"BUTTON", recLabel, WS_TABSTOP | BS_PUSHBUTTON, RecordBtn, 268, 207, 162, 16);

        wchar_t statusBuf[256]{};
        if (st.isRecording) {
            std::swprintf(statusBuf, std::size(statusBuf),
                          L"Recording active: %.1f s (%zu frames). Click 'Stop & Save' or press Ctrl+R to save.",
                          st.recordSeconds, st.recordFrames);
        } else if (st.isPlaying) {
            std::swprintf(statusBuf, std::size(statusBuf),
                          L"Trajectory playback is running. Press Space to pause/resume or Esc to stop.");
        } else {
            std::swprintf(statusBuf, std::size(statusBuf),
                          L"Shortcuts: Ctrl+T open manager | Ctrl+R record/save | Ctrl+0 Orbit->Ctrl+6 (60s) | Space pause | Esc stop");
        }
        addControl(dialog, L"STATIC", statusBuf, 0, StatusText, 10, 232, 342, 20);
        addControl(dialog, L"BUTTON", L"Close", WS_TABSTOP | BS_PUSHBUTTON, CloseBtn, 362, 234, 68, 16);

        refreshSelection(dialog);
        return TRUE;
    }
    if (message != WM_COMMAND) return FALSE;
    auto& st = state(dialog);
    const int id = LOWORD(w);
    const int code = HIWORD(w);
    if (id == ListBox) {
        if (code == LBN_SELCHANGE) { refreshSelection(dialog); return TRUE; }
        if (code == LBN_DBLCLK) {
            const LRESULT sel = SendDlgItemMessageW(dialog, ListBox, LB_GETCURSEL, 0, 0);
            if (sel >= 0 && std::size_t(sel) < st.entries->size()) {
                st.result = {TrajectoryDialogAction::Play, (*st.entries)[std::size_t(sel)].path, {}};
                EndDialog(dialog, IDOK);
            }
            return TRUE;
        }
        return FALSE;
    }
    if (id == CloseBtn || id == IDCANCEL) {
        st.result = {};
        EndDialog(dialog, IDCANCEL);
        return TRUE;
    }
    if (id == PlayBtn || id == IDOK) {
        const LRESULT sel = SendDlgItemMessageW(dialog, ListBox, LB_GETCURSEL, 0, 0);
        if (sel >= 0 && std::size_t(sel) < st.entries->size()) {
            st.result = {TrajectoryDialogAction::Play, (*st.entries)[std::size_t(sel)].path, {}};
            EndDialog(dialog, IDOK);
        }
        return TRUE;
    }
    if (id == StopPlayBtn) {
        st.result = {TrajectoryDialogAction::StopPlayback, {}, {}};
        EndDialog(dialog, IDOK);
        return TRUE;
    }
    if (id == OrbitCtrl6Btn) {
        st.result = {TrajectoryDialogAction::GenerateOrbitToCtrl6, {}, {}};
        EndDialog(dialog, IDOK);
        return TRUE;
    }
    if (id == RecordBtn) {
        st.result = {st.isRecording ? TrajectoryDialogAction::StopAndSaveRecording : TrajectoryDialogAction::StartRecording,
                     {}, readSaveName(dialog)};
        EndDialog(dialog, IDOK);
        return TRUE;
    }
    if (id == DeleteBtn) {
        const LRESULT sel = SendDlgItemMessageW(dialog, ListBox, LB_GETCURSEL, 0, 0);
        if (sel >= 0 && std::size_t(sel) < st.entries->size()) {
            const auto& target = (*st.entries)[std::size_t(sel)];
            const std::wstring prompt = L"Delete saved trajectory '" + target.name + L"'?";
            if (MessageBoxW(dialog, prompt.c_str(), L"Delete trajectory", MB_YESNO | MB_ICONWARNING) == IDYES) {
                st.result = {TrajectoryDialogAction::Delete, target.path, {}};
                EndDialog(dialog, IDOK);
            }
        }
        return TRUE;
    }
    return FALSE;
}

}  // namespace

TrajectoryDialogResult showTrajectoryDialog(HWND owner,
                                            const std::vector<TrajectoryEntry>& entries,
                                            const std::filesystem::path& directory,
                                            bool isPlaying,
                                            bool isRecording,
                                            double recordSeconds,
                                            std::size_t recordFrames,
                                            const std::wstring& defaultSaveName,
                                            bool allowOrbitToCtrl6) {
    const struct alignas(DWORD) {
        DLGTEMPLATE dialog;
        WORD menu, windowClass, title;
    } definition{{WS_POPUP | WS_CAPTION | WS_SYSMENU | DS_MODALFRAME | DS_CENTER,
                  0, 0, 0, 0, 440, 260}, 0, 0, 0};
    DialogState data{&entries, directory, isPlaying, isRecording, recordSeconds, recordFrames,
                     defaultSaveName, allowOrbitToCtrl6, {}};
    const auto rc = DialogBoxIndirectParamW(GetModuleHandleW(nullptr), &definition.dialog, owner,
                                            trajectoryDialogProc, reinterpret_cast<LPARAM>(&data));
    if (rc == -1) throw std::runtime_error("Create camera trajectories dialog failed");
    return data.result;
}

}  // namespace voxel
