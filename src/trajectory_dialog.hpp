#pragma once

#include <windows.h>

#include <filesystem>
#include <string>
#include <vector>

namespace voxel {

struct TrajectoryEntry {
    std::filesystem::path path;
    std::wstring name;
    double durationSeconds{};
    std::size_t frameCount{};
    double startAltKm{};
    double endAltKm{};
};

enum class TrajectoryDialogAction {
    None,
    Play,
    StopPlayback,
    StartRecording,
    StopAndSaveRecording,
    GenerateOrbitToCtrl6,
    Delete
};

struct TrajectoryDialogResult {
    TrajectoryDialogAction action{TrajectoryDialogAction::None};
    std::filesystem::path selectedPath;
    std::wstring saveName;
};

TrajectoryDialogResult showTrajectoryDialog(HWND owner,
                                            const std::vector<TrajectoryEntry>& entries,
                                            const std::filesystem::path& directory,
                                            bool isPlaying,
                                            bool isRecording,
                                            double recordSeconds,
                                            std::size_t recordFrames,
                                            const std::wstring& defaultSaveName,
                                            bool allowOrbitToCtrl6);

}  // namespace voxel
