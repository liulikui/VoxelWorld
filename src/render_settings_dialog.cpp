#include "render_settings_dialog.hpp"

#include <commctrl.h>
#include <cwchar>
#include <vector>

namespace voxel {
namespace {

enum Page { ShadowPage, AtmospherePage, CloudPage, TaaPage, HdrPage, TerrainPage, SurfacePage, CameraPage, EcologyPage, PageCount };
enum Field {
    ShadowEnabled = 1200, Resolution, ShadowMemory, AtmosphereEnabled, ToneMapper, Status, Defaults,
    Tabs = 1210, ShadowFirst = 1220, AtmosphereFirst = 1230, HdrFirst = 1240,
    CloudEnabled = 1245, CloudQuality, CloudFirst = 1250,
    CloudTemporalEnabled = 1265, CloudPattern, CloudTemporalFirst = 1270,
    TaaEnabled = 1280, TaaSamples, TsrEnabled, TaaFirst = 1290, TsrFirst = 1300,
    TerrainSampling=1310, TerrainAtlas, TerrainAtlasResolution, TerrainFirst=1320, VsyncEnabled=1330,
    SurfaceLayers=1340,SurfaceHeight,SurfaceMacro,SurfaceLod,SurfaceDetiling,SurfaceLimit,SurfacePaint,SurfaceFirst=1350,SurfaceEnabled=1360,
    CameraGroundGuard=1370,CameraSurfaceMode,CameraFirst=1380, SkyLightEnabled=1390, TallCloudsEnabled, DebugView,
    GrassInteractionEnabled = 1400, GrassInteractionFirst = 1410
};
struct DialogState {
    RenderSettings* settings;
    RenderSettings defaults;
    std::array<std::vector<HWND>, PageCount> pages;
    int buildingPage{-1};
};
DialogState& state(HWND dialog) { return *reinterpret_cast<DialogState*>(GetWindowLongPtrW(dialog, DWLP_USER)); }

void addControl(HWND dialog, const wchar_t* type, const wchar_t* text, DWORD style,
                int id, int x, int y, int width, int height) {
    RECT rect{x, y, x + width, y + height};
    MapDialogRect(dialog, &rect);
    const auto control = CreateWindowExW(0, type, text, WS_CHILD | WS_VISIBLE | style,
        rect.left, rect.top, rect.right - rect.left, rect.bottom - rect.top,
        dialog, reinterpret_cast<HMENU>(INT_PTR(id)), GetModuleHandleW(nullptr), nullptr);
    SendMessageW(control, WM_SETFONT, reinterpret_cast<WPARAM>(GetStockObject(DEFAULT_GUI_FONT)), FALSE);
    if (state(dialog).buildingPage >= 0) state(dialog).pages[std::size_t(state(dialog).buildingPage)].push_back(control);
}
void selectPage(HWND dialog, int page) {
    if (page < 0 || page >= PageCount) return;
    for (int i = 0; i < PageCount; ++i) for (HWND control : state(dialog).pages[std::size_t(i)])
        ShowWindow(control, i == page ? SW_SHOW : SW_HIDE);
    TabCtrl_SetCurSel(GetDlgItem(dialog, Tabs), page);
}

template<std::size_t N>
void addFields(HWND dialog, const std::array<RenderParameter, N>& parameters, int first, int x, int y) {
    for (std::size_t i = 0; i < N; ++i) {
        const int row = y + int(i) * 18, id = first + int(i);
        addControl(dialog, L"STATIC", parameters[i].label, 0, -1, x, row + 2, 119, 11);
        addControl(dialog, L"EDIT", L"", WS_TABSTOP | WS_BORDER | ES_AUTOHSCROLL, id, x + 121, row, 58, 13);
        SendDlgItemMessageW(dialog, id, EM_SETLIMITTEXT, 24, 0);
    }
}
template<std::size_t N>
void writeFields(HWND dialog, const std::array<RenderParameter, N>& parameters, int first, const RenderSettings& settings) {
    for (std::size_t i = 0; i < N; ++i) {
        wchar_t text[32]{};
        std::swprintf(text, std::size(text), L"%.9g", settings.*parameters[i].value);
        SetDlgItemTextW(dialog, first + int(i), text);
    }
}
template<std::size_t N>
bool readFields(HWND dialog, const std::array<RenderParameter, N>& parameters, int first, int page, RenderSettings& settings) {
    for (std::size_t i = 0; i < N; ++i) {
        const int id = first + int(i);
        wchar_t text[32]{};
        GetDlgItemTextW(dialog, id, text, int(std::size(text)));
        const auto& field = parameters[i];
        const auto value = readRenderParameter(text, field);
        if (!value) {
            wchar_t hint[160]{};
            std::swprintf(hint, std::size(hint), L"%ls accepts values from %g to %g.", field.label, field.minimum, field.maximum);
            SetDlgItemTextW(dialog, Status, hint);
            selectPage(dialog, page);
            SetFocus(GetDlgItem(dialog, id));
            SendDlgItemMessageW(dialog, id, EM_SETSEL, 0, -1);
            return false;
        }
        settings.*field.value = *value;
    }
    return true;
}
void dependencies(HWND dialog) {
    const bool taa = IsDlgButtonChecked(dialog, TaaEnabled) == BST_CHECKED;
    const bool tsr = taa && IsDlgButtonChecked(dialog, TsrEnabled) == BST_CHECKED;
    const bool cloud = taa && IsDlgButtonChecked(dialog, CloudEnabled) == BST_CHECKED;
    const bool temporal = cloud && IsDlgButtonChecked(dialog, CloudTemporalEnabled) == BST_CHECKED;
    EnableWindow(GetDlgItem(dialog, CloudTemporalEnabled), cloud);
    EnableWindow(GetDlgItem(dialog, CloudPattern), temporal);
    for (int i = 0; i < int(cloudTemporalParameters.size()); ++i) EnableWindow(GetDlgItem(dialog, CloudTemporalFirst + i), temporal);
    EnableWindow(GetDlgItem(dialog, TaaSamples), taa);
    EnableWindow(GetDlgItem(dialog, TsrEnabled), taa);
    for (int i = 0; i < int(taaParameters.size()); ++i) EnableWindow(GetDlgItem(dialog, TaaFirst + i), taa);
    const bool grassInteract = IsDlgButtonChecked(dialog, GrassInteractionEnabled) == BST_CHECKED;
    for (int i = 0; i < int(tsrParameters.size()); ++i) EnableWindow(GetDlgItem(dialog, TsrFirst + i), tsr);
    for (int i = 0; i < int(grassInteractionParameters.size()); ++i) EnableWindow(GetDlgItem(dialog, GrassInteractionFirst + i), grassInteract);
}
void updateMemory(HWND dialog) {
    const auto row = SendDlgItemMessageW(dialog, Resolution, CB_GETCURSEL, 0, 0);
    if (row < 0 || row >= LRESULT(shadowResolutions.size())) return;
    const int edge = shadowResolutions[std::size_t(row)];
    const auto text = L"Four depth maps   ~" + std::to_wstring(edge * edge * 16 / (1024 * 1024)) + L" MiB";
    SetDlgItemTextW(dialog, ShadowMemory, text.c_str());
}
void writeSettings(HWND dialog, const RenderSettings& settings) {
    CheckDlgButton(dialog, VsyncEnabled, settings.vsyncEnabled ? BST_CHECKED : BST_UNCHECKED);
    CheckDlgButton(dialog,CameraGroundGuard,settings.freeCameraGroundGuard?BST_CHECKED:BST_UNCHECKED);
    CheckDlgButton(dialog,CameraSurfaceMode,settings.freeCameraSurfaceMode?BST_CHECKED:BST_UNCHECKED);
    writeFields(dialog,cameraParameters,CameraFirst,settings);
    CheckDlgButton(dialog, GrassInteractionEnabled, settings.grassInteractionEnabled ? BST_CHECKED : BST_UNCHECKED);
    writeFields(dialog, grassInteractionParameters, GrassInteractionFirst, settings);
    CheckDlgButton(dialog, ShadowEnabled, settings.shadowsEnabled ? BST_CHECKED : BST_UNCHECKED);
    CheckDlgButton(dialog, AtmosphereEnabled, settings.atmosphereEnabled ? BST_CHECKED : BST_UNCHECKED);
    CheckDlgButton(dialog, CloudEnabled, settings.cloudsEnabled ? BST_CHECKED : BST_UNCHECKED);
    CheckDlgButton(dialog,SkyLightEnabled,settings.skyLightEnabled?BST_CHECKED:BST_UNCHECKED);
    CheckDlgButton(dialog,TallCloudsEnabled,settings.tallCloudsEnabled?BST_CHECKED:BST_UNCHECKED);
    SendDlgItemMessageW(dialog,DebugView,CB_SETCURSEL,WPARAM(settings.renderDebug),0);
    CheckDlgButton(dialog, TaaEnabled, settings.taaEnabled ? BST_CHECKED : BST_UNCHECKED);
    CheckDlgButton(dialog, TsrEnabled, settings.tsrEnabled ? BST_CHECKED : BST_UNCHECKED);
    CheckDlgButton(dialog, CloudTemporalEnabled, settings.cloudTemporalEnabled ? BST_CHECKED : BST_UNCHECKED);
    for (std::size_t i = 0; i < cloudStepCounts.size(); ++i) if (settings.cloudSteps == cloudStepCounts[i])
        SendDlgItemMessageW(dialog, CloudQuality, CB_SETCURSEL, WPARAM(i), 0);
    for (std::size_t i = 0; i < shadowResolutions.size(); ++i) if (settings.shadowResolution == shadowResolutions[i])
        SendDlgItemMessageW(dialog, Resolution, CB_SETCURSEL, WPARAM(i), 0);
    for (std::size_t i = 0; i < taaSampleCounts.size(); ++i) if (settings.taaSamples == taaSampleCounts[i])
        SendDlgItemMessageW(dialog, TaaSamples, CB_SETCURSEL, WPARAM(i), 0);
    SendDlgItemMessageW(dialog, CloudPattern, CB_SETCURSEL, WPARAM(settings.cloudSampling), 0);
    SendDlgItemMessageW(dialog, ToneMapper, CB_SETCURSEL, WPARAM(settings.toneMapping), 0);
    SendDlgItemMessageW(dialog,TerrainSampling,CB_SETCURSEL,WPARAM(settings.terrainMaterial),0);
    SendDlgItemMessageW(dialog,TerrainAtlas,CB_SETCURSEL,WPARAM(settings.materialAtlas),0);
    SendDlgItemMessageW(dialog,TerrainAtlasResolution,CB_SETCURSEL,settings.materialAtlasResolution==1024?0:settings.materialAtlasResolution==2048?1:2,0);
    writeFields(dialog,terrainMaterialParameters,TerrainFirst,settings);
    CheckDlgButton(dialog,SurfaceLayers,settings.surfaceLayers?BST_CHECKED:BST_UNCHECKED);
    CheckDlgButton(dialog,SurfaceEnabled,settings.surfaceEnabled?BST_CHECKED:BST_UNCHECKED);
    CheckDlgButton(dialog,SurfaceHeight,settings.surfaceHeightBlend?BST_CHECKED:BST_UNCHECKED);
    CheckDlgButton(dialog,SurfaceMacro,settings.surfaceMacro?BST_CHECKED:BST_UNCHECKED);
    CheckDlgButton(dialog,SurfaceLod,settings.surfaceDistanceLod?BST_CHECKED:BST_UNCHECKED);
    SendDlgItemMessageW(dialog,SurfaceDetiling,CB_SETCURSEL,settings.surfaceDetiling,0);
    SendDlgItemMessageW(dialog,SurfaceLimit,CB_SETCURSEL,settings.surfaceLayerLimit==1?0:settings.surfaceLayerLimit==2?1:2,0);
    SendDlgItemMessageW(dialog,SurfacePaint,CB_SETCURSEL,settings.surfacePaintLayer,0);
    writeFields(dialog,surfaceParameters,SurfaceFirst,settings);
    writeFields(dialog, shadowParameters, ShadowFirst, settings);
    writeFields(dialog, atmosphereParameters, AtmosphereFirst, settings);
    writeFields(dialog, cloudParameters, CloudFirst, settings);
    writeFields(dialog, hdrParameters, HdrFirst, settings);
    writeFields(dialog, taaParameters, TaaFirst, settings);
    writeFields(dialog, tsrParameters, TsrFirst, settings);
    writeFields(dialog, cloudTemporalParameters, CloudTemporalFirst, settings);
    SetDlgItemTextW(dialog, Status, L"");
    updateMemory(dialog); dependencies(dialog);
}

INT_PTR CALLBACK renderDialog(HWND dialog, UINT message, WPARAM w, LPARAM l) {
    if (message == WM_INITDIALOG) {
        SetWindowLongPtrW(dialog, DWLP_USER, l);
        SetWindowTextW(dialog, L"Render settings");
        addControl(dialog, WC_TABCONTROLW, L"", WS_TABSTOP, Tabs, 8, 7, 428, 242);
        int index = 0;
        for (const auto* label : {L"CSM", L"Atmosphere", L"Clouds", L"TSR / TAA", L"HDR", L"Terrain", L"Surface", L"Camera", L"Ecology"}) {
            TCITEMW item{}; item.mask = TCIF_TEXT; item.pszText = const_cast<wchar_t*>(label);
            TabCtrl_InsertItem(GetDlgItem(dialog, Tabs), index++, &item);
        }
        const auto dropdown = WS_TABSTOP | WS_VSCROLL | CBS_DROPDOWNLIST;
        state(dialog).buildingPage = ShadowPage;
        addControl(dialog, L"BUTTON", L"Enable CSM shadows", WS_TABSTOP | BS_AUTOCHECKBOX, ShadowEnabled, 18, 40, 180, 12);
        addControl(dialog, L"STATIC", L"Shadow map per cascade", 0, -1, 18, 61, 119, 11);
        addControl(dialog, L"COMBOBOX", L"", dropdown, Resolution, 139, 58, 58, 65);
        for (int edge : shadowResolutions) {
            const auto label = std::to_wstring(edge) + L" x " + std::to_wstring(edge);
            SendDlgItemMessageW(dialog, Resolution, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(label.c_str()));
        }
        addFields(dialog, shadowParameters, ShadowFirst, 18, 82);
        addControl(dialog, L"STATIC", L"", 0, ShadowMemory, 18, 184, 179, 11);
        addControl(dialog, L"STATIC", L"Near cascade range reserves shadow detail close to the camera. Smaller values sharpen nearby shadows.\n\nThe near range limits the split distribution; the distance cap still controls distant coverage.\n\nHigher map resolution uses more GPU memory.", 0, -1, 220, 45, 190, 130);

        state(dialog).buildingPage = AtmospherePage;
        addControl(dialog, L"BUTTON", L"Enable atmosphere [H]", WS_TABSTOP | BS_AUTOCHECKBOX, AtmosphereEnabled, 18, 40, 180, 12);
        addFields(dialog, atmosphereParameters, AtmosphereFirst, 18, 64);
        addControl(dialog,L"BUTTON",L"Sky Light [Ctrl+Y]",WS_TABSTOP | BS_AUTOCHECKBOX,SkyLightEnabled,18,182,180,12);
        addControl(dialog, L"STATIC", L"Thickness stretches the outer boundary and density profile together.\n\nScale heights are specified for the 100 km reference thickness.", 0, -1, 220, 45, 190, 90);

        state(dialog).buildingPage = CloudPage;
        addControl(dialog, L"BUTTON", L"Enable clouds [V]", WS_TABSTOP | BS_AUTOCHECKBOX, CloudEnabled, 18, 40, 180, 12);
        addFields(dialog, cloudParameters, CloudFirst, 18, 64);
        addControl(dialog, L"STATIC", L"Raymarch quality", 0, -1, 220, 40, 190, 11);
        addControl(dialog, L"COMBOBOX", L"", dropdown, CloudQuality, 220, 55, 190, 65);
        for (const auto* label : {L"Low (32 samples)", L"Medium (64 samples)", L"High (96 samples)"})
            SendDlgItemMessageW(dialog, CloudQuality, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(label));
        addControl(dialog, L"BUTTON", L"Temporal cloud reconstruction", WS_TABSTOP | BS_AUTOCHECKBOX, CloudTemporalEnabled, 220, 82, 190, 12);
        addControl(dialog, L"STATIC", L"Pixels raymarched per frame", 0, -1, 220, 102, 190, 11);
        addControl(dialog, L"COMBOBOX", L"", dropdown, CloudPattern, 220, 116, 190, 65);
        for (const auto* label : {L"Full sampling", L"2-phase checkerboard (1/2 pixels)", L"4-phase 2x2 (1/4 pixels)"})
            SendDlgItemMessageW(dialog, CloudPattern, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(label));
        addFields(dialog, cloudTemporalParameters, CloudTemporalFirst, 220, 141);
        addControl(dialog,L"BUTTON",L"Deep convective clouds",WS_TABSTOP | BS_AUTOCHECKBOX,TallCloudsEnabled,220,193,190,12);
        addControl(dialog, L"STATIC", L"Sparse sampling requires TAA. Invalid history is raymarched immediately.", 0, -1, 220, 210, 190, 28);

        state(dialog).buildingPage = TaaPage;
        addControl(dialog, L"BUTTON", L"Enable temporal anti-aliasing", WS_TABSTOP | BS_AUTOCHECKBOX, TaaEnabled, 18, 40, 190, 12);
        addFields(dialog, taaParameters, TaaFirst, 18, 60);
        addControl(dialog, L"STATIC", L"Jitter cycle", 0, -1, 220, 38, 190, 11);
        addControl(dialog, L"COMBOBOX", L"", dropdown, TaaSamples, 220, 51, 190, 75);
        for (int samples : taaSampleCounts) {
            const auto label = std::to_wstring(samples) + L" frames";
            SendDlgItemMessageW(dialog, TaaSamples, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(label.c_str()));
        }
        addControl(dialog, L"BUTTON", L"Enable UE-style TSR (Super Resolution)", WS_TABSTOP | BS_AUTOCHECKBOX, TsrEnabled, 220, 70, 200, 12);
        addFields(dialog, tsrParameters, TsrFirst, 220, 86);
        addControl(dialog, L"STATIC", L"TSR uses 5-tap Catmull-Rom history, dilated velocity, anti-flicker, foliage stability and RCAS.\n100% = Native TSR AA (sharpest grass); 67-75% = temporal upscaling.", 0, -1, 220, 198, 200, 42);

        state(dialog).buildingPage = HdrPage;
        addFields(dialog, hdrParameters, HdrFirst, 18, 46);
        addControl(dialog, L"STATIC", L"Tone mapping", 0, -1, 18, 75, 119, 11);
        addControl(dialog, L"COMBOBOX", L"", dropdown, ToneMapper, 139, 72, 179, 63);
        for (const auto* label : {L"ACES (filmic)", L"Reinhard", L"Linear (clamp)"})
            SendDlgItemMessageW(dialog, ToneMapper, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(label));
        addControl(dialog, L"BUTTON", L"Vertical sync (VSync): limit FPS to display refresh [F3]", WS_TABSTOP | BS_AUTOCHECKBOX,
                   VsyncEnabled, 18, 107, 380, 12);
        addControl(dialog, L"STATIC", L"Turn VSync off or press F3 to measure uncapped FPS.\n\nGPU frame time includes uploads, shadows and rendering; CPU work and Present are excluded.\n\nTemporal filtering uses linear HDR. Display output remains sRGB/SDR.", 0, -1, 18, 134, 380, 85);
        addControl(dialog,L"STATIC",L"Render debug [Ctrl+G / Ctrl+O]",0,-1,18,224,144,11);
        addControl(dialog,L"COMBOBOX",L"",dropdown,DebugView,173,221,164,112);
        for (const auto* label:renderDebugNames)
            SendDlgItemMessageW(dialog,DebugView,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(label));

        state(dialog).buildingPage=TerrainPage;
        addControl(dialog,L"STATIC",L"Material sampling",0,-1,18,40,179,11);
        addControl(dialog,L"COMBOBOX",L"",dropdown,TerrainSampling,18,55,190,100);
        for(const auto* label:terrainMaterialLabels)SendDlgItemMessageW(dialog,TerrainSampling,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(label));
        addFields(dialog,terrainMaterialParameters,TerrainFirst,18,82);
        addControl(dialog,L"STATIC",L"Material atlas",0,-1,220,40,190,11);
        addControl(dialog,L"COMBOBOX",L"",dropdown,TerrainAtlas,220,55,190,100);
        for(const auto* label:materialAtlasLabels)SendDlgItemMessageW(dialog,TerrainAtlas,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(label));
        addControl(dialog,L"STATIC",L"Atlas resolution",0,-1,220,83,190,11);
        addControl(dialog,L"COMBOBOX",L"",dropdown,TerrainAtlasResolution,220,98,190,70);
        for(const auto* label:{L"1024 x 1024",L"2048 x 2048",L"4096 x 4096"})SendDlgItemMessageW(dialog,TerrainAtlasResolution,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(label));
        addControl(dialog,L"BUTTON",L"Layered surface pipeline",WS_TABSTOP|BS_AUTOCHECKBOX,SurfaceEnabled,220,128,190,12);
        addControl(dialog,L"STATIC",L"Surface tab controls layers, random tiles and detail LOD. Disable the layered pipeline for the previous detail source.\n\nStochastic AXIS sampling uses TAA; random TILES do not require TAA. Atlas shading is timed separately.",0,-1,220,148,190,85);
        state(dialog).buildingPage=SurfacePage;
        addControl(dialog,L"BUTTON",L"Multiple surface materials",WS_TABSTOP|BS_AUTOCHECKBOX,SurfaceLayers,18,40,190,12);
        addControl(dialog,L"BUTTON",L"Height-based layer blending",WS_TABSTOP|BS_AUTOCHECKBOX,SurfaceHeight,18,59,190,12);
        addControl(dialog,L"BUTTON",L"Multi-scale macro variation",WS_TABSTOP|BS_AUTOCHECKBOX,SurfaceMacro,18,78,190,12);
        addControl(dialog,L"BUTTON",L"Screen-footprint detail LOD",WS_TABSTOP|BS_AUTOCHECKBOX,SurfaceLod,18,97,190,12);
        addControl(dialog,L"STATIC",L"Texture repetition",0,-1,18,120,190,11);
        addControl(dialog,L"COMBOBOX",L"",dropdown,SurfaceDetiling,18,135,190,90);
        for(const auto* label:detilingLabels)SendDlgItemMessageW(dialog,SurfaceDetiling,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(label));
        addControl(dialog,L"STATIC",L"Maximum materials per pixel",0,-1,18,164,190,11);
        addControl(dialog,L"COMBOBOX",L"",dropdown,SurfaceLimit,18,179,190,60);
        for(const auto* label:{L"1 (fastest)",L"2 (default)",L"4 (full blending)"})SendDlgItemMessageW(dialog,SurfaceLimit,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(label));
        addControl(dialog,L"STATIC",L"Paint material [P], clear [Ctrl+P]",0,-1,18,207,190,11);
        addControl(dialog,L"COMBOBOX",L"",dropdown,SurfacePaint,18,222,190,70);
        for(const auto* label:{L"0: Fine soil / dust / ash",L"1: Gravel / scree",L"2: Exposed rock",L"3: Dark rock / basalt"})SendDlgItemMessageW(dialog,SurfacePaint,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(label));
        addFields(dialog,surfaceParameters,SurfaceFirst,220,40);
        addControl(dialog,L"STATIC",L"Classic, Mars and Volcanic have separate palettes and geological rules.\n\nRandom tiles are spatially stable without TAA. Legacy is the original reference.\n\nP paints the terrain at screen center; Ctrl+P clears paint. Paint is a 3D volume and survives mesh/LOD replacement.",0,-1,220,156,190,82);
        state(dialog).buildingPage=CameraPage;
        addControl(dialog,L"BUTTON",L"Keep free camera above terrain [F4]",WS_TABSTOP|BS_AUTOCHECKBOX,CameraGroundGuard,18,40,380,12);
        addControl(dialog,L"BUTTON",L"Planet-surface free camera controls [U]",WS_TABSTOP|BS_AUTOCHECKBOX,CameraSurfaceMode,18,59,380,12);
        addFields(dialog,cameraParameters,CameraFirst,18,82);
        addControl(dialog,L"STATIC",L"Ground guard prevents the free camera from entering solid terrain (checked against procedural surface and loaded mesh). Turn off or press F4 for underground inspection.\n\nPlanet-surface free camera aligns Up to the local planet normal so the horizon stays level, mouse yaw turns around planet up, WASD glides along the curved surface, and Q/E changes radial altitude. Press U or use Planet Free [U] on the toolbar.\n\nAlt (sphere) is altitude above the reference sphere; AGL (terrain) is clearance above local terrain.",0,-1,18,108,392,132);
        state(dialog).buildingPage = EcologyPage;
        addControl(dialog, L"BUTTON", L"Enable grass interaction (Invokers & wolves)", WS_TABSTOP | BS_AUTOCHECKBOX, GrassInteractionEnabled, 18, 40, 360, 12);
        addFields(dialog, grassInteractionParameters, GrassInteractionFirst, 18, 64);
        addControl(dialog, L"STATIC", L"Grass blades, wildflowers, and silvergrass plumes bend and part smoothly around moving Invokers and wolves.\n\nInteraction radius sets the distance centered around the active camera within which grass reacts (default 45 m). Smaller values reduce vertex shader work on distant meadows.\n\nTip: Left-click a wolf to select it, then press G to attach the third-person camera and control the wolf (WASD / Shift / Alt / E; G or Esc to detach).", 0, -1, 18, 114, 392, 120);
        state(dialog).buildingPage = -1;
        addControl(dialog, L"STATIC", L"", 0, Status, 10, 255, 422, 11);
        addControl(dialog, L"BUTTON", L"Defaults", WS_TABSTOP | BS_PUSHBUTTON, Defaults, 10, 273, 58, 15);
        addControl(dialog, L"BUTTON", L"Apply", WS_TABSTOP | BS_DEFPUSHBUTTON, IDOK, 308, 273, 58, 15);
        addControl(dialog, L"BUTTON", L"Cancel", WS_TABSTOP | BS_PUSHBUTTON, IDCANCEL, 374, 273, 58, 15);
        SendMessageW(dialog, DM_SETDEFID, IDOK, 0);
        writeSettings(dialog, *state(dialog).settings);
        selectPage(dialog, ShadowPage);
        return TRUE;
    }
    if (message == WM_NOTIFY && reinterpret_cast<NMHDR*>(l)->idFrom == Tabs && reinterpret_cast<NMHDR*>(l)->code == TCN_SELCHANGE) {
        selectPage(dialog, TabCtrl_GetCurSel(GetDlgItem(dialog, Tabs))); return TRUE;
    }
    if (message != WM_COMMAND) return FALSE;
    const auto id = LOWORD(w);
    if (id == IDCANCEL) { EndDialog(dialog, IDCANCEL); return TRUE; }
    if (id == Defaults) { writeSettings(dialog, state(dialog).defaults); return TRUE; }
    if (id == Resolution && HIWORD(w) == CBN_SELCHANGE) { updateMemory(dialog); return TRUE; }
    if ((id == TaaEnabled || id == TsrEnabled || id == CloudEnabled || id == CloudTemporalEnabled || id == GrassInteractionEnabled) && HIWORD(w) == BN_CLICKED) { dependencies(dialog); return TRUE; }
    if (id != IDOK) return FALSE;
    RenderSettings next = *state(dialog).settings;
    next.vsyncEnabled = IsDlgButtonChecked(dialog, VsyncEnabled) == BST_CHECKED;
    next.freeCameraGroundGuard=IsDlgButtonChecked(dialog,CameraGroundGuard)==BST_CHECKED;
    next.freeCameraSurfaceMode=IsDlgButtonChecked(dialog,CameraSurfaceMode)==BST_CHECKED;
    next.grassInteractionEnabled = IsDlgButtonChecked(dialog, GrassInteractionEnabled) == BST_CHECKED;
    next.surfaceLayers=IsDlgButtonChecked(dialog,SurfaceLayers)==BST_CHECKED;
    next.surfaceEnabled=IsDlgButtonChecked(dialog,SurfaceEnabled)==BST_CHECKED;
    next.surfaceHeightBlend=IsDlgButtonChecked(dialog,SurfaceHeight)==BST_CHECKED;
    next.surfaceMacro=IsDlgButtonChecked(dialog,SurfaceMacro)==BST_CHECKED;
    next.surfaceDistanceLod=IsDlgButtonChecked(dialog,SurfaceLod)==BST_CHECKED;
    next.surfaceDetiling=int(SendDlgItemMessageW(dialog,SurfaceDetiling,CB_GETCURSEL,0,0));
    const int limit=int(SendDlgItemMessageW(dialog,SurfaceLimit,CB_GETCURSEL,0,0));
    next.surfacePaintLayer=int(SendDlgItemMessageW(dialog,SurfacePaint,CB_GETCURSEL,0,0));
    if(next.surfaceDetiling<0 || next.surfaceDetiling>2 || limit<0 || limit>2 || next.surfacePaintLayer<0 || next.surfacePaintLayer>3)return TRUE;
    next.surfaceLayerLimit=1<<limit;
    next.terrainMaterial=TerrainMaterial(SendDlgItemMessageW(dialog,TerrainSampling,CB_GETCURSEL,0,0));
    next.materialAtlas=MaterialAtlas(SendDlgItemMessageW(dialog,TerrainAtlas,CB_GETCURSEL,0,0));
    const auto atlasResolution=SendDlgItemMessageW(dialog,TerrainAtlasResolution,CB_GETCURSEL,0,0);
    if(int(next.terrainMaterial)<0 || int(next.terrainMaterial)>=int(terrainMaterialLabels.size()) ||
       int(next.materialAtlas)<0 || int(next.materialAtlas)>=int(materialAtlasLabels.size()) || atlasResolution<0 || atlasResolution>2)return TRUE;
    next.materialAtlasResolution=1024<<atlasResolution;
    next.shadowsEnabled = IsDlgButtonChecked(dialog, ShadowEnabled) == BST_CHECKED;
    next.atmosphereEnabled = IsDlgButtonChecked(dialog, AtmosphereEnabled) == BST_CHECKED;
    next.skyLightEnabled=IsDlgButtonChecked(dialog,SkyLightEnabled)==BST_CHECKED;
    next.tallCloudsEnabled=IsDlgButtonChecked(dialog,TallCloudsEnabled)==BST_CHECKED;
    const auto debug=SendDlgItemMessageW(dialog,DebugView,CB_GETCURSEL,0,0);
    if (debug<0 || debug>=LRESULT(RenderDebug::Count)) return TRUE;
    next.renderDebug=RenderDebug(debug);
    next.cloudsEnabled = IsDlgButtonChecked(dialog, CloudEnabled) == BST_CHECKED;
    next.taaEnabled = IsDlgButtonChecked(dialog, TaaEnabled) == BST_CHECKED;
    next.tsrEnabled = IsDlgButtonChecked(dialog, TsrEnabled) == BST_CHECKED;
    next.cloudTemporalEnabled = IsDlgButtonChecked(dialog, CloudTemporalEnabled) == BST_CHECKED;
    const auto quality = SendDlgItemMessageW(dialog, CloudQuality, CB_GETCURSEL, 0, 0);
    const auto resolution = SendDlgItemMessageW(dialog, Resolution, CB_GETCURSEL, 0, 0);
    const auto samples = SendDlgItemMessageW(dialog, TaaSamples, CB_GETCURSEL, 0, 0);
    const auto pattern = SendDlgItemMessageW(dialog, CloudPattern, CB_GETCURSEL, 0, 0);
    const auto tone = SendDlgItemMessageW(dialog, ToneMapper, CB_GETCURSEL, 0, 0);
    if (quality < 0 || quality >= LRESULT(cloudStepCounts.size()) || resolution < 0 || resolution >= LRESULT(shadowResolutions.size()) ||
        samples < 0 || samples >= LRESULT(taaSampleCounts.size()) || pattern < 0 || pattern > 2 || tone < 0 || tone > int(ToneMapping::Linear)) return TRUE;
    next.cloudSteps = cloudStepCounts[std::size_t(quality)]; next.shadowResolution = shadowResolutions[std::size_t(resolution)];
    next.taaSamples = taaSampleCounts[std::size_t(samples)]; next.cloudSampling = int(pattern); next.toneMapping = ToneMapping(tone);
    if (!readFields(dialog,cameraParameters,CameraFirst,CameraPage,next) ||
        !readFields(dialog, grassInteractionParameters, GrassInteractionFirst, EcologyPage, next) ||
        !readFields(dialog,surfaceParameters,SurfaceFirst,SurfacePage,next) ||
        !readFields(dialog,terrainMaterialParameters,TerrainFirst,TerrainPage,next) ||
        !readFields(dialog, shadowParameters, ShadowFirst, ShadowPage, next) ||
        !readFields(dialog, atmosphereParameters, AtmosphereFirst, AtmospherePage, next) ||
        !readFields(dialog, cloudParameters, CloudFirst, CloudPage, next) ||
        !readFields(dialog, cloudTemporalParameters, CloudTemporalFirst, CloudPage, next) ||
        !readFields(dialog, taaParameters, TaaFirst, TaaPage, next) ||
        !readFields(dialog, tsrParameters, TsrFirst, TaaPage, next) || !readFields(dialog, hdrParameters, HdrFirst, HdrPage, next)) return TRUE;
    if(next.surfaceLodEnd<=next.surfaceLodStart){SetDlgItemTextW(dialog,Status,L"LOD fade end must be greater than start.");selectPage(dialog,SurfacePage);return TRUE;}
    *state(dialog).settings = next;
    EndDialog(dialog, IDOK); return TRUE;
}

} // namespace

bool editRenderSettings(HWND owner, RenderSettings& settings, const RenderSettings& defaults) {
    INITCOMMONCONTROLSEX controls{sizeof(controls), ICC_TAB_CLASSES};
    if (!InitCommonControlsEx(&controls)) throw std::runtime_error("Initialize render settings tabs failed");
    const struct alignas(DWORD) {
        DLGTEMPLATE dialog;
        WORD menu, windowClass, title;
    } definition{{WS_POPUP | WS_CAPTION | WS_SYSMENU | DS_MODALFRAME | DS_CENTER,
                   0, 0, 0, 0, 444, 300}, 0, 0, 0};
    DialogState data{&settings, defaults, {}, -1};
    const auto result = DialogBoxIndirectParamW(GetModuleHandleW(nullptr), &definition.dialog, owner,
                                                renderDialog, reinterpret_cast<LPARAM>(&data));
    if (result == -1) throw std::runtime_error("Create render settings dialog failed");
    return result == IDOK;
}

} // namespace voxel
