# 生态植被视野扩展、远距停风与图表化 GPU 耗时分析器

## 1. 本次调整与新增功能

### 1.1 树与草显示范围翻倍、树 LOD0→LOD1 距离拉远
- **流式加载半径**（`src/ecology.hpp`、`src/ecology.cpp`）：
  - `ecologyFocusRanges` 从 `{1075, 590, 345, 560, 76}` m 调整为 **`{2100, 740, 660, 560, 148}` m**（树、草、低矮地被均约翻倍）；
  - 树瓦片上限从 `2800` 提至 `3200`，后台流式生成线程池从 `4` 提至 `8`。
- **着色器 LOD 切换与裁剪距离**（`src/shaders/ecology.hlsl`）：

| 植被类别 | 原 LOD0→LOD1 | 新 LOD0→LOD1 | 原 LOD1→LOD2 | 新 LOD1→LOD2 | 原裁剪距离 | 新裁剪距离 |
|---|---:|---:|---:|---:|---:|---:|
| **树**（Broadleaf/Birch/Pine/Maple/Willow） | 10–24 m | **48–88 m** | 187–345 m | **320–560 m** | 1000 m | **2000 m（2×）** |
| **草 / 牧草 / 丛草 / 三叶草** | 12–20 m | **16–26 m** | 43–69 m | **72–118 m** | 305 m | **610 m（2×）** |
| **狗尾草（Foxtail）** | 11–19 m | **16–26 m** | 48–77 m | **78–128 m** | 294 m | **590 m（2×）** |
| **芒草 / 菖蒲 / 花卉** | 14–22 m | **18–28 m** | 43–70 m | **72–118 m** | 265 m | **530 m（2×）** |
| **地被（Carpet）** | 8–13 m | **12–20 m** | 22–34 m | **40–64 m** | 67 m | **134 m（2×）** |
| **灌木 / 蕨类** | 5–13 m | **10–20 m** | 125–233 m | **150–270 m** | 533 m | **680 m** |

### 1.2 植被风动动画按距离平滑停止
- 在 `src/shaders/ecology.hlsl` 的 `ecologyCullCS` 中对风场幅值做距离平滑衰减：
  - **草/草本**：`38–95 m` 之间平滑衰减至 `0`，95 m 外完全静止；
  - **树/灌木**：`90–220 m` 之间平滑衰减至 `0`，220 m 外完全静止；
  - 当前帧与上一帧风速同步衰减，保持 TAA 运动向量连续准确，消除远景子像素频闪。
- 当风速衰减为 `0` 时，`ecologyCullCS` 跳过风场计算，`ecologyVS` 与 `ecologyShadowVS` 直接跳过骨骼查询与顶点旋转，同时平滑维持草叶远距亮度。

### 1.3 图表化 GPU 耗时分析器（快捷键 `Ctrl+Shift+G`）
- **9 段细分 GPU 时间戳**（`src/dx12_renderer.hpp`、`src/dx12_renderer.cpp`）：
  - `Upload / Cull`、`Shadows (CSM)`、`Terrain G-Buf`、`Ecology G-Buf`、`Material Atlas`、`Material Shade`、`Clouds`、`Deferred / Sky`、`TAA / ToneMap`，9 项之和严格等于 `totalMs`。
- **实时图表悬浮窗**（`src/gpu_profiler_window.hpp`、`src/gpu_profiler_window.cpp`、`src/viewer.cpp`）：
  - 在查看器中按 **`Ctrl+Shift+G`** 切换显示/隐藏（`Ctrl+G` 保留原渲染调试视图切换，底栏 `Controls` 页已补充说明）；
  - 上半区：近 240 帧实时分色堆叠柱状图 + 120 / 60 / 30 FPS 预算参考线 + Avg / P95 / Max 与 Present / Fence Wait 统计；
  - 下半区：9 个 GPU Pass 各自的 Avg ms、P95 ms、帧耗时占比及横向比例条。

## 2. 基准实测（第一阶段）

- `voxel_ecology.exe`：全部通过（Broadleaf LOD0/1/2 = 498,928 / 14,784 / 2,022 三角形；Shrub LOD0/1/2 = 151,020 / 4,080 / 504 三角形）。
- `--capture-meadow --no-vsync`（原生 DX12 + Debug Layer，4096×4096 CSM）：
  - 整帧 GPU 耗时 **9.1–9.3 ms**（`gpu_geometry_ms` 4.3–5.5 ms，`gpu_csm_ms` 2.3–2.9 ms，`gpu_lighting_ms` 1.1–1.9 ms），`invalid_gpu_values = 0`。
