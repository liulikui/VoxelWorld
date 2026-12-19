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

## 3. 第二阶段：5 项深度渲染与显存优化

| # | 优化项 | 优化手段 | 核心涉及文件 |
|---|---|---|---|
| **1** | **恢复硬件 Early-Z（Opaque / Dithered 双 PSO 拆分）** | 新增无 `clip()` 的 `ecologyOpaquePS` 与 `ecologyDrawOpaque` PSO，以及空 PS 的 `ecologyShadowOpaque`（纯深度双速光栅化）；`ecologyCullCS` 将处于纯实心区间（`life >= 0.9999` 且不在 LOD 交叉淡入/裁切淡出带）的实例路由至 Opaque 队列，按 LOD0→LOD1→LOD2→Impostor 从近到远优先绘制，再绘制少量 Dithered 过渡实例；阴影 Pass 中 `<= 125 m` 的实心树同样走无 PS 的纯深度通道。 | `src/shaders/ecology.hlsl`<br>`src/shader_compiler.cpp`<br>`src/dx12_renderer.cpp` |
| **2** | **大幅压缩 LOD0 树与灌木三角面预算** | 将 `lamina()` 叶片细分从 LOD0 `9×4`（64 三角形/叶）优化为 `4×2`（12 三角形/叶），LOD1 优化为 `3×2`（8 三角形/叶），移除 LOD0 亚像素级叶柄小管（直接贴合枝条，与 LOD1/2 一致），并适度精简树干/树根/主枝环数。保留全部叶片数量、冠层面积与 4 级风动骨骼链。 | `src/ecology_mesh.cpp` |
| **3** | **CSM 远景级联（Cascade 2 / 3）缓存与交错更新** | 对远景级联 2、3 引入渲染矩阵与观察点缓存：复用缓存深度图时在双精度下按 `planetEye - cachedEye` 精确平移投影第 4 列（零阴影漂移）；镜头基本静止时跳过远景级联重绘，镜头平滑移动时按奇偶帧交替更新 Cascade 2 与 Cascade 3（静态截图、管线检查、太阳移动、地形过渡或存在动态物理体时自动强制全量更新）。同时跳过未渲染级联的 CPU 视锥裁剪。 | `src/dx12_renderer.cpp` |
| **4** | **560 m 外远景树轻量化 Impostor 层级（Tier 3）** | 新增 `makeEcologyImpostorMesh()`：为 5 种树木生成 32–44 三角形的 3D 低多边形体积树冠 + 树干代理（较 LOD2 的 2,022 三角形减少约 **50×**），支持任意俯仰/航拍视角且法线与延迟光照无缝衔接；树 LOD 区间调整为 LOD0 `0–88 m`、LOD1 `48–460 m`、LOD2 `280–760 m`、Impostor `560–2000 m`（`760–1460 m` 走无 `clip()` Opaque Early-Z）。 | `src/ecology_mesh.hpp`<br>`src/ecology_mesh.cpp`<br>`src/shaders/ecology.hlsl`<br>`src/dx12_renderer.cpp` |
| **5** | **压缩 `ecologyVisible` 显存冗余分配与原子越界保护** | 将原本按 `ecologyCount × 4`（100% 全量×4 倍）的粗放分配，改为按物种与桶特性分配紧凑容量（草类 Shadow/Impostor 容量为 `0`，非树类 Impostor 容量为 `0`，各视锥桶按比例封顶，整体约降至 `~1.45×` 实例数，显存缩减 **~60%+**）；容量表紧随间接绘制参数存于 `ecologyArgs`，`ecologyAppend` 通过 `InterlockedAdd + InterlockedMin` 保证严格不越界，并在实例数大幅回落时自动释放过大显存。 | `src/dx12_renderer.cpp`<br>`src/shaders/ecology.hlsl` |

## 4. 优化前后对比与验证结果

| 指标 | 第一阶段（优化前） | 第二阶段（5 项优化后） | 变化 |
|---|---:|---:|---:|
| **Broadleaf LOD0 三角面** | 498,928 | **94,816** | **-81.0%（5.26×↓）** |
| **Broadleaf LOD1 / LOD2 / Impostor** | 14,784 / 2,022 / 无 | **10,944 / 2,022 / 44** | 560 m+ 远景树面数 **~46×↓** |
| **Shrub LOD0 / LOD1 / LOD2 三角面** | 151,020 / 4,080 / 504 | **28,440 / 2,928 / 504** | LOD0 **-81.2%（5.31×↓）** |
| **meadow-shrub `gpu_geometry_ms`**（4 级联全绘） | 5.56 ms | **4.48 ms**（Terrain 0.72 + Ecology 3.76） | **-19.4%** |
| **meadow-shrub `gpu_frame_ms`**（4 级联全绘） | 9.30 ms | **8.22 ms** | **-11.6%** |
| **交互帧 `gpu_frame_ms`**（`meadow-frames.csv`，含远景 CSM 缓存） | ~9.1–9.3 ms | **7.50–7.77 ms**（~130 FPS） | **-17% ~ -19%** |
| **`ecologyVisible` 缓冲区容量系数** | `4.00 × N` | **`~1.45 × N`**（带原子上限保护） | **~64% 显存节省** |

### 自动化验证
- `voxel_ecology.exe`：**通过**（含 LOD0>LOD1>LOD2 递减、木本叶面积保留比、4 级骨骼链、水密草网格、流式淡入淡出与物理碰撞验证）。
- `voxel_gpu_precision.exe --hardware`：**166/166 GPU 用例全部通过**（`max altitude error = 6.64e-09 m`，`near relative error = 0.000105 m`）。
- `voxel_material_atlas.exe`：**全部通过**。
- `VoxelWorldViewer.exe --terrain ecology --capture-meadow --no-vsync`：**通过**（`d3d12_debug_layer = 1`，`invalid_gpu_values = 0`，`.pipeline.txt` 已同步输出 `gpu_terrain_ms`、`gpu_ecology_ms`、`gpu_clouds_ms`、`gpu_deferred_ms`、`gpu_post_ms` 细分耗时）。

## 5. 第三阶段：面向 Invoker 2 密林场景 60+ FPS 深度优化

针对 Invoker 2（`Forest` 密林边缘 + 满视野草海）此前 GPU 耗时偏高（窗口高分下 ~17.5–20.6 ms、VSync 跌至 30 FPS）的瓶颈，定位到三大热点：`gpu_ecology_ms`（21.5 万远距子像素草丛 + 76% 远草面积落在 `clip()` 淡出带）、`gpu_csm_ms`（2,398 个阴影投射体以 LOD1 重复渲染进 Cascade 0 & 1）以及草/木中近距三角面过密。本阶段实施以下 4 项针对性优化：

| # | 优化项 | 优化手段 | 核心涉及文件 |
|---|---|---|---|
| **6** | **远距草丛随机稀疏化 + 等面积增宽 + 扩展 Early-Z** | 在 `ecologyCullCS` 中对 `> 110 m` 的草丛按稳定哈希平滑降密（`110→560 m` 从 100% 降至 16%），同时将保底增宽系数 `min(1.85, rsqrt(keep))` 经 `VisiblePlant.pad` 传入 `ecologyVS` 轻微加宽保留草丛，维持远景草海视觉饱满度不变；将草类 `clip()` 淡出起点从 `0.49×cutoff`（298 m）推迟至 `0.78×cutoff`（475 m），使绝大部分远草进入无 `clip()` 的 Opaque Early-Z 通道。 | `src/shaders/ecology.hlsl` |
| **7** | **CSM 阴影改用 LOD2 网格 + 分级联裁剪** | 植被 CSM 阴影统一改用 LOD2 网格（Broadleaf 1,494 面 vs 原 LOD1 10,944 面，三角面降 **7.3×**）；将阴影队列拆分为 Cascade 0（`<= 76 m` 全投射体，剔除 80%+ 视外树）与 Cascade 1（仅 `<= 190 m` 的树与巨石，剔除亚像素灌木/小石块），并保留 `<= 125 m` 无 PS 纯深度快速路径。 | `src/shaders/ecology.hlsl`<br>`src/shaders/ecology_shadow.hlsl`<br>`src/dx12_renderer.cpp`<br>`src/shaders.hpp.in`<br>`CMakeLists.txt` |
| **8** | **进一步精简草与木本三档 LOD 网格** | `lamina()` 调整为 LOD0 `3×2`（8 面/叶）、LOD1 `2×2`（4 面/叶）、LOD2 `2×1`（2 面/叶）；`blade()` 统一采用 3 边水密斜棱柱（100% 通过水密体校验），并精简草丛 LOD1/LOD2 叶片数（`7→5`、`5→3`）配合叶宽补偿 `1+0.76×tier`。 | `src/ecology_mesh.cpp` |
| **9** | **按级联细化 `ecologyVisible` 容量与着色器分拆** | 同步收紧远距草与 Cascade 0 阴影桶容量，并将 `ecologyShadowVS/PS` 拆分至独立模块 `src/shaders/ecology_shadow.hlsl` 规避 MSVC 单字符串字面量 16,380 字节上限。 | `src/dx12_renderer.cpp`<br>`src/shaders/ecology_shadow.hlsl` |

### 第三阶段实测对比（`--capture-ecology --no-vsync`，原生 DX12 + Debug Layer + 4096 CSM）

| 场景 / 指标 | 第二阶段（优化前） | 第三阶段（优化后） | 变化 |
|---|---:|---:|---:|
| **Broadleaf LOD0 / LOD1 / LOD2** | 94,816 / 10,944 / 2,022 | **69,472 / 7,104 / 1,494** | 较最初 498,928 **-86.1%（7.18×↓）** |
| **Shrub LOD0 / LOD1 / LOD2** | 28,440 / 2,928 / 504 | **20,520 / 1,776 / 376** | 较最初 151,020 **-86.4%（7.36×↓）** |
| **`forest-still` `gpu_csm_ms`** | 3.10 ms | **1.69 ms** | **-45.5%** |
| **`forest-still` `gpu_ecology_ms`** | 5.91 ms | **4.20 ms** | **-28.9%** |
| **`forest-still` `gpu_frame_ms`** | 12.61 ms | **9.65 ms** | **-23.5%** |
| **`forest-wind` `gpu_csm_ms`** | 3.11 ms | **1.70 ms** | **-45.3%** |
| **`forest-wind` `gpu_ecology_ms`** | 6.45 ms | **4.55 ms** | **-29.5%** |
| **`forest-wind` `gpu_frame_ms`** | 13.26 ms | **10.14 ms** | **-23.5%** |
| **`forest` `shadow_instances` / `far_instances`** | 2,398 / 215,320 | **850 / 156,441** | **-64.6% / -27.3%** |
| **`grassland-wind` `gpu_ecology_ms`** | 4.20 ms | **2.70 ms** | **-35.8%** |
| **`grassland-wind` `gpu_frame_ms`** | 9.59 ms | **7.28 ms** | **-24.0%** |
| **显存占用（`forest`）** | 1,020 MB | **993 MB** | **-27 MB** |

> 交互模式下配合 CSM 远景级联（Cascade 2/3）缓存与交错更新，`gpu_csm_ms` 还可再降 ~0.5–0.8 ms，全屏 1080p 下 Invoker 2 密林场景可稳定运行在 **60+ FPS** 区间。

### 第三阶段验证
- `voxel_ecology.exe`：**通过**（水密草网格、木本叶面积保留比、4 级骨骼链、碰撞与流式淡入淡出全部通过）。
- `voxel_gpu_precision.exe --hardware`：**166/166 GPU 用例通过**。
- `--capture-ecology` 画面目视核验（`forest-still.png`、`grassland-still.png`）：近景树/灌木细节、树影、草海密度与远景树 Impostor 地平线均无视觉退化。
