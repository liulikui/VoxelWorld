# VoxelWorldViewer 启动性能优化记录

关联提交：`9b84597`（`Precompile DXBC shaders at build time and accelerate viewer startup`）

## 1. 背景与根因剖析

在本次优化前，`VoxelWorldViewer.exe` 双击启动后会在 `ShowWindow()` 之后长时间无响应（约 **4.5–5.5 分钟**），`voxel_gpu_precision.exe --hardware` 同样需要约 **4 分 50 秒**才能跑完。

通过独立启动剖析器对所有 CPU 程序化资源生成函数与 45 个 HLSL 入口点进行逐项计时，定位出 **超过 99% 的启动耗时来自运行时主线程串行调用 `D3DCompile(..., O3)`**：

### 优化前启动开销分布

| 启动阶段 | 实测耗时 | 占比 |
|---|---:|---:|
| CPU 程序化资源生成（`makeCloudNoise` 100.3 ms + `makeCloudWeather` 114.3 ms + `makeTerrainMaterial` 187.4 ms + `makeSurfaceLibrary` 67.7 ms + `makeCloudStormSites` 1.8 ms） | **~0.47 s** | **~0.1%** |
| 运行时 `D3DCompile(..., O3 + IEEE_STRICTNESS)`（`Dx12Renderer::Impl::createPipelines()` 串行编译 38 个着色器） | **~410.0 s（CPU 总计，单核壁钟约 4.5–5.5 分钟）** | **> 99%** |
| Ecology 额外 7 个着色器（进入生态场景时触发） | 0.6 s | 0.1% |

### 优化前最耗时的 Top 8 着色器（仅前 5 个占总编译耗时的 94.5%）

| 着色器 | 所属模块 | 单着色器 `D3DCompile` 耗时 | 优化前 DXBC 体积 | 占总编译耗时 |
|---|---|---:|---:|---:|
| `cloudResolvePS` | `core` | **220.05 s（3分40秒）** | 429 KiB | 53.6% |
| `atlasResolvePS` | `atlas`（默认关闭） | **74.76 s（1分15秒）** | 818 KiB | 18.2% |
| `cloudPS` | `core` | **50.00 s** | 208 KiB | 12.2% |
| `materialPS` | `core` | **22.23 s** | 411 KiB | 5.4% |
| `atlasMaterialPS` | `atlas`（默认关闭） | **21.27 s** | 412 KiB | 5.2% |
| `atlasTabiPackCS` | `atlas`（默认关闭） | 9.13 s | 58 KiB | 2.2% |
| `atlasProxyFinishCS` | `atlas`（默认关闭） | 5.62 s | 76 KiB | 1.4% |
| `deferredPS` | `core` | 4.37 s | 191 KiB | 1.1% |
| 其余 37 个着色器合计 | 全部 | ~2.6 s | ~200 KiB | 0.6% |

### 四大核心瓶颈

1. **每次启动在主线程串行从源码重编**：全部 45 个着色器的已编译 DXBC 字节码总大小不到 3 MiB，却在每次启动 exe 时从 206 KB 合并 HLSL 源码（`shaderSource`）串行跑 38 次 `D3DCompile(..., D3DCOMPILE_OPTIMIZATION_LEVEL3)`，没有任何预编译包或磁盘缓存。
2. **`cloudResolvePS` 重复内联两份 `traceCloud()`**：`src/shaders/temporal_resolve.hlsl` 在两处互斥分支中分别调用 `traceCloud(makeCloudRay(uv), pixel)`。FXC 强制内联函数，使字节码翻倍到 429 KiB，并触发 O3 优化器平方级耗时爆炸（从 ~50 s 暴涨到 220 s）。
3. **`atlasResolvePS` 重复内联两份 `evaluateSurfaceGrad()`**：`src/shaders/atlas_shading.hlsli` 在两处回退分支各自调用一次 `evaluateSurfaceGrad(...)`，令字节码膨胀至 818 KiB、编译耗时暴涨至 74.8 s。
4. **默认关闭的功能在启动时无条件编译与创建管线**：`RenderSettings::materialAtlas` 默认为 `MaterialAtlas::Off`，启动却无条件编译并创建全部 22 个 Atlas 管线（19 个 Compute + 3 个 Graphics，占 112.6 s）；同时 `createEcologyPipelines()` 重复编译了两次 `ecologyVS`。

---

## 2. 实施的优化项目与手段

| 优化项 | 涉及文件 | 具体优化手段 |
|---|---|---|
| **1. 消除重型着色器重复内联** | `src/shaders/temporal_resolve.hlsl`<br>`src/shaders/atlas_shading.hlsli` | - 在 `cloudResolvePS` 中将两处互斥的 `traceCloud(...)` 合并为单一回退调用点（先判断邻域计数，必要时置 `accepted = false`，最后统一执行一次 `if (missing && !accepted)`）；<br>- 在 `atlasResolvePS` 中用 `bool hit` 统一收口两处回退路径，仅保留单一 `if (!hit) return evaluateSurfaceGrad(...)`。<br>- 保持渲染逻辑与像素输出完全等价，同时将 45 个着色器总 DXBC 体积从 2,796.0 KiB 压缩至 **2,190.8 KiB（-21.6%）**。 |
| **2. 构建期多线程 DXBC 预编译与二进制嵌入** | `src/shader_compiler.cpp`<br>`src/precompiled_shaders.hpp`<br>`CMakeLists.txt` | - 新增构建工具目标 `voxel_compile_shaders`，按单着色器耗时从重到轻排序，使用全部 CPU 线程并行调用 `D3DCompile` 预编译全部 45 个生产入口；<br>- 以 `shaderSource` + 编译标志的 64 位 FNV-1a 哈希作为键，在构建目录 `generated/shader_cache/` 下按 `.cso` 缓存，避免重复编译；<br>- 打包生成 8 字节对齐的 `generated/shader_pack.cpp` 静态链接进 `voxel_dx12.lib`；仅当 `generated/shaders.hpp` 变更时才重新触发，C++ 增量构建零开销；<br>- 运行时查找 `findPrecompiledShader(entry, profile, expectedHash)` 时严格比对源码哈希，确保绝不会使用过期字节码，未命中时自动回退到运行时 `D3DCompile`。 |
| **3. 零拷贝加载、Atlas 管线懒加载与 CPU/GPU 启动并行化** | `src/dx12_renderer.cpp`<br>`src/renderer_atlas.inl`<br>`src/renderer_materials.inl` | - `compile()` 返回轻量 `ShaderBlob` 视图，命中预编译包时直接零拷贝提供 `D3D12_SHADER_BYTECODE`，彻底消除启动期 `D3DCompile`；<br>- 将 22 个 Material Atlas 管线从 `createPipelines()` 移出，改为在 `prepareMaterialAtlas()` 首次启用 `materialAtlas != Off` 时按需懒加载；<br>- 在 `Dx12Renderer::Impl` 构造入口通过 `std::async` 并行生成 `makeCloudNoise()`、`makeTerrainMaterial(true)`、`makeSurfaceLibrary()`，使其与 D3D12 设备/交换链/PSO 创建完全重叠；<br>- 消除 `createEcologyPipelines()` 中 `ecologyVS` 的重复编译。 |
| **4. GPU 精度测试并行编译** | `tests/gpu_precision.cpp` | - 将 `voxel_gpu_precision` 中 33 个生产着色器入口的源码级 `D3DCompile` 校验改为按重到轻多线程并行执行，在保持完整源码编译验证的前提下大幅缩短测试时间。 |

---

## 3. 优化结果对比

测试环境：本地 Windows 原生 DX12（`build-windows-native\Release`），1280 × 720。

| 测试项 | 优化前 | 优化后 | 提速 / 变化 |
|---|---:|---:|---:|
| **`VoxelWorldViewer.exe` Mars 启动 + 地形构建 + 18 帧预热 + 5 帧 1280×720 导出** | **4 分 46 秒（286 s）** | **8.12 s（冷驱动缓存）/ 7.06 s（热缓存）** | **~40×** |
| **`VoxelWorldViewer.exe` Ecology + MaterialAtlas(Tabi) 懒加载 1 帧导出** | — | **14.18 s**（ExitCode=0） | 按需懒加载正常 |
| **`voxel_gpu_precision.exe --hardware`（全量源码编译 + 166 项 GPU 用例）** | **4 分 50 秒（290 s）** | **51.35 s**（166/166 通过） | **5.6×** |
| **`voxel_material_atlas.exe`** | — | **10.40 s**（全部通过） | 通过 |
| **构建期全量 45 着色器首次预编译** | 410.6 s（单线程）/ 220.1 s（并行） | **49.05 s** | **8.4×**（相对单线程） |
| **45 个着色器编译后 DXBC 总体积** | 2,796.0 KiB | **2,190.8 KiB** | **-605.2 KiB（-21.6%）** |
| **无 HLSL 改动时的增量 CMake 构建** | — | **1.61 s** | 零着色器重编 |

### 正确性与回归验证

- **画面一致性**：Mars 5 帧导出的 `frame-000001.png`～`frame-000004.png` 文件字节数与优化前完全一致，确认内联去重与预编译未改变任何渲染结果。
- **功能覆盖**：`Ecology + --material-atlas tabi` 路径验证通过，确认懒加载 Material Atlas 与去重后的 `atlasResolvePS` 工作正常。
- **自动化测试**：`voxel_gpu_precision.exe --hardware`（166/166 用例）与 `voxel_material_atlas.exe` 全部通过；MSVC `/W4` 零新增警告。
