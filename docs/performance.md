# VoxelWorld 离线性能分析

## 在出现掉帧的机器上录制

用 Release 版 `VoxelWorldViewer.exe` 打开 Ecology，选中 Invoker 1。保持出问题时的分辨率、窗口模式、阴影和植被设置，等场景加载稳定。按 **Ctrl+Shift+P** 或点击 **Perf capture**，选择一个 `.vperf` 文件。重现卡顿后再次按快捷键，或正常退出。标题栏显示 REC 时正在写入。已经开启的 CPU、GPU 窗口也会占用主线程，建议在测量时关掉它们。

也可以在程序所在目录启动固定帧数的采集。下面的命令创建一个 Invoker，让相机跟随它。第 600 帧完成后自动退出。命令行会覆盖同名文件。

```powershell
.\VoxelWorldViewer.exe --terrain ecology --invokers 1 --perf-invoker 1 --perf-capture .\ecology.vperf --perf-frames 600
```

`--perf-invoker` 从 1 开始计数。若原场景有更多 Invoker，请保留原来的数量。省略 `--perf-frames` 可以手动停止。命令行采集包含启动阶段的数据，初始几帧的着色器、植被和资源准备可能影响峰值。普通采集使用 D3D12，支持没有 NVIDIA 工具的机器。

## NVIDIA 硬件阶段

在**采集机**安装支持该 GPU 的 NVIDIA Nsight Graphics，确保 GPU Trace 可访问性能计数器。解压完整 Release 包，保留同目录的 `VoxelWorldViewer.exe` 和资源文件。

1. 打开 `VoxelPerfViewer.exe`，点击顶部 **NVIDIA capture** 或按 **Ctrl+N**。如果没有自动找到 Nsight Graphics，请在弹出的窗口选择其安装目录下的 `ngfx.exe`。
2. 选择保存位置，默认文件名为 `Ecology5060.vperf`。已有同名文件时请换一个名字。查看器会启动新的 Ecology 窗口并跟随 Invoker 1，预热 180 帧后采集最多 12 帧硬件数据。顶部显示进度，点击 **Cancel capture** 可停止本次采集并关闭它启动的游戏。
3. 采集完成后查看器自动合并数据并打开 **Hardware %** 页，定位到首个带硬件数据的帧。此流程无需 PowerShell。原始记录、Nsight 报告和 `ngfx.log` 保存在 `%TEMP%\vperf-*`，出错时查看器会显示诊断目录。

如需自定义预热帧数或采集长度，仍可在 Release 目录运行脚本，输出路径须为新文件。

```powershell
.\capture-nvidia.ps1 -OutFile .\ecology-gpu.vperf -StartFrame 180 -Frames 12
```

脚本会启动一个新的 Ecology 进程，默认跟随 Invoker 1。它让 GPU 时钟保持原设置，从指定的预热帧数之后抓取最多 12 帧，最长 5 秒。Nsight 导出后会结束它启动的进程。脚本把含帧号、阶段号的 PIX 事件与对应的硬件数据配对，保存所有已校验的完整帧。临时原始文件、Nsight 报告和表格保留在脚本输出的诊断目录中。

- 在源码目录可调用 `.\scripts\capture-nvidia.ps1 -BinDir .\build-windows-native\Release -OutFile .\ecology-gpu.vperf`。可用 `-Ngfx` 指定 `ngfx.exe` 路径，或用 `-ViewerArgs '--terrain ecology --invokers 2 --perf-invoker 1'` 替换场景参数。
- 采集机需要支持 `ngfx --auto-export` 和对应的指标集。不同架构、驱动和 Nsight 版本可能提供不同计数器。导出失败时脚本会报错。基础采集仍可用。增强采集额外占用显存和 CPU，建议先录一份普通采集作对照。
- **Hardware %** 页展示所选事件时间范围内的吞吐量占持续峰值的百分比。SM 是流多处理器，Raster 是光栅器，Color 和 Depth 是颜色、深度输出单元，L1/TEX 是一级缓存与纹理单元，L2 和 DRAM 分别是二级缓存和显存，VAF 和 PES 是几何前端指标。绿色标出该行最高值。它们不能相加，SM 吞吐率也不能解释成线程占用率。相邻或重叠的工作会影响短区间的硬件采样。
- 页签右边给出实际覆盖的帧号范围。未采到的帧、跳过的级联或设备缺失的指标显示 `--`。工具读取 `GPUTRACE_REGIMES.xls` 的制表符文本，匹配 `*__throughput.avg.pct_of_peak_sustained_elapsed`，不根据耗时猜测百分比。

## 在另一台机器上分析

只需把 **VoxelPerfViewer.exe** 和一个 **.vperf** 文件复制到 Windows x64 机器。查看器静态链接运行库，无需游戏资源、Nsight 或原型号显卡。拖入文件、按 Ctrl+O 或用命令行打开。

```powershell
.\VoxelPerfViewer.exe .\ecology-gpu.vperf
.\VoxelPerfViewer.exe --csv .\ecology-gpu.vperf .\ecology-gpu.csv
```

拖动顶部图表选择帧，左右键逐帧移动，Home、End 跳到首尾。蓝色是主线程帧耗时，绿色是校准后的 GPU 跨度。图高按 P95 的 1.25 倍限制，粉色标记超出范围的尖峰。时间轴可以用滚轮在指针处放大，双击复位，悬停看起止时间。灰色条表示相邻帧的 GPU 工作。数字键 1 到 4 切换页面，表格过长时用滚轮或上下键滚动。Ctrl+E 导出逐帧 CSV。

| 页面 | 如何读数 |
| --- | --- |
| Pipeline | 每行给出当前帧、平均、P95 和最大耗时，单位为毫秒。点击一行跳到最慢帧。子阶段已包含在父阶段里。跳过的子阶段不参与该行分位数计算。 |
| CPU & memory | 主线程阶段按实际开始、结束时间记录。Objects 包含狼和鸟，DX12 record 包含对象上传。进程 CPU 用约 250 ms 窗口计算，占全部逻辑处理器时间的百分比。约每 250 ms 更新工作集、私有提交、系统内存、DXGI 预算、线程、句柄、GDI 和 USER 对象，以及累计缺页和进程 I/O。 |
| Queue events | 查看 Copy、Compute、Direct 的实际提交、Signal、Wait 及对应 fence 值。白线连接生产者与消费者。CPU 阻塞单独记录，可能等待上一帧。队列编号依次为 0、1、2。 |
| Hardware % | 对比同一帧各阶段的硬件吞吐率，优先排查既耗时长又持续接近峰值的阶段。 |
| CSM details | 按 **5** 查看每个级联的深度清除、地形和常驻模型、刚体、蒙皮物体与植被的 GPU 时间，以及阴影数组进入和离开深度写入的耗时。 |

### 分析 Ecology

先看 Shadows (CSM) 和 Ecology G-Buffer 的 P95，再分别检查各级联、前两级的植被阴影、Ecology opaque 和 Ecology dither。G-Buffer 父阶段还包括资源转换及可选的过度绘制调试，流水线计数只聚合两次植被绘制。CSM 子阶段在清深度后开始。

- IA prim、VS、Raster in/out、PS、CS 分别记录输入图元、顶点着色器调用、裁剪前后光栅图元、像素和计算着色器调用。比较 PS 与内部渲染像素数能发现着色工作量偏大的阶段。辅助像素、深度测试和丢弃都会影响解释。
- Passed 是通过深度和模板测试的样本数。GSmpl/s 用该值除以该阶段耗时，表示每秒十亿个通过测试的样本。它衡量有效样本吞吐量，不能当成最终可见像素数或理论 ROP 峰值。CSV 另有每秒十亿个光栅输出图元。
- D3D12 的流水线统计查询仅支持 Direct。独立 Compute 队列记录真实 GPU 时间，剔除调度线程数按每组 128 线程计算，硬件 SM 指标需增强采集。
- GPU span 从最早的已用队列起点算到最晚的终点，含中间空隙。各队列通过频率和当帧 GetClockCalibration 对齐到 QPC。队列内使用原始时间戳差值。API 调用时间记录在 CPU 一侧，跨队列校准可能有偏差。依赖以实际 fence 为准，空隙也可能来自调度或空闲。设备不支持 Copy 时间戳或对齐失败时保留提交与依赖，缺失的跨度显示为 `--`。
- 文件覆盖交互渲染主循环及它的三条绘制队列。它不包含其他进程、系统调度器、驱动内部、初始化上传、每个后台线程的调用栈或逐条着色器指令。CPU 帧时间覆盖消息循环到绘制返回，采样和写盘在其后进行。卡顿可同时对照相邻帧的 start_qpc。
- VPERF v2 使用定长小端记录，并在每帧附加 CSM 明细。新版查看器可读取 v1 文件，并根据原始时间戳显示各级联绘制前的间隔。文件头和各帧带校验值。异常中止时可读取已完整落盘的帧。CSV 命令退出码 0 表示完整，2 表示导出可恢复部分，1 表示失败。

#### CSM 明细

每个重绘级联记录参与包围盒测试的页数、实际提交的页数和同时提交给其他级联的页数。按 LOD 统计的是地形网格的原始三角形数。常驻模型、未归档地形和雪地细分增加的三角形分别显示。发生地形过渡时，旧页与新页是两份绘制数据，分别计数。

缓存原因列记录常规近级联重绘、地形上传与过渡、截图检查、缓存失效、相机或太阳变化以及交错更新。复用的级联显示缓存复用原因。GPU 分段时间由普通 Release 版在目标机采集，目标机可只运行 VoxelWorld。录完再把 `.vperf` 复制到分析机，可以避免把网络写入混入采样。

#### 对比植被变形缓存

Ecology 在 Compute 队列缓存受交互影响的草叶枢轴以及 PP2 的关节变换，同时保留当前帧和上一帧的结果。CSM 与 G-Buffer 绘制同一植被实例的同档网格时共用 PP2 缓存。缓存满后继续使用原来的顶点着色器路径。

同一台显卡上用相同画面分别采集默认设置和带 `--no-ecology-deformation-cache` 的版本。进入 **Ctrl+1**，等待地形稳定后沿同一路线录制。比较 GPU span、Compute、Ecology G-Buffer 和 CSM 的中位数与 P95。关闭整个草交互需另用 `--no-grass-interaction`。

`--capture-ecology-deformation <目录>` 使用 WARP 和 DX12 Debug Layer 运行固定场景，输出缓存开关的截图、关节缓存使用量和逐阶段耗时。硬件提速以显卡实机 A/B 采样为准。

#### 复测 Ctrl+3 雪谷

```powershell
.\VoxelWorldViewer.exe --capture-live-snow .\snow-run --perf-capture .\snow-run\snow.vperf --flight-resolution 1280x720 --invokers 2 --voxel-density 1 --sdf-threads 8
```

采集会等植被淡入结束，记录 16 帧停留和 50 帧移动，然后单独生成截图与雪槽深度读回。对比帧率时使用相同的分辨率、Invoker 数量和画质设置，观察移动段的 GPU span、CPU DX12 record、Ecology G-Buffer 和 Clouds。此模式关闭垂直同步。

`--ecology-depth-prepass all` 会先绘制植被深度，再以 `EQUAL` 绘制材质。默认 `off`。比较时看父阶段 **Ecology G-Buffer** 的耗时，因为它包含深度预通道。`Ecology opaque` 和 `Ecology dither` 的流水线计数覆盖各自的材质绘制。

RTX 4070 Ti SUPER 的雪谷移动段里，材质批次的像素着色器调用中位数从 17.4 万降到 6.3 万，但第二次绘制约 2,235 万个图元，使父阶段中位耗时从 5.28 ms 增到 9.73 ms。

`--no-cloud-short-ray-sampling` 可恢复近景短射线的完整云采样。使用相同的云质量设置和视角，比较采集目录中的 `after.cloud-opacity.bmp` 和 `after.pipeline.txt`。

在 768×432 的同路线截图测试中，锁定云风并关闭动态生态物体。用默认云参数，以及覆盖率 0.95、密度 3.5 的浓云参数复测，两组优化前后的成像与云不透明度差异都在 8 位图像的一个灰阶以内。

## 编译和发行

```powershell
.\scripts\build-windows.ps1 -Configuration Release
.\scripts\package-windows.ps1 -Configuration Release -Zip
.\scripts\publish-windows.ps1 -Zip
```

Publish 使用 Release 优化与库，强制 `VOXEL_PROFILING=0`。查看器不编译录制器、CPU/GPU 窗口、快捷键、时间戳堆、流水线/遮挡查询、PIX 标记、计数器采样及统计回读。发行包不带分析器和采集脚本。渲染同步、模拟步进、地形调度和上传预算需要的时钟与 fence 保留。旧的基准测试及含计时的截图回归请使用 Release。也可在配置 CMake 时传入 `-DVOXEL_ENABLE_PROFILING=OFF` 对所有配置关闭分析功能。

发行脚本默认在 `dist` 下创建带时间戳的 `VoxelWorld-Publish-*` 目录，并一起打包查看器、命令行程序、运行资源和许可证。`-Zip` 在目录旁生成 ZIP。可用 `-OutDir` 指定新的或空的输出目录。

参考 [D3D12 时间戳和校准](https://learn.microsoft.com/en-us/windows/win32/direct3d12/timing)、[查询支持矩阵](https://learn.microsoft.com/en-us/windows/win32/direct3d12/queries)、[流水线统计定义](https://learn.microsoft.com/en-us/windows/win32/api/d3d12/ns-d3d12-d3d12_query_data_pipeline_statistics) 和 [NVIDIA Nsight Graphics](https://developer.nvidia.com/nsight-graphics)。
