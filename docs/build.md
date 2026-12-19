# 构建、测试与平台支持

Windows（Visual Studio + CMake 脚本）与 Linux/WSL 的构建方式，以及发布包、测试程序和验证脚本。

## 在 Windows 上重新构建

安装 Visual Studio 2022 或 2026，选择「使用 C++ 的桌面开发」、Windows SDK 和 CMake。在项目根目录的 PowerShell 中运行构建脚本。首次构建会下载并校验依赖源码，准备 Debug 和 Release 各自链接的库，并生成 Win64 Visual Studio 解决方案。脚本默认编译 Release。添加 `-Test` 会对所选配置执行本机 CTest。 [Visual Studio C++ 安装说明](https://learn.microsoft.com/en-us/cpp/build/vscpp-step-0-installation)

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\build-windows.ps1
.\build-windows-native\dist\VoxelWorldViewer.exe
.\build-windows-native\dist\voxel_world.exe --scheme all --out results-windows
```

要构建 Debug 并生成 PDB，运行下面的命令。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\build-windows.ps1 -Configuration Debug -Test
```

生成 Windows 发行包时运行专用脚本，构建 Publish 并在 `dist` 下生成可直接运行的目录。带 `-Zip` 时同时生成 ZIP。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\publish-windows.ps1 -Zip
```

在 Visual Studio 中打开 `build-windows-native` 下的 `VoxelWorld.sln` 或 `VoxelWorld.slnx`，选择 **Debug | x64**，确认启动项目为 **VoxelWorldViewer**，按 **F5**。调试命令行基准时，把 **voxel_world** 设为启动项目，可在项目的调试属性中填入 `--self-test`。打包后的 Debug 可执行文件和 PDB 位于 `build-windows-native\dist-debug`，Release 仍输出到 `build-windows-native\dist`。

`--self-test` 用局部地形验证异步密度切换、RayCast、ShapeCast 和刚体状态。Release 的 CTest 还会运行 `--self-test-global`，验证五档密度的全星球覆盖、远端碰撞、各级范围翻倍、各源独立滚动与全量重建的布局一致性、LOD 接缝和全局切换。如需在 Debug 中复查这些耗时场景，可以直接向 `voxel_world.exe` 传入 `--self-test-global`。Viewer 的 `--capture-dir` 还会验证 Invoker 数量变更、相机接管、移动与脱离后回归，并保存 `invoker-control.bmp`。

`voxel_clipmap_distribution.exe 256 256` 单独验证 256 个全球 Invoker、256 单元 range：运行时增加数量后的布局必须与全量重建一致，每个落点实际生成的细网格必须能接地，所有点同时离开旧窗口后也必须在同批恢复 LOD0，并与统一平衡后的全量布局一致。它逐点生成接地网格，不常驻全星球的全部字段和 GPU 顶点。Release 的 CTest 使用 `16 64` 快速执行同一组回归。

`voxel_invoker_streaming.exe 6 64` 验证真实 World 的分批构建与发布：从两点增加数量，全程不 attach，所有点每批移动，检查上传屏障之前状态不提前变化、各点实际 LOD0 网格与碰撞、LOD0 范围从第一批就满足设置、各级窗口及平衡布局与全量重建一致。Release 的 CTest 包含此项。可传入 `64 128 --centers-only` 单独测试 64 点 LOD0 区域驻留；这个选项不验证所有外层 LOD 窗口驻留。

`voxel_terrain_sampling [OUTPUT.bin]` 输出三个星球、两种种子及种子切回场景共 2122416 组 SDF、地表高度、法线和材质值，可用二进制文件检查优化前后完全一致。`voxel_terrain_mesh_reuse` 对三个星球、三档间隔的 72 个接缝块，逐点比较完整重建与内部复用的字段、三角形、单元分类和碰撞边界。两项均纳入 CTest。

网格测试同时覆盖索引存储的逐字节还原及从索引网格复用内部三角形。可在独立构建目录以 `-DVOXEL_ENABLE_ASAN=ON` 配置 AddressSanitizer（MSVC 使用 Release），检查项目代码的堆访问；预编译第三方库未插桩，MSVC 下关闭与这些库 ABI 不匹配的 STL 容器注解。

Viewer 的 `--capture-clipmaps DIRECTORY --invokers 8 --lod0-range 64` 验证增加数量后对象在数据等待期间继续巡航、实际网格接地及各层三角形数量，保存 `clipmaps.csv` 和多处统一高度的 LOD 着色/线框俯视图。它会完整生成和上传请求的全部区域；大数量检查可先使用上述 CPU 验证程序。

`--capture-clipmap-loading DIRECTORY --invokers N` 保留切换到 Mars、增加数量、依次跟随 8/9/12 的画面回放，所有 N 个源都以完整 LOD 为目标，按上述流式阶段逐批发布，不由 attach 决定加载资格。它只检查所查看的目标，不替代全体同时移动的性能测试。

`--capture-invoker-stress DIRECTORY --invokers 256` 全程不 attach：先确认新加入且没有细网格的 256 个点都持续移动，再统一预热全部区域，随后按正常帧累积模拟 600 个 tick（10 秒模拟时间），每个 tick 检查 256 个点都实际推进，每次请求检查 256 个完整 LOD 源加一个摄像机源。预热后的计时段持续滚动更新地形；`stress-frames.csv` 分别记录帧耗时、tick 耗时、移动数量、数据覆盖、构建数量和更新耗时，`stress-validation.txt` 记录预热、移动、末尾排空、内存和耗时分位数。预热只在该基准入口统一暂停全体，不是正常运行的逐点等待策略；低帧率时沿用查看器的 0.1 秒帧时间上限，报告同时给出模拟时间和实际时间。

`--capture-invoker-contract DIRECTORY --invokers 256` 快速检查同一套查看器逻辑：不 attach、在新区域细网格尚未就绪时推进全体 60 个 tick，输出 `stress-contract.txt` 和逐个源的 `stress-sources.csv`，检查实际数量、所有点移动、每个请求的最小 LOD 均为 0，随后退出。这个入口不做全量地形预热，不能当作完整性能验证；完整压力入口也会先保存这些文件，只有完成预热和持续移动后才生成 `stress-validation.txt`。压力测试要求巡航速度大于 0。

压力入口保留指定的间隔、range、速度及渲染参数，不自动降低负载。例如 `--capture-invoker-stress results-stress --invokers 256 --lod0-range 32` 使用较小覆盖范围发起 256 点完整数据压测；默认 range=128，range=256 是另一种显著更重的配置，应分开记录，不把 range=32 或仅少数区域驻留的结果作为默认范围的性能结论。全量预热超出机器资源时不算验证通过。`--capture-invokers` 的 10000 状态测试仍不属于全量地形压力测试。

压力入口使用不 attach 的近地自由相机；预热会排空全部渐进批次，直到完整范围和当前坐标的细块均就绪。`stress-progress.csv` 另有 `full_ranges` 列；首次全点中心就绪及最终快照会逐点验证实际细网格和碰撞，保存 `center-meshes.csv`，并从独立相机拍摄 8、9、12、32、64 号线框图。`--capture-invoker-moving-load DIRECTORY` 使用相同检查，但预热阶段也按正常帧的模拟时间推进全体演员，可复查边移动边首次加载的情况。两种入口都不会通过 attach 触发源的准入。

运行后用 `python scripts/validate-invoker-streaming.py DIRECTORY` 检查完整报告、逐点网格与碰撞、完整范围数量、600 tick 内全体移动及细块覆盖。缺少最终报告、只有请求或只有中心驻留均不能通过。完整驻留仍需要相应资源，流式发布没有消除总数据量。

`--lod0-only` 是单独的有界检查：要求已保存全体实际细网格/碰撞验证，并在所有点就绪后连续观测至少 60 秒，期间每次采样全体移动且全部拥有 LOD0；它不认证所有外层 LOD 驻留。2026-11-30 优化前的 Mars、64 点、1 米间隔、range=128，不 attach、从首次加载起持续移动：162.5 秒时 LOD0 达到 64/64，此后 376 秒的 406 次观测保持 64/64，逐点接地误差最大 0.00990 米。该次进程在外层窗口 35/64 处中断，没有完整压力报告，不算完整外层驻留压测通过。

## Linux / WSL 的无窗口基准

已验证 Windows 下的 WSL Ubuntu 20.04。默认构建从带 SHA-256 校验的 Bullet3 **3.24** 源码包编译 CPU 库。使用系统 Bullet SDK 时可加 `-DVOXEL_SYSTEM_BULLET=ON`。 [Bullet3 源码](https://github.com/bulletphysics/bullet3) · [Debian 源码包](https://packages.debian.org/source/bookworm/bullet)

在 WSL 中进入 `/mnt/d/GitHub/VoxelWorld` 后执行。

```bash
sudo apt-get install build-essential cmake ninja-build libopenvdb-dev libtbb-dev libboost-dev libboost-iostreams-dev
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
(cd build && ctest --output-on-failure)
./build/voxel_world --scheme all --out results
```

下面的命令测试 `grid` 的 Morton 排布，并导出全星球渲染网格。OBJ `o` 名称含块坐标及 LOD，可用 Blender 等工具查看。基准计时排除 OBJ 写出时间。

```bash
./build/voxel_world --scheme grid --morton --out results-morton
./build/voxel_world --scheme mesh --global --frames 1 --warmup 0 --bodies 0 --obj --out results-planet
```
