# 体素地形：精度、LOD、Clipmap 与自适应 HashDAG

地形预设、体素采样精度、SDF 采样线程、LOD 范围与三种覆盖调度方式。地表材质与图集见 [materials.md](materials.md)。

## 四种存储后端

四种方案共享同一套带撞击坑、坑缘和起伏的程序化星球，基准半径为 6,371,000 米，种子控制地形与查询回放。方案 1 按第三方插件的工作方式搭建基线。

| 方案 | 命令参数 | 渲染几何 | 地形碰撞 |
| --- | --- | --- | --- |
| 1 | `--scheme mesh` | SDF 采样后生成 Marching Cubes 三角形 | 以同一批三角形创建 Bullet 静态三角网格与 BVH |
| 2 | `--scheme grid` | 读取均匀体素块后生成 Marching Cubes 三角形 | 直接访问均匀体素块，可用 `--morton` 切换 4×4×4 块内 Morton 排布 |
| 3 | `--scheme dag` | 读取 HashDAG 后生成 Marching Cubes 三角形 | 直接遍历块内 HashDAG，精确去重相同值及八叉子树 |
| 4 | `--scheme vdb` | 读取 OpenVDB 后生成 Marching Cubes 三角形 | 通过 OpenVDB accessor 直接访问值。使用每块独立的 float 树，节点布局为 `Tree4<float, 3, 2, 2>` |

场查询与刚体接触共用三线性场。RayCast 按 DDA 遍历单元并求第一个零点。ShapeCast 对平移的球、胶囊和定向盒做时间与空间细分，记录细分后仍不确定的结果。字段刚体碰撞通过自定义 Bullet dispatcher 算法生成持久接触，多点约束、刚体间碰撞和求解交给 Bullet。模拟使用 60 Hz 固定步长和独立施加给每个刚体的径向重力。

字段块在生成时建立零面和实心单元的行位掩码。查询用位掩码与扫掠区间跳过空单元，并在候选单元批量读取实际存储的八个角值。ShapeCast 用支撑点射线提供已确认的命中上界，再通过零等值面包围盒、分离轴和三线性切平面余项排除更早的接触，难例继续细分。行位掩码计入字段内存，构建时间计入生成网格的阶段。

## 地形与材质预设

`Terrain` 下拉菜单可在三套地形之间切换。切换时按当前种子重建地形、碰撞和刚体场景。也可在查看器或基准程序使用 `--terrain classic|mars|volcanic` 和 `--seed N`。

| 预设 | 地形 | 材质 |
| --- | --- | --- |
| Classic | 原有的球面起伏和撞击坑 | 原有的灰色高度与坡度着色 |
| Mars Craters | 全星球分布的撞击坑，从几十米级小坑到千公里级盆地，带坑缘、外侧抛射堆积和中央隆起 | 氧化铁红尘、深色坑缘、岩区和岩屑 |
| Volcanic Highlands | 山脊、熔岩沟槽、宽广火山口及周围起伏 | 深色玄武岩、灰褐火山灰和氧化岩区 |

Mars Craters 的默认大气厚度为 **300 km**，云底为 **6 km**、云层厚度为 **24 km**、天气覆盖为 **0.35**；其余大气与云参数使用设置窗口中的初始值，包括开启大气和云、64 步积分、二相棋盘格和云时域重建。启动 `--terrain mars`、在界面切换到 Mars Craters 或在该星球的渲染设置中点击 `Defaults` 都会使用对应默认值。命令行显式指定的渲染参数优先于启动预设，与参数顺序无关。切换其他星球时，大气厚度、云层厚度与覆盖率恢复各自预设值。

预设使用当前工程的星球尺度和 LOD。区域起伏和坑形进入四种后端共用的 SDF。新预设的完全空区和实心区在远离零面时压缩为常量块。两套新材质使用连续的球面色区和 64、16、4 米三档程序化纹理，随屏幕像素覆盖范围渐隐。4 米层包含材质法线起伏。F 从轨道切到 Invoker 附近，滚轮可拉近看颗粒和坑壁。

火星预设使用约 4,600 个显式大型撞击坑与五级按球面位置和种子实时计算的中小型撞击坑。小坑可叠加在较老盆地内部。体素 LOD 决定能解析的最小坑形，轨道视角保留可分辨的大盆地。火星截图验证另外访问两个远离初始 Invoker 的区域，采集近地画面并检查当地的碰撞。

## 体素网格精度

工具栏 `Voxel step` 的数值直接对应 **米**，默认 `1x (1 m)`；`0.5x` 就是 0.5 米，`2x` 就是 2 米。它们不再乘旧版的 50 米基准。体素单元是相邻采样点之间的间隔，N 个单元需要 N+1 个采样点。

| 设置 | LOD0 采样间距 | 全场逻辑网格每边单元数 | 默认 range=128 的名义边长 |
| --- | --- | --- | --- |
| `0.0625` | 0.0625 米 | 2²⁸ | 8 米 |
| `0.125` | 0.125 米 | 2²⁷ | 16 米 |
| `0.25` | 0.25 米 | 2²⁶ | 32 米 |
| `0.5` | 0.5 米 | 2²⁵ | 64 米 |
| `1`（默认） | 1 米 | 2²⁴ | 128 米 |
| `2` | 2 米 | 2²³ | 256 米 |

切换后在后台重建体素场、网格和碰撞，完成后统一替换；摄像机、刚体位置及速度继续保留。range 的单元数量保持不变，实际覆盖米数随间隔同步变化，星球尺寸和全场边界不变。状态栏显示已发布的间隔、单元数和实际边长，重建期间另显示目标值。切换后端和 Reset 会保留选择。

原生查看器和命令行基准都支持 `--voxel-density`（也接受 `--density`），其值现在是 LOD0 的米制采样间隔；`--lod0-range` 是全局模式中 LOD0 的名义每边单元数。

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --voxel-density 0.5 --lod0-range 256
.\build-windows-native\dist\voxel_world.exe --scheme grid --global --voxel-density 0.5 --lod0-range 64 --frames 1 --warmup 0 --bodies 0 --obj --out results-density
```

CLI 的 `settings.txt` 保存采样间隔、range 单元数、名义边长与半边长；OBJ 写入 `finest_spacing_m` 和 `lod0_cells_per_edge` 元数据。浏览器预览按实际米数显示，新打包脚本同时兼容旧版 50 米基准的 OBJ。

## SDF 采样线程

原生查看器和命令行都接受 `--sdf-threads N`。省略或填 `0` 时，使用 oneTBB 可用逻辑线程数的 75%（向下取整，范围 1–16）。显式设置正整数时，上限为 oneTBB 可用逻辑线程数。C++ 调用方可以通过 `World` 构造函数的最后一个参数传入相同设置。

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --terrain mars --clipmap off --invokers 64 --voxel-density 0.0625 --sdf-threads 8
.\build-windows-native\Release\voxel_world.exe --terrain mars --resident-dag-moves 1 --sdf-threads 8
```

Overview 的 `SDF build threads` 显示实时活跃数量、有效上限、自动或手动设置、可用逻辑线程数以及最近一次已发布构建的并发峰值。该上限包含发起构建的线程，覆盖同一块任务内的 SDF 采样、字段存储、网格与碰撞数据准备。

## LOD 范围

点击 `LOD ranges...`，填写 **LOD0 cells / edge**。默认 **128**，有效值为 32 至 4,194,304 的整数 2 的幂。这个值表示每条边的单元数，既不是米数，也不是半径。最小值对应一个 32³ 的存储块。

设 range 为 N，LOD0 间隔为 s 米，则 LOD k 的采样间隔为 `s × 2^k`，名义窗口边长为 `N × s × 2^k`，半边长是它的一半。例如：

| range=4096 | LOD0 间隔 | LOD0 名义边长 | LOD1 名义边长 |
| --- | --- | --- | --- |
| 0.125x | 0.125 米 | 512 米 | 1024 米 |
| 0.5x | 0.5 米 | 2048 米 | 4096 米 |
| 1x | 1 米 | 4096 米 | 8192 米 |
| 2x | 2 米 | 8192 米 | 16384 米 |

这是分辨率与覆盖的定义，不会预先密集分配 N³ 个体素：内层由更细的 LOD 占据，外层只保留相应的粗块，空区和实心区保持稀疏。每个 Invoker 有一组独立窗口。窗口按块滚动并保留滞回余量，实际驻留边界还会向块边界取整并进行 2:1 平衡，因此实际覆盖的单元数可能略多于 N，窗口米数也可能略大于名义边长。`K` 显示实际已发布窗口，`L` 显示实际地表 LOD；对话框显示各级名义间距和边长，以及 LOD0 的半边长。当窗口半边长足以从 Invoker 覆盖全场时，后续使用全场回退层。

全局 LOD 的砖块在每一级都保持 32³ 个单元，块宽随 LOD 放大，避免旧版远层只有每边 4 个单元导致的大量小块。`Planet::mayContainSurface` 使用保守的梯度界限判断可合并的纯空或实心区域，不仅检查角点；同一界限也用于字段采样前的常量认证。大范围依然有真实的开销：4096³ 是约 **687 亿个逻辑单元**，即使只有一张平面地表，每层也有约 **1678 万个地表单元**，再加网格、碰撞、多个 Invoker 与后台替换所需内存。默认值改为 128；大量 Invoker 的总开销仍需实测，4096 需要根据内存和加载时间评估。

连续移动时，查看器根据各 Invoker 和相机速度预测窗口位置，每批为每个源独立滚动一个窗口和一个轴，处理进出窗口的切片及 2:1 接缝。顶点着色、GPU 打包和 Bullet 碰撞体在后台准备，GPU 按帧上传完成后统一发布，旧数据保留到替换就绪。更改范围同时更新全场回退层，防止远端留在旧分辨率。状态栏 `LOD blocks 0/1/2/3/4+` 是已发布的块数；`LOD0 128 cells/edge (64 m side)` 表示 0.5 米间隔下的已发布范围，重建时显示目标单元数与米数。暂停模拟仍可更新地形。

`--capture-lod-ranges DIRECTORY` 验证当前 range → 两倍 range → 原 range，保存四张对照图和 `lod-range-validation.txt`；报告同时记录采样间隔、名义边长、含余量的窗口边长及块数。可以使用 `--lod0-range 64` 快速检查发布过程，也可配合 `--terrain mars`、`--voxel-density 0.5` 检查其他地形和间隔。CPU 集成测试覆盖六档间隔、4096 单元的换算、全场覆盖、稀疏合并、相邻 LOD 接缝、滚动预测、运行时切换以及刚体状态保留。

## 自适应 HashDAG

查看器的 **3D Clipmap** 按钮可在运行中切换。关闭后，Invoker 和摄像机直接驱动自适应八叉树细分。重叠区域采用较细的请求，远区保留粗层，相邻叶保持 2:1 过渡。切换时继续使用当前的渲染和碰撞数据，等新批次上传后一起发布，刚体和摄像机状态保留。

世界级 DAG 按内容合并相同的八叉树分支和叶字段。叶内以 2×2×2 样本为最小数据组，对样本和内部节点去重，保留浮点样本精度。RayCast、球体、胶囊和盒体 ShapeCast 从世界 DAG 遍历到叶字段，渲染仍使用同一批字段提取的网格。

按 **K** 查看已发布边界。Clipmap 模式显示窗口，HashDAG 模式显示实际驻留的叶 AABB，默认显示 LOD0，按 **Shift+K** 循环查看其他已驻留的层级。命令行可用 `--show-ranges` 启动时显示。

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --clipmap off --voxel-density 0.0625 --lod0-range 64 --show-ranges
.\build-windows-native\dist\voxel_world.exe --compare-terrain --voxel-density 0.0625 --lod0-range 64 --frames 21 --queries 96 --stream-every 2 --bodies 0 --out results-hashdag
```

查看器和命令行默认开启 Clipmap。开启时 `--scheme dag` 使用 Clipmap 驱动的块内 HashDAG，关闭时启用世界级 HashDAG。命令行 `--compare-terrain` 对同一回放依次运行 Grid + 3D Clipmap、自适应 HashDAG。[模式对比和复跑参数](benchmarks-full.md#自适应-hashdag-与-grid--3d-clipmap)

更新时跨 LOD 复用世界格点，连续移动时按层保留粗块锚点。火星的自适应 HashDAG 对能证明远离表面的区域延迟求值，保留表面和接缝的精确距离。64 个 Invoker、0.0625 m 间距、LOD0 每边 128 个单元的压测中，初始加载单批 CPU 更新 P95 从 24.66 秒降到 4.36 秒。持续移动中的 LOD0 覆盖率单独记录。[实现细节、验证边界和压测命令](benchmarks-full.md#火星-64-个-invoker-的-hashdag-流式加载)
