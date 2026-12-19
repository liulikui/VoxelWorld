# 查看器操作手册：相机、Invoker、统计面板与离线运镜

原生查看器的界面、快捷键、自由相机、Invoker 设置、统计面板和离线运镜导出。渲染参数见 [rendering.md](rendering.md)，完整命令行见 [cli-reference.md](cli-reference.md)。

**离线性能分析**　Release 下按 `Ctrl+Shift+P` 录制或停止，拷贝生成的 `.vperf` 和 `VoxelPerfViewer.exe` 即可异机分析。采集机安装 Nsight Graphics 后，在 `VoxelPerfViewer.exe` 按 `Ctrl+N` 即可采集 Ecology 的 NVIDIA 硬件吞吐率；发行时用 `-Configuration Publish` 在编译期移除分析钩子。详见 [performance.md](performance.md)。

## 启动与界面概览

双击打包目录里的 `VoxelWorldViewer.exe`。查看器使用 Windows 原生 Direct3D 12，渲染实时生成的 Marching Cubes 网格，并用当前碰撞方案模拟刚体。摄像机实际位置始终参与数据 LOD，默认还有两条移动 Invoker 路径。暂停时仍可移动摄像机并更新驻留范围。轨道相机远离地表时仍保留整个星球的粗层数据，靠近新的地表位置后会逐层细分。

## 快捷键

| 操作 | 快捷键 |
| --- | --- |
| 切换 Mesh BVH、VoxelField、HashDAG、OpenVDB | `1`、`2`、`3`、`4` |
| 切换全星球和地表视角 | `F` |
| 进入／退出自由摄像机（从当前视角接管） | `C` 或 `Free [C]` |
| 自由摄像机前后左右移动 | `W` / `S` / `A` / `D` |
| 自由摄像机下降／上升 | `Q` / `E` |
| 自由摄像机转向、加速、调速 | 左键或右键拖动、按住 `Shift`（5 倍）、滚轮 |
| 自由摄像机地表防穿入 | `F4`，或 `Render settings... → Camera`；默认开启，间距 0.3 米 |
| 自由摄像机星球表面模式 | `U`、`Planet Free [U]`，或 `Render settings... → Camera`；默认关闭 |
| 绕视角中心旋转和缩放 | 左键拖动、滚轮 |
| 设置 Invoker 数量、巡航模式与移动速度 | 工具栏 `Invoker settings...` |
| 跟随指定 Invoker（继续自动巡航，WASD 接管） | 工具栏 `Camera` 选择 `Invoker N`，或按 `Tab` 切到下一个 |
| 接管时沿地表移动、加速 | `W` / `A` / `S` / `D`，`Shift`（3 倍） |
| 调整受控 Invoker 的基础移动速度 | 小键盘 `+` / `-`（乘／除 1.25） |
| 脱离当前 Invoker | `Esc` 或 `Camera` 选择 `Detached`，也可用 `C` 接入自由相机 |
| 开关 LOD 着色 | `L` |
| 开关各 Invoker 的 3D LOD 窗口线框 | `K` |
| 设置 LOD0 每边单元数并预览各级米数 | 工具栏 `LOD ranges...` |
| 切换地形和刚体的三角形线框渲染 | `F2` 或 `Wireframe [F2]` |
| 开关垂直同步 | `F3`，或 `Render settings... → HDR → Vertical sync` |
| 开关大气散射和地形空气透视（默认开启） | `H` 或 `Atmosphere [H]` |
| 开关行星体积云（默认开启） | `V` 或 `Clouds [V]` |
| 开关 CSM 阴影（默认开启） | `J` 或 `Shadows [J]` |
| 调整 CSM、大气、云、TAA、HDR、地表材质及去重复 | 工具栏 `Render settings...` 的对应 tab 页 |
| 在屏幕中心地形涂刷材质／清除当前星球的涂刷 | `P` / `Ctrl+P`；材质和半径在 `Surface` 页设置 |
| 选择星球地形和材质 | 工具栏 `Terrain` |
| 降低／提高曝光 0.5 EV | `[` / `]` |
| 向当前 Invoker 附近投放一组球、胶囊和盒子 | `B` |
| 暂停或重置模拟 | `Space`、`R` |

## 自由相机

自由摄像机以 double 保存位置，默认经典模式下 W/S 沿视线前后移动，A/D 左右平移，Q/E 沿相机上方向升降。开启星球表面模式（`U` / `Planet Free [U]` / `Render settings... → Camera` 或 `--free-camera-surface`）后，相机上方向自动对齐当地星球法线保持地平线水平，鼠标左右拖动绕当地星球法线转向，W/S/A/D 沿弯曲星球表面平移并平行输运朝向（跨两极无翻转），Q/E 沿星球径向垂直升降，随时切换均平滑衔接。初始速度随进入时的高度调整，状态栏显示基础速度；滚轮向上加速、向下减速，Shift 临时加速 5 倍。松开移动键或切换到其他应用时停止移动，暂停模拟仍可飞行并更新地形 LOD。默认启用地表防穿入：用解析地形和已发布网格共同确定地表间距，移动段检测已加载的三角形，避免高速越过地表；修正只改变相机位置，保留方向和滚转。F4 或 Camera 设置页可关闭以穿地调试，间距默认 0.3 米，可设 0.05–100 米。也可使用 `--free-camera-ground` / `--no-free-camera-ground`、`--free-camera-surface` / `--no-free-camera-surface`、`--camera-clearance-m 0.3`。这是相机约束，不改变 Bullet 刚体模拟。再次按 C 返回先前的轨道／地表模式，F 切换至锚定视角，Reset 退出自由模式。工具栏会随窗口宽度自动换行。

## Camera 世界坐标面板

右下角的 `Camera world (m)` 面板显示当前渲染摄像机的世界坐标 X / Y / Z、相机模式、`Alt (sphere)` 和 `AGL (terrain)`。数值单位为米，保留三位小数；sphere 高度相对半径 6,371,000 米的参考球面，AGL 则相对当地解析地形和已发布网格中较高的地表。未加载近地网格时采用解析高度，远轨道位置也使用解析高度。AGL 为负时标题标记 `BELOW TERRAIN`；参考球面高度为正仍可能在山体内部。面板随每帧摄像机位置刷新，暂停模拟时仍会更新自由摄像机信息，底栏总高度保持 128 像素。

### 相机贴地／穿入的采集验证

`--capture-cloud-grazing DIRECTORY --terrain mars --lod0-range 32` 在报告的相机位置 `(4678896.846, -3874562.075, 1920078.908)` 检查四个带滚转的地平线朝向。默认种子 42 下 sphere 高度约 107.4 米，当地地表约 234.8 米；穿入后几乎所有像素都被地形背面占据，体积云仅可能出现在个别网格缝隙像素。入口生成原始开关云、提高云质量、关闭大气、TAA、防穿入以及防穿入后关云等 36 个 GPU 对照，并检查原地修正、保留朝向、F4 自由穿地及高速跨星球移动段。运行 `python scripts/validate-cloud-grazing.py DIRECTORY` 验证并生成离线 `grazing-report.html` 对比。

## 统计面板

底部统计区分为 `Overview / LOD / Memory / Rendering / Controls` 五页：概览显示运行状态、Invoker、几何及范围；LOD 页列出各级块数、加载情况和已应用/请求范围；内存页分列进程、地形和 GPU 分配；渲染页显示材质、图集、GPU 时间、回退状态及效果开关。FPS、GPU 整帧毫秒数、VSync 状态和右侧摄像机坐标持续显示。详细文本自动换行，超出时可用滚轮或滚动条查看，不再截成省略号；点击文本后可用 Ctrl+A / Ctrl+C 选择复制，选中期间保留文本快照，取消选择后继续刷新。Esc 从统计文本返回视口。底栏仍为 128 像素高。

## 垂直同步

普通运行默认开启垂直同步，`Present(1, 0)` 会跟随显示器刷新率，60 Hz 下通常显示约 60 FPS。按 F3 或在 HDR 页取消 `Vertical sync` 后 Apply 可解除同步，也可使用 `VoxelWorldViewer.exe --no-vsync`；`--vsync` 显式开启。设备支持时，关闭同步使用允许撕裂的窗口呈现，并在缩放时保留交换链标志。材质性能对比继续自动关闭同步。关闭同步后的帧率仍取决于场景、CPU 和 GPU 工作量。[DXGI 呈现与撕裂支持](https://learn.microsoft.com/en-us/windows/win32/direct3ddxgi/variable-refresh-rate-displays)

## GPU 时间与显存统计

底栏的 `GPU ... ms` 由 D3D12 时间戳测量，从 GPU 地形上传前到色调映射结束，包括上传、CSM、材质、大气、云和时域重建；不包含 CPU 采样、CPU 上传准备、Present 等待和截图复制，也不是任务管理器的 GPU 利用率百分比。Rendering 页另列 Uploads、CSM 和各渲染阶段；原有 `Pipeline` 比较范围保持不变。Memory 页的 `GPU local MiB (process)` 来自 DXGI 的当前进程用量和系统分配预算，预算并非显卡物理总容量；本地段不可用时尝试共享段，查询不支持时显示 N/A。下方材质和图集分配已包含在进程 GPU 用量中，不应相加。[DXGI 显存统计字段](https://learn.microsoft.com/en-us/windows/win32/api/dxgi1_4/ns-dxgi1_4-dxgi_query_video_memory_info)

## Invoker 设置

`Invoker settings...` 打开独立设置面板，数量选项已从主工具栏移入面板。设置统一应用到所有 Invoker，默认数量 2，支持手动输入 1–10000 的整数。摄像机另外参与数据 LOD，工具栏的 `Camera` 用于跟随目标，WASD 开始手动接管。

- **Area patrol**：在指定半径内沿地表往返巡航，默认半径 1792 米；这是巡航活动范围，与体素 LOD range 无关。
- **Great-circle cruise**：沿穿过星心的固定大圆平面持续前进，贴合程序化地表高度，可以跨越经线、半球并绕行星球。
- **Cruise speed**：巡航速度，默认 1.5 米/秒。范围模式在转向处自然减速，大圆模式持续前进。
- **Return speed**：脱离控制后的归航速度，默认 3 米/秒。
- **Controlled speed**：受控移动的基础速度，默认 4.5 米/秒；小键盘 `+` 乘以 1.25，`-` 除以 1.25，状态栏即时显示，设置面板同步显示当前值。按住 Shift 临时加速 3 倍。

巡航和归航速度可设为 0 以暂停对应移动。Camera 选择目标后只跟随，不会暂停自动巡航。实际按 WASD 后才进入手动控制并暂停该 Invoker 的路线；Esc 脱离后按归航速度回到暂停的巡航点，再继续巡航；归航速度低于巡航速度时也能归队。速度修改保留路线进度；修改巡航模式或半径会从当前位置和当前前进方向建立新路线，保持位置连续，并恢复目标的自主巡航。调整数量保留现有刚体和其余 Invoker，移除当前受控目标时会安全脱离。暂停模拟仍可手动移动，自动巡航和归航等待模拟恢复。切换后端和 Reset 保留所选参数。Apply 生效，Cancel 丢弃本次编辑，Defaults 恢复上述默认值。

查看器也支持命令行设置：

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --invokers 2 --invoker-cruise great-circle --invoker-cruise-speed 1.5 --invoker-return-speed 3 --invoker-control-speed 4.5
.\build-windows-native\dist\VoxelWorldViewer.exe --invoker-cruise area --invoker-patrol-radius-m 100
```

`--invokers N` 在查看器和基准程序中也接受 1–10000。巡航和归航状态按实际数量动态分配。

`--capture-invokers DIRECTORY` 检查增加到 10000、接管第 10000 个目标并安全缩减、两种模式切换、巡航限速、接管暂停路线、归航完成以及小键盘调速；可以配合上述参数测试自定义速度，包括归航慢于巡航的配置。数量测试在地形更新前恢复小规模场景，不代表 10000 个 Invoker 同时细化地形的性能压测。CPU `--self-test` 另外验证整数输入上下界、范围边界、大圆完整绕行和固定平面、跨半球贴地移动、零速度暂停及参数校验。

## Invoker 与 LOD 数据流

Invoker 初始方向使用与数量无关的低差异球面序列，并以对跖点成对分布，覆盖整个星球；不会重复使用有限的撞击坑中心。先放在参考球面，以解析地形位置引导 LOD 请求，已发布的体素网格就绪后再沿径向投射到可见三角形上方 5 厘米。巡航和手动移动会持续贴地，LOD 替换时重新校正高度。地形尚未就绪的标记暂不显示，状态栏标记 `Surface pending`。接地查询缓存所属块和支撑三角形，只在离开该三角形或块被替换后重新查找。

滚动 clipmap 按各个 Invoker（包括摄像机）独立选择待更新层级，每个源在同一批次最多滚动一个窗口，并合并所有脏区域后统一平衡、生成和发布。设置 N 个 Invoker 会同时请求 N 套完整 LOD 层级，摄像机另加一个源；所有自主巡航点每个模拟 tick 都推进逻辑位置，是否 attach、地形是否加载完成都不会减少数量或暂停巡航。逻辑位置按解析地表计算，标记根据已发布网格修正显示高度；地形落后时继续保留真实的移动和更新压力。

状态栏分别显示 `Moving 256/256`（最近一个模拟 tick 实际推进的自主巡航点）与 `Invoker LOD0 X/256`（当前逻辑位置实际有 LOD0 数据的数量）。`LOD0 data pending` 仅表示数据尚未就绪，不会阻止对象移动。全局 Pause 或巡航速度 0 会停止相应移动，实际 WASD 接管的一个点交由玩家控制。此前“初始只细化两名、跟随目标优先、其余逐个准入”的查看器策略已移除。256 个区域会施加真实的 CPU 采样、网格生成、上传和内存负载；加载慢或覆盖跟不上会如实反映在统计中。GPU 复制完成后仍释放上传堆，避免保留第二份地形顶点。

测试刚体使用接近人体的米制尺寸：球体直径 1 米，胶囊体直径 1 米、总高 2 米（圆柱段高 1 米），箱体宽深各 1 米、高 2 米。显示几何和 Bullet 碰撞使用同一套尺寸。Invoker 的可视标记宽约 1 米、高 2 米，Invoker 本身仍是采样位置。投放物体分布在约 8.5 米半径内，从数米高度落下。地表概览相机默认距离 12 米，接管 Invoker 时默认跟随距离 6 米，视线对准离地 1 米的位置；滚轮可继续拉近，低空自由相机以 1 米/秒起步。

切换后端会从同一种子重建场景和刚体。状态栏显示 LOD 块数、三角形数量、刚体数量和 LOD 更新耗时，并每 0.25 秒刷新内存统计（MiB）：`RAM` 为当前进程工作集，`Private commit` 为进程私有提交量，`Peak RAM` 为进程启动以来的峰值工作集。另列出当前驻留地形的估算总量及体素字段、CPU 网格、碰撞、调度元数据分项；该估算属于进程内存的一部分，不包含后台构建、动态刚体、渲染资源和分配器额外开销，不应与进程统计相加。命令行可用 `--seed`、`--invokers`、`--scheme` 和 `--morton`。设备创建失败时会尝试 Direct3D 12 的 WARP 软件渲染，也可用 `--warp` 强制启用。受组织应用控制管理的电脑可能需要管理员批准本地生成的可执行文件。

## 离线运镜导出

可将 `forest`（绕林地树木推进）、`alpine`（峡谷与雪山航线）或 `cloud`（轨道到云层往返）导出为 PNG 序列。分辨率由 `--flight-resolution` 指定，FPS 和时长由 `--flight-fps`、`--flight-seconds` 指定。导出画面不包含查看器工具栏，分辨率独立于窗口大小。相机、云和风动按帧计算，地形生成或 PNG 写盘耗时不会造成跳帧。

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --export-flight results-forest-flight --flight-route forest --flight-resolution 1920x1080 --flight-fps 60 --flight-seconds 8 --clipmap off --voxel-density 0.5 --invokers 1
```

输出从 `frame-000000.png` 连续编号。帧数按时长乘 FPS 取最近整数。`flight.json` 记录实际宽高、FPS、帧数和时长，`trajectory.csv` 记录每帧时间及相机位置和朝向。可直接将 PNG 序列按清单中的 FPS 导入视频编辑器。

加上 `--flight-trajectory <trajectory.csv>` 可以复用之前导出的相机位置和朝向，用于同机位对照。
