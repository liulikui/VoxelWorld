# VoxelWorld

**地球尺度的程序化星球 · 体素 SDF 地形 · DirectX 12 实时渲染**

一个独立的 C++17 实验工程：在半径 **6,371,000 米**的程序化星球上实时生成、渲染并碰撞体素地形，配行星级体积云、生态植被、雪山峡谷与积雪交互。所有画面都由种子和固定采集入口生成，可复跑、可对照。

> **版权与使用限制**　本仓库目前**禁止用于任何商业应用**，任何项目使用或商业授权都必须联系 `liulikui@gmail.com`。`assets/mann_weights.bin`、`assets/wolf_mann*.glb` 及狼的控制代码源自 SIGGRAPH 2018 MANN / AI4Animation（University of Edinburgh），**仅限学术研究与教育用途**。详见 [LICENSE](LICENSE)、[third_party/MANN-NOTICE.txt](third_party/MANN-NOTICE.txt) 与文末[许可说明](#版权与许可声明)。

![Ecology 星球谷底草坡看向腹地雪峰](docs/screenshots/alpine-gorge.jpg)

*`Ctrl+6` 峡谷侧坡机位：站在谷底草坡，顺着峡谷望向腹地雪峰与冰川。同一份 SDF 同时驱动体素网格、碰撞查询与远景 LOD；谷雾与山腰云带来自体积云系统。*

## 项目一览

| 维度 | 现状 |
| --- | --- |
| 星球尺度 | 半径 6,371 km；八叉树叶节点覆盖 ±8,388,608 m 的包围立方体 |
| 地形精度 | LOD0 采样间隔 0.0625 / 0.125 / 0.25 / 0.5 / 1 / 2 米，默认 1 米 |
| 存储后端 | Mesh BVH、均匀 Grid、HashDAG、OpenVDB，四种后端共用同一 SDF 与网格路径 |
| 星球预设 | Classic、Mars Craters、Volcanic Highlands、Ecology |
| 坐标精度 | CPU 与 Bullet 全程 double；GPU 用 df64 拆分高低位，深度为 reverse Z |
| 渲染 | 延迟着色 + HDR、4 级 CSM、TAA、单次散射大气、半分辨率体积云 |
| 生态 | 23 类程序化资产、三档 LOD、`ExecuteIndirect` 实例绘制、草浪与四层枢轴风动 |
| 碰撞 | 直接查询体素 SDF：三线性场解析射线、球/胶囊/盒连续扫掠、Bullet 自定义算法生成接触，无地形三角网格 |
| 可执行程序 | `VoxelWorldViewer.exe`（DX12 查看器）、`voxel_world.exe`（无窗口 CLI）、`VoxelModelViewer.exe`（模型体素查看器） |

## 特色功能

### 1. 地球尺度的大世界

- 星球半径为 6,371 km，地形是沿径向测得的有符号高度场，形状按三线性零等值面求交。
- CPU 的相机、顶点、变换、LOD 与碰撞查询全部使用 double，Bullet 以 `BT_USE_DOUBLE_PRECISION` 编译。
- GPU 上传边界把 double 拆成 `hi = float(v)` / `lo = float(v - hi)`，顶点着色器先用 df64 减去相机位置，再转入 float 相机相对空间投影；地形、刚体、标记和线框共用这条链路。
- 大气射线求交与高度积分同样用 df64，并按 `(r² − R²) / (r + R)` 求采样点高度，避免地球尺度下的相对消减。
- 公共平移 `(10¹², −10¹², 10¹²)` 米的对照图与未平移画面逐像素一致（允许少量未抗锯齿边缘差异）。

### 2. 四套程序化星球

| 预设 | 地形 | 材质与默认值 |
| --- | --- | --- |
| Classic | 球面起伏与撞击坑 | 灰阶高度/坡度着色 |
| Mars Craters | 约 4,600 个显式大型撞击坑 + 五级程序化中小坑，坑缘、抛射堆积、中央隆起 | 氧化铁红尘、深色坑缘；大气 300 km，云底 6 km、厚 24 km、覆盖 0.35 |
| Volcanic Highlands | 山脊、熔岩沟槽、宽广火山口 | 深色玄武岩、灰褐火山灰 |
| Ecology | 纬度/海拔驱动的气候、雪山、峡谷、河流切蚀、植被 | 草原/森林/雪地/荒漠/戈壁混合地表 |

![火星预设的撞击坑群：坑缘、中央隆起与深色坑底](docs/screenshots/mars-craters-aerial.jpg)

*Mars Craters 高空视角：4,600 个显式大型撞击坑叠加五级程序化中小坑，坑缘岩区、抛射堆积与深色坑底在氧化铁尘沙上形成对比（2560×1440 采集）。*

### 3. 体素地形与分层 LOD

- 每个采样块固定 32³ 单元；LOD 每升一级，采样间隔与块边长同时翻倍，相邻块保持 **2:1 接缝**。
- 两种覆盖调度：**3D Clipmap** 为每个 Invoker 和相机各自滚动一套窗口；**自适应 HashDAG** 直接按八叉树细化，重叠区域取最细请求。
- 纯空气与实心区域经保守梯度界限认证后合并成粗节点；块内常量场与单元行掩码也按常量存储。
- 远景 LOD 的粗糙度用几何重建残差金字塔估计，按屏幕误差决定是否继续细化，山体在相机 30 km 内可细到 4 m 间隔。

![全球 LOD 线框：中心密、外围逐级放大](docs/screenshots/lod-wireframe.jpg)

*`K` 键显示的 LOD 窗口线框：中心为 LOD0，向外每级间隔与块边长翻倍，接缝严格 2:1。*

### 4. 生态星球：植被、草浪与风动

- 23 类程序化资产：青草、狗尾巴草、银穗芒、羽扇豆、灯芯草、鸢尾、槭树、垂柳、蕨类、灌木、岩块等。
- 每个物种三档网格：近景有叶柄、弯曲叶面、叶缘与叶脊，中远景减少叶片并用面积补偿维持冠幅。
- DX12 计算着色器做视锥/距离剔除与近中远分桶，`ExecuteIndirect` 索引实例绘制；顶点、索引与枢轴共用 GPU 本地缓冲。
- 草浪由约 33 m 波长的行进阵风驱动，波峰约 7 m/s 向前推进；树木叶片沿树干→主枝→小枝→叶片四层枢轴继承风动。
- 草叶接触阴影用 5 个加权屏幕空间采样估算，约 6–28 m 内按像素覆盖淡出，远处用地表草冠覆盖率近似。

![Ctrl+1 草甸：草浪、银穗芒与散落乔木的全屏视角](docs/screenshots/ecology-grassland.jpg)

*`Ctrl+1` 草甸机位（2560×1440 采集）：近中远三档 LOD 的 23 类资产同屏，草浪按约 33 m 波长的行进阵风翻涌，远景是银穗芒与散落乔木。*

![Ctrl+2 森林：树冠层、林下草地与草叶接触阴影](docs/screenshots/ecology-forest.jpg)

*`Ctrl+2` 森林机位：树干→主枝→小枝→叶片四层枢轴继承同一阵风，冠层投影、草叶自遮挡与接触阴影同时生效。*

### 5. 雪山、峡谷与积雪

- `Ctrl+6/7/8` 三个预设机位：峡谷侧坡、崖缘观景点、云层上方的群峰。
- 全球等面积候选区按种子、板块边界与相对运动确定抬升位置，生成非对称刃脊、冰斗、鞍部与错位岩阶，全部写入同一 SDF。
- 每片山地先建立下坡排水图，用汇水面积×坡度的幂律估计河流切蚀，沟底平缓处停止下切，截面烘焙成压缩深度场。
- 雪线随纬度与湿度变化：预设下限 1,180 m，赤道附近约 5,000 m；地表按草甸、碎石、裸岩、雪冰四层着色。

![雪山群峰与山腰地形云](docs/screenshots/alpine-summit.jpg)

*`Ctrl+8` 云上视角：刃脊、雪线与山腰地形云带接入同一套体积云与投影。*

**积雪交互**

- 积雪按海拔、纬度、温度、湿度与风积生成**有厚度**的雪层，写入地形 SDF，Invoker 从同一份数据取下沉量，深雪中移动会变慢。
- 停留时压出雪面，起步和转向会挤高雪槽边沿并扬起雪粉；雪槽离开后逐渐回填，压实的表面略偏冷色、槽边保留松雪。

![积雪交互：Invoker 压出的雪槽、挤高的槽边与雪面投影](docs/screenshots/snow-interaction.jpg)

*雪原盆地的实机采集（2560×1440，TAA 开启）：雪槽凹陷、槽边隆起、压实的冷色槽底与松软槽边出自同一份积雪数据；雪层同时覆在岩石与树冠上并实时投影。*

### 6. 行星体积云与天气

- 两级尺度：约 **1,400 km** 的连续球面天气图决定云区与晴空，**45 km** 的三维场塑造云团；1.4 km / 370 m / 155 m 的 Worley 频带只修改边缘密度。
- 半分辨率积分 + 独立时域重建 + 深度感知上采样，最后合成到线性 HDR；地形接收低频天气阴影，不透明前景遮挡云。
- 支持云下、云上、云内连续飞行；穿云时视线短距离内的云缘区间细分采样。
- 局部云海可出现砧顶塔云、双塔、弧形云列、浅层积云簇；Ecology 另有积雨云单元与 15–19 km 高的深对流塔。
- 每个星球有独立天气分布，`--cloud-seed` 可单独复现或随机化云海布局。

![四个星球的轨道云海对照](docs/screenshots/planet-cloud-seas.jpg)

*同一机位下 Classic、Mars、Volcanic、Ecology 的轨道云海：天气图、云量与云顶发展各不相同。*

![积雨云柱：距云约 23 km、砧状顶随风展开、进入云塔](docs/screenshots/cloud-cumulonimbus.jpg)

*积雨云单元的三个观察距离：云塔、沿风向铺开的砧状云顶、以及进入云内（开启 TAA）的画面。*

### 7. 体素模型与地面寻路

- `VoxelModelViewer.exe` 可检查内置树木、灌木、岩块，也能 **Open OBJ** 打开任意封闭网格；支持源网格/体素表面/轴切片三种视图。
- 模型以局部 32³ 单元砖块存储，实例共享同档 HashDAG 与提取网格；树共享 0.0625/0.125/0.25 m 三档，石头 0.03125/0.0625/0.125 m 三档。
- 生态树木与石头接入全局模型体素场：实例 ID 由地形块确定性生成，RayCast/ShapeCast 返回同一实例 ID，`Hit::ecology` 区分生态与手动摆放。
- `C` 进入自由相机后左键点击树或石头，橙色轮廓沿可见边缘高亮——拾取读取已绘制像素的实例 ID，因此会跟随风动、LOD 与实际遮挡。
- 地面导航从统一碰撞场提取多层可走面，用胶囊验证净空与台阶；`F11` 预览 30 m 内的区域路径，`voxel_world` 可把路径写成 `navigation-path.csv`。

![四种植物的源网格与体素化预览](docs/screenshots/voxel-models.jpg)

*模型检查器：阔叶树、松树、浆果灌木的源网格与体素表面，木质部分参与碰撞，叶片用于渲染与拾取。*

### 8. 现代渲染管线

- G-buffer：RGBA8 存地形高度/坡度/坑缘权重与材质标记，RGBA16F 存世界法线与粗糙度，RGBA32F 存前帧屏幕位置与视图深度，另有 D32 反向深度与 R32_UINT 三角形标识。
- 全屏光照阶段从深度重建相机相对位置，计算方向光、环境光、镜面、级联阴影与大气透视；天空与调试线框也在 HDR 空间合成。
- 输出经 TAA、曝光、ACES filmic 近似与 sRGB 转换；场景颜色为 `R16G16B16A16_FLOAT`，可保留大于 1 的亮度。

![G-buffer 四通道：材质底色、世界法线、粗糙度、对数视深](docs/screenshots/gbuffer-debug.jpg)

*`--render-debug gbuffer`：左上材质底色、右上世界法线、左下粗糙度、右下对数视深。*

### 9. 基于体素的碰撞检测

- 地形**不生成三角网格碰撞体**：射线拾取、球/胶囊/盒扫掠和刚体接触都直接读渲染用的同一份体素 SDF，改精度或换星球时碰撞自动跟着变。
- 射线在单元内把三线性场代入得到 t 的三次方程，按导数根切分后用 Newton + 二分收敛到 1e-10 量级，法线取解析梯度；八叉树按扫掠管裁剪，长射线只访问真正经过的块。
- 连续扫掠先用支撑点射线拿到可确认的上界，再用零等面包围盒在扫掠体内裁剪候选、按进入时间排序求解；预算内判不出来就返回 `Unresolved`，不谎报安全。
- 刚体侧是自定义 `btCollisionAlgorithm`：地形以表面包围盒代理进 broadphase，接触点由场直接写进 Bullet 持久流形，60 Hz 定步长 + 径向重力。
- 树木、石头、生态实例与地面寻路共用这套场，命中结果带 `instance` / `ecology` 标识，所以"能走的路"和"能撞的墙"永远一致。
- 1 m 精度下球/胶囊/盒扫掠 P50 约 12 µs、静态碰撞只占 1.4 MiB；同条件三角网格方案要 462 MiB，胶囊扫掠 31 µs，0.125 m 时涨到 877 µs。

细节见 **[docs/collision.md](docs/collision.md)**，完整数值见 [docs/benchmarks-cast.md](docs/benchmarks-cast.md)。

## 渲染特性

下面只列要点；完整实现、参数与验证见 **[docs/rendering.md](docs/rendering.md)**。

### 延迟着色、HDR 与 CSM

- 地形顶点按空间分组缓存到 GPU，主视图与每级阴影各自剔除绘制范围外的分组。
- 独立材质阶段写两张 RGBA16F 颜色与法线/粗糙度缓冲，可选直接求值或按需图集。
- CSM 四张深度图，默认 1024²；视锥分割按对数与均匀混合，再用**近景范围约束**（默认最近一级最多 64 米视深），避免公里级远景把人体尺寸物体的阴影压成几个纹素。
- 接收面用 3×3 PCF，级联末尾 10% 混合到下一层；轨道视角超出局部阴影距离时关闭局部 CSM。

| 每级分辨率 | 四张深度图显存 |
| --- | --- |
| 1024² | 约 16 MiB |
| 2048² | 约 64 MiB |
| 4096² | 约 256 MiB |

### 大气散射与天空光

- 默认 100 km 厚大气，Rayleigh/Mie 单次散射，16 个视线样本 × 6 个太阳光路径样本，含太阳遮挡、视线消光与地形空气透视。
- 天空光用当前散射系数、海拔、太阳高度与局部径向计算低频天空照度，按材质粗糙度估算天空反射，默认关闭（`Ctrl+Y` 开启）。
- 调节厚度时 Rayleigh/Mie 尺度高度按比例缩放，便于做同机位对照。

### 体积云

- 云先在半分辨率计算 Beer–Lambert 消光、前后向散射与多次散射补光，再做时域重建与上采样合成。
- 采样质量 32/64/96 步，默认 64；`Fine detail strength` 与 `Self-shadow strength` 可设 0 做对照。
- 近处按半分辨率像素投影宽度与步长选择连续 mip，近处缩小抖动幅度；快速移动时降低过时历史的权重。

### TAA 与云时域重建

- 流程：G-buffer → 材质/图集 → 云积分与云时域重建 → 延迟 HDR 光照 → 场景 TAA → 锐化/曝光/色调映射。
- Halton(2,3) 亚像素抖动，8/16/32 帧周期；历史在未曝光线性 HDR 空间累积，含深度与材质拒绝、YCoCg 邻域方差裁剪、亮度加权与运动响应。
- 输出与历史统一保存在不抖动的像素网格上：用当前投影偏移重建抖动输入，再从运动数据扣回上一帧偏移，避免整幅画面跟随 Halton 序列高频晃动。
- 云有独立的半分辨率双缓冲历史，按贡献加权平均深度重投影，并补偿云形的风位移。

### 地表材质

- 五种求值方式：Legacy procedural、Triplanar、Biplanar、Stochastic、Solid 3D；四种着色路径：Direct、Grid atlas、FastAtlas (2025)、TABI (2026)。
- 图集只对当前可见三角形建立共享边连通分区、投影参数化、GPU 装箱，再重新光栅化实际几何着色——不需要为整颗星球预分配纹理。
- 铺贴去重复三档：`Periodic`、`Random tiles`、`Histogram-preserving random tiles`；格点哈希按 28 位包裹，最小 0.125 m 周期仍覆盖整颗地球。
- 细节按世界空间导数相对纹理周期淡出，默认 0.08 → 0.65 个周期/像素。

![沟蚀细节的前后对照：上一轮过深沟槽 vs 本轮断续沟槽与粗糙滤波](docs/screenshots/terrain-rills.jpg)

*地形细节迭代：细沟的宽度、深度、间距与弯曲按下坡分段改变，体素块边界取相邻较粗档的采样。*

### 渲染调试视图

`Ctrl+G` 循环、`Ctrl+O` 切换 Overdraw，或在 `Render settings → HDR → Render debug` 中选择：

| `--render-debug` | 输出 |
| --- | --- |
| `gbuffer` | 材质底色 / 世界法线 / 粗糙度 / 对数视深四宫格 |
| `albedo`、`normal`、`roughness`、`depth` | 单通道 |
| `velocity` | 屏幕空间位移，紫色表示缺少上一帧位置 |
| `material-id`、`primitive-id` | 伪彩色材质标签与几何像素 ID |
| `overdraw` | 每像素片元数（蓝 1、青 3、绿 8、黄 23、红 64+） |
| `cloud-steps` | 半分辨率主射线采样次数（青 3、绿 15、黄 63、红 255+） |

## 快速开始

**构建（Windows，需 VS2022/2026 + Windows SDK + CMake）**

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\build-windows.ps1
.\build-windows-native\dist\VoxelWorldViewer.exe
```

Debug + PDB：加 `-Configuration Debug -Test`；发行包：`.\scripts\publish-windows.ps1 -Zip`。Linux/WSL 与全部测试程序见 **[docs/build.md](docs/build.md)**。

**三个程序**

| 程序 | 用途 |
| --- | --- |
| `VoxelWorldViewer.exe` | 交互查看、截图采集、离线运镜；`1`–`4` 切后端，`F` 切轨道/地表，`C` 自由相机 |
| `voxel_world.exe` | 无窗口基准、OBJ 导出、碰撞与寻路测量 |
| `VoxelModelViewer.exe` | 模型体素查看器与 OBJ 导入 |

**常用命令**

```powershell
# 火星 + 低曝光 + 半覆盖云
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain mars --exposure -1 --cloud-coverage 0.5

# 生态星球，五种地貌
.\build-windows-native\Release\VoxelWorldViewer.exe --terrain ecology --clipmap off --voxel-density 0.5 --invokers 5

# 导出 1080p60 森林航线
.\build-windows-native\Release\VoxelWorldViewer.exe --export-flight results-forest-flight --flight-route forest --flight-resolution 1920x1080 --flight-fps 60 --flight-seconds 8

# 无窗口 CLI 跑四种后端
.\build-windows-native\Release\voxel_world.exe --scheme all --out results-windows
```

**核心快捷键**

| 操作 | 快捷键 |
| --- | --- |
| 切换后端 / 轨道 ↔ 地表 | `1`–`4` / `F` |
| 自由相机（移动 WASD，升降 QE，Shift 加速） | `C` |
| 阴影 / 大气 / 体积云 | `J` / `H` / `V` |
| 曝光 −/+ 0.5 EV | `[` / `]` |
| LOD 着色 / LOD 窗口线框 | `L` / `K` |
| 线框渲染 / 垂直同步 | `F2` / `F3` |
| 材质涂刷 / 清除 | `P` / `Ctrl+P` |
| 渲染调试 / Overdraw | `Ctrl+G` / `Ctrl+O` |
| 生态地貌跳转 | `Ctrl+1`–`Ctrl+5`（草原/森林/雪地/荒漠/戈壁） |
| 雪山机位 | `Ctrl+6`–`Ctrl+8`（峡谷/崖缘/云上） |
| 投放刚体 / 暂停 | `B` / `Space` |

完整快捷键、统计面板、Invoker 设置与离线运镜见 **[docs/controls.md](docs/controls.md)**；全部命令行参数见 **[docs/cli-reference.md](docs/cli-reference.md)**。

## 文档

| 文档 | 内容 |
| --- | --- |
| [docs/rendering.md](docs/rendering.md) | 坐标与精度、延迟着色/HDR、CSM、大气、体积云、TAA、渲染设置面板 |
| [docs/controls.md](docs/controls.md) | 查看器界面、快捷键、相机、统计面板、Invoker、离线运镜 |
| [docs/cli-reference.md](docs/cli-reference.md) | 三个程序的全部参数 |
| [docs/terrain-and-lod.md](docs/terrain-and-lod.md) | 四种存储后端、地形预设、体素精度、SDF 线程、LOD 范围、Clipmap、HashDAG |
| [docs/materials.md](docs/materials.md) | 分层表面、铺贴去重复、材质图集 |
| [docs/ecology.md](docs/ecology.md) | 生态植被、草浪、雪山峡谷、积雪交互 |
| [docs/models-and-navigation.md](docs/models-and-navigation.md) | 模型体素、场景摆放、地面寻路 |
| [docs/collision.md](docs/collision.md) | 体素碰撞：射线/扫掠算法、Bullet 接触生成、性能与边界 |
| [docs/optimization.md](docs/optimization.md) | 多 Invoker 流式加载、内存优化与实测数据 |
| [docs/benchmarks.md](docs/benchmarks.md) | 基准口径、压测入口、验证脚本、对照图集 |
| [docs/build.md](docs/build.md) | Windows/Linux 构建、测试程序与验证 |
| [docs/performance.md](docs/performance.md) | `.vperf` 离线分析、队列依赖、Nsight 硬件指标 |
| [docs/materials-algorithms.md](docs/materials-algorithms.md) | 材质与图集算法细节、当前边界 |
| [docs/benchmarks-full.md](docs/benchmarks-full.md) · [docs/benchmarks-cast.md](docs/benchmarks-cast.md) | 查询、流式与 ShapeCast 的完整数值 |

**专项记录**

| 文档 | 内容 |
| --- | --- |
| [docs/internals.md](docs/internals.md) | 代码级技术深析：SDF、Chunk/Layout、接缝、四种后端、LOD、查询与渲染 |
| [docs/cloud-upgrade.md](docs/cloud-upgrade.md) | 体积云升级分析：现状、外部对照与后续选项 |
| [docs/ecology-optimization.md](docs/ecology-optimization.md) | 植被视野翻倍、远距停风与 GPU 耗时分析器 |
| [docs/startup-optimization.md](docs/startup-optimization.md) | 启动 286 秒 → 8 秒：构建期预编译着色器 |

**原理讲解（单文件 HTML，浏览器直接打开）**

| 文档 | 主题 |
| --- | --- |
| [docs/pbr-from-zero.html](docs/pbr-from-zero.html) | 从零讲 PBR：辐射度、BRDF、能量守恒 |
| [docs/pbr-cook-torrance-ggx.html](docs/pbr-cook-torrance-ggx.html) | Cook-Torrance 与 GGX 的推导与实现 |
| [docs/pbr-pipeline-implementation.html](docs/pbr-pipeline-implementation.html) | PBR 在本项目管线中的落地 |
| [docs/anti-aliasing-explained.html](docs/anti-aliasing-explained.html) | 抗锯齿与 TAA/TSR 差异 |
| [docs/precision-atmosphere-clouds.html](docs/precision-atmosphere-clouds.html) | df64 精度、大气与云 |
| [docs/snow-interaction-explained.html](docs/snow-interaction-explained.html) | 雪地生态与交互原理 |
| [docs/data-layout-comparison.html](docs/data-layout-comparison.html) | 四种存储后端的数据布局 |
| [docs/amrex-explainer.html](docs/amrex-explainer.html) | AMReX 块结构自适应网格入门 |

## 原型边界

- 此项目输出渲染网格文件，并通过独立 CLI 测量地形碰撞；实时交互、截图与运镜在原生查看器中完成。
- 混合 LOD 用边界 SDF 插值并把细网格边界折线贴到粗网格轮廓，交错符号的鞍形面仍可能有缝隙。
- 碰撞覆盖以当前驻留块为准；超出加载范围的查询结果只代表当前数据。ShapeCast 固定朝向、细分有预算，返回 `Unresolved` 时应计为未判定。
- 刚体使用离散接触，速度过高或特征小于采样间距时可能穿透；CCD、编辑挖掘与原生 UE 集成不在本轮范围内。
- 云使用实时近似（低分辨率深度过滤、有限步数、多次散射经验补光），复杂多层云、快速移动与掠射角仍可能有误差。
- 64 点完整外层驻留的长时压力测试尚未通过，详见 [docs/optimization.md](docs/optimization.md)。

Marching Cubes 查表数据来自 VTK 9.3.1，许可见 [third_party/VTK-Copyright.txt](third_party/VTK-Copyright.txt)。

## 版权与许可声明

- **本仓库**：保留所有权利，**目前不能用于任何商业应用**；如需使用或申请授权，**必须联系 `liulikui@gmail.com`**。详见 [LICENSE](LICENSE)。
- **SIGGRAPH 2018 MANN 狼模型与神经网络权重**：`assets/mann_weights.bin`、`assets/wolf_mann*.glb` 及 [src/voxel_mann.cpp](src/voxel_mann.cpp) 的推理/控制移植源自爱丁堡大学 **AI4Animation**（He Zhang, Sebastian Starke, Taku Komura, Jun Saito, *"Mode-Adaptive Neural Networks for Quadruped Motion Control"*, SIGGRAPH 2018）。按上游版权要求，相关模型、预训练权重及动捕数据**仅限学术研究与教育用途，不可用于任何商业应用或商业再分发**（动捕数据遵循 CC BY-NC 4.0）；商业使用须另行向爱丁堡大学、论文原作者及原始 3D 模型版权方获取许可。详见 [third_party/MANN-NOTICE.txt](third_party/MANN-NOTICE.txt)。
