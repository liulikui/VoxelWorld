# 渲染管线：大世界坐标、延迟着色、体积云与时域重建

本文是原生查看器（`VoxelWorldViewer.exe`，DirectX 12）渲染实现的完整说明：坐标与精度、延迟着色与 HDR、CSM、大气与天空光、行星体积云、TAA 与云时域重建，以及渲染设置面板的全部参数。

> 想先看效果，请回到 [README](../README.md)。性能采集与硬件指标见 [performance.md](performance.md)。

## 大世界坐标与大气

CPU 的 `Vec`、相机、网格顶点、变换、LOD 和碰撞查询均使用 double；Bullet 源码也以 `BT_USE_DOUBLE_PRECISION` 编译。使用 `VOXEL_SYSTEM_BULLET=ON` 时，必须提供以同一宏编译的双精度 SDK。体素存储中的 float 是局部有符号距离值，不承载世界坐标。

原生 GPU 上传边界将 double 拆成 `hi=float(value)`、`lo=float(value-double(hi))`。顶点着色器用 df64 先减去摄像机高低位，再转为 float 做相机相对空间投影，参考 [UE Large World Coordinates 的 DoubleFloat 和 translated world space](https://dev.epicgames.com/documentation/en-us/unreal-engine/large-world-coordinates-rendering-in-unreal-engine-5)。地形、刚体、标记和窗口线框共用此链路。深度使用 reverse Z，避免地球尺度远平面压缩近处深度精度。

`src/shaders/df64.hlsli` 实现 Andrew Thall《Extended-Precision Floating-Point Numbers for GPU Computation》的 Two-Sum、Fast-Two-Sum、4097 Split、Two-Product，以及 df64 加减乘除、校正平方根。所有误差变换使用 HLSL `precise`，编译启用 IEEE strictness，避免乘加融合或重排破坏误差项。采用论文的双 float 分支（约 48 位有效数字、float 指数范围），没有实现四 float 的完整 qf128 数学库，也不依赖硬件 FP64。

`src/shaders/atmosphere.hlsl` 用 df64 求大气射线区间和起点高度，然后沿局部射线求半径平方差，由 `(r² - R²) / (r + R)` 求各积分点的高度。大气默认厚度为 100 公里，采用 Rayleigh/Mie 单次散射、太阳遮挡、视线消光和地形空气透视。每条视线使用 16 个积分样本，每个样本使用 6 个太阳光路径样本。相机与星心先在 CPU double 中相减再拆分，支持带巨大公共平移的行星场景。 [大气散射的相函数和积分关系](https://ebruneton.github.io/precomputed_atmospheric_scattering/atmosphere/functions.glsl)

体素场使用八叉树叶节点覆盖整个星球的包围立方体，当前边界为 ±8,388,608 米，边长 16,777,216 米。每个 Invoker 和摄像机细分同一棵树，重叠区域保留最细层。默认 LOD0 采样间距为 **1 米**，可选 0.0625 / 0.125 / 0.25 / 0.5 / 1 / 2 米。全局模式每个采样块固定每边 32 个单元，LOD 每增一级，采样间隔和块边长同时翻倍；相邻块保持 2:1 接缝。纯空气或实心区域通过保守的地形梯度界限认证后保留粗节点，块内常量场和单元行掩码也使用常量存储。

相邻叶节点在面、边、角保持 2:1 采样间距平衡，边界场值从粗层一致插值，细网格边界贴合对应粗 Marching Cubes 单元的轮廓。四种后端都从这些叶节点生成网格，粗层同样参与地形查询与碰撞。原生查看器默认启用此全局分层覆盖；CLI 使用 `--global` 启用，未指定时保留局部窗口基准模式。`--global --obj` 导出的全部三角形均来自体素场，不再附加远景球网格。天空着色器只负责大气，不再绘制或写入替代地面的解析球面；线框模式先写实体网格深度，避免背面线条穿透。地形起伏、撞击坑和 Invoker 移动仍保持原来的米级空间尺度。

Release 验证命令如下。`voxel_gpu_precision` 默认在 WARP 上运行相同的发布版 HLSL，也可用 `--hardware` 验证实际显卡。

```powershell
ctest --test-dir build-windows-native -C Release --output-on-failure
.\build-windows-native\Release\voxel_gpu_precision.exe --hardware
.\build-windows-native\Release\VoxelWorldViewer.exe --capture-dir results-earth-captures
.\build-windows-native\Release\VoxelWorldViewer.exe --warp --capture-dir results-earth-warp
```

GPU 测试包含 166 组数据，覆盖 df64 运算、毫米高度、地平线和云层球壳求交、球面风往返、跨相机云密度采样、轨道距离、10⁹/10¹² 米绝对坐标的相对消减，以及大气输出有限性和透射率范围。CPU 测试包含正负百万米坐标的射线、形状扫掠和刚体静止接触。截图验证覆盖四种后端的轨道、地表、高空地平线、线框与 LOD 窗口，另生成公共平移 `(10¹², -10¹², 10¹²)` 米前后的两张对照图。用 `python scripts/validate-render-captures.py results-earth-captures` 检查对照图。另有全局体积覆盖、32 个方向的远处地形查询、2:1 平衡、粗细块字段连续性，以及摄像机跨半球时的后台替换验证。大气采用单次散射，远处地形按粗层采样。

## 延迟着色、HDR 与 CSM

DX12 地形顶点按空间分组缓存到 GPU。主视图和每级阴影各自剔除落在绘制范围外的分组。

原生查看器的 RGBA8 G-buffer 保存地形高度、坡度与坑缘材质权重、其他物体的线性材质颜色及材质标记。RGBA16F G-buffer 保存世界法线与粗糙度，RGBA32F 保存前帧屏幕位置、前帧视图深度和材质标记，另有可读取的 D32 反向深度和 R32_UINT 三角形标识。独立材质阶段写入两张 RGBA16F 颜色、法线/粗糙度缓冲，可选择直接求值或按需图集。全屏光照阶段从深度重建相机相对位置，计算方向光、环境光、镜面高光、级联阴影和大气空气透视。天空和调试线框也在线性 HDR 空间合成，经过 TAA 后统一处理曝光、ACES filmic 近似曲线和 sRGB 输出转换。场景颜色使用 `R16G16B16A16_FLOAT`，可以保留大于 1 的亮度；当前显示输出为色调映射后的 sRGB/SDR。[HDR 渲染参考](https://github.com/microsoft/DirectXTK12/wiki/Using-HDR-rendering) · [色调映射曲线来源](https://knarkowicz.wordpress.com/2016/01/06/aces-filmic-tone-mapping-curve/)

地形着色使用程序化海拔与其梯度生成的平滑法线。随着网格采样间距和每像素覆盖面积增大，细节逐步过渡到星球径向法线和基准颜色。远景大气光程也平滑过渡到参考球面深度。截图验证在关闭大气和阴影的轨道画面中检查环纹及块边界。

CSM 使用四张深度图，默认每张 1024×1024。视锥分割先按对数与均匀混合，再用近景范围约束：默认最近一级最多覆盖 64 米视深，其余级联的范围上限逐级扩展到最远阴影距离。这样不会因为公里级远景把人类尺寸物体的近景投影压缩到几个纹素；改变近景范围不会缩短最远覆盖。当相机近裁剪面已经很远时，近级范围会相应放宽，以保持级联有效。CPU 使用 double 拟合包围球并在星球坐标系内对齐阴影纹素，GPU 继续在相机相对坐标系计算阴影。接收面使用法线偏移，3×3 PCF 过滤阴影边界，级联末尾 10% 混合到下一层。默认阴影距离随相机高度在 10–200 公里之间调整，末级向无阴影光照渐变，轨道视角超出局部阴影距离时关闭局部 CSM。[CSM 参考](https://learn.microsoft.com/en-us/windows/win32/dxtecharts/cascaded-shadow-maps)

`Shadows [J]` 或 J 切换阴影，`[` / `]` 每次降低／提高 0.5 EV。命令行 `--exposure EV` 接受 -10 到 10，默认 0；`--no-shadows` 关闭 CSM。例：

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --exposure -0.5
.\build-windows-native\dist\VoxelWorldViewer.exe --no-shadows
```

`--capture-dir` 在可用时启用 D3D12 调试层，并采集阴影开关、三档分辨率、曝光 +1 EV、色调映射、大气调整与窗口缩放的固定场景。`.pipeline.txt` 记录 G-buffer 有效像素数、HDR 浮点最大值、阴影贴图实际分辨率和四个级联的深度像素数。`python scripts/validate-render-captures.py DIRECTORY` 检查画面对照和缓冲报告。GPU 数值测试还对照 CPU 检查曝光与色调映射结果。

`--capture-shadows DIRECTORY` 专门检查人类尺寸阴影：使用 1×1×2 米的方盒、胶囊和 Invoker 标记，保存 1024² / 2048² / 4096² 下旧分割范围、64 米近级范围及关闭阴影的对照，并包含当前地形实景、TAA 和 10¹² 米公共平移，共 15 张图。`python scripts/validate-shadow-captures.py DIRECTORY` 检查接收面投影对比度、滤波边缘随分辨率收窄、TAA 保留和公共平移一致性；报告同时记录每级实际最远视深和米/纹素。可用以下命令复测，`--warp` 可切换到软件 GPU：

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --capture-shadows results-shadow-human --terrain mars --lod0-range 32
python scripts/validate-shadow-captures.py results-shadow-human
```

2026-11-27 硬件 GPU 对照中，相同的 2048² 深度图、0.05 米近裁剪面和约 10 公里最远阴影覆盖下，最近一级从约 377 米缩到 64 米，每纹素从约 0.553 米降到 0.094 米。人类尺寸物体的接收面投影恢复，TAA 累积后仍保留；阴影图数量与显存预算不变。10¹² 米公共平移的画面对照只有 6 个边缘像素差异超过 3/255，整图每像素最大通道差的均值为 0.000711/255；验证允许少量未抗锯齿边缘的亚像素差异，并检查平坦区域和整体漂移。

## 行星体积云原型

默认开启球面体积云，工具栏 `Clouds [V]` 或 `V` 切换。自由摄像机可以从轨道连续飞到云下、云上和云内。`Render settings...` 中可调整云底高度、厚度、天气覆盖、消光强度、天气区尺度、云团尺度、风速及 32 / 64 / 96 步质量。

云场采用分层尺度。默认 1,400 公里级的连续球面天气分布决定云区与晴空，45 公里级的三维场塑造云团。约 1.4 km、370 m、155 m 的 Worley 频带只修改边缘的部分密度，扣除噪声均值后逐级衰减。每点按半分辨率像素的投影宽度和射线步长选择连续 mip，近处缩小采样点抖动幅度。天气、主体和细节使用统一的行星空间球面切向风，云历史按同一旋转回溯到前帧。

GPU 使用 df64 求视线球壳区间及积分锚点，保留空心云层的两个交段。太阳光也按壳内有效区间累积消光，逐点查询天气和云密度。每个连续路径在着色点附近密集采样，随后沿阳光方向扩大步长和过滤足迹，并在光学深度足够大时提前结束。云先以半分辨率计算 Beer–Lambert 消光、前后向散射和经验多次散射补光，再经独立时域重建和深度感知上采样合成到线性 HDR。地形接收低频天气阴影，前景不透明物体遮挡云。64³ RGBA 噪声含完整 mip，约 1.14 MiB。

每个云采样点到相机的距离决定局部云体权重，45 km 以内使用完整细节，45–145 km 逐步交接到轨道用天气场。中近景的云核、云顶高度和边缘卷曲来自不同尺度的风动三维密度场。穿云时，视线短距离内处于云缘的积分区间细分为两次密度采样，太阳光仍按同一密度场计算消光。默认的二相采样在近处逐步补齐射线格，快速移动时降低射线抖动和过时历史的权重。近距离时域重投影缩小深度容差，半分辨率上采样也加强前景遮挡约束。`--capture-clouds` 增加中距离和贴着云缘运动的连帧对照。[Nubis Evolved](https://advances.realtimerendering.com/s2022/)

厚云壳在中距离增加积分区间数，并对较长区间合并两点密度，降低固定机位观察到的分层条纹。追加采样随壳层厚度、交段长度和距离变化。轨道镜头使用原有的步数与天气场。

Ecology 默认生成稀疏的积雨云单元，位置随种子与纬度变化，并随球面风平移。局部云体有向上的云塔、沿风向铺开的砧状云顶和较暗的云底。单元在约 126–171 km 的观察距离内淡出，轨道视图继续使用全局天气场。`--cloud-storm-strength` 或 Clouds 页的 `Cumulonimbus strength` 调整强度。`--capture-cloud-storm` 输出云塔、砧顶、入云和轨道上的同镜头开关对照。[NOAA 积雨云构造](https://www.nssl.noaa.gov/education/svrwx101/thunderstorms/)

深对流云在较低纬度按种子生成，其云底至云顶的标称高度差为 15.1–19.2 km。多个上冲塔与随风展开的冰晶砧顶共用现有云体积分及光学缓存。可在 Clouds 页关闭 **Deep convective clouds**，命令行等价选项是 `--no-tall-clouds`。`--capture-cloud-forms` 会抓取同机位开关对照。

Ecology 星球的树木和石头接入了全局模型体素场。Invoker 附近的生态瓦片生成确定性的实例 ID，由已发布的地形块决定碰撞体素何时驻留、使用哪一档 LOD。每种树共享 0.0625、0.125、0.25 m 三档模型局部体素，石头共享 0.03125、0.0625、0.125 m 三档，世界间隔随实例缩放。RayCast 与 ShapeCast 返回同一个实例 ID，`Hit::ecology` 区分生态实例和手动摆放的模型。树干与木质枝条参与碰撞，树叶用于渲染和鼠标选取。碎石簇内的石头共享该簇的实例 ID。Overview 显示树石碰撞实例数，Overview 和 Memory 都显示共享体素内存。

按 `C` 进入 Free 模式，然后左键单击树或石头，橙色轮廓会沿可见边缘高亮。`Esc` 清除选中，拖动鼠标仍控制视角。选取读取已绘制像素的实例 ID，因此会跟随风动和渲染 LOD，也遵循实际遮挡。`--capture-ecology-pick <输出目录> --terrain ecology` 可复测树和石头的选中、轮廓及取消选中。

低分辨率深度过滤和有限步数在复杂遮挡与掠射角仍有误差。多次散射、地面云影和大气耦合采用实时近似。[CIG 的轨道云报告](https://robertsspaceindustries.com/en/comm-link/transmission/18251-Star-Citizen-Monthly-Report-July-2021) · [Guerrilla 的天气与噪声建模](https://www.guerrilla-games.com/read/nubis-authoring-real-time-volumetric-cloudscapes-with-the-decima-engine)

命令行支持 `--clouds` / `--no-clouds`、`--cloud-base-km`、`--cloud-thickness-km`、`--cloud-coverage`、`--cloud-density`、`--cloud-weather-km`、`--cloud-formation-km`、`--cloud-wind-speed`、`--cloud-steps 32|64|96`。例如：

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain mars --exposure -1 --cloud-coverage 0.5 --cloud-weather-km 1400
.\build-windows-native\dist\VoxelWorldViewer.exe --capture-clouds results-clouds
python scripts/validate-cloud-captures.py results-clouds
```

`--capture-clouds` 生成共 18 个视图，包含轨道开关、零覆盖、零消光、两档采样质量、云下、地平线、云内、风、10¹² 米公共平移、前景遮挡、22 km 中距离与近距离穿云对照。截图附带云不透明度与 GPU 缓冲检查报告。穿云连帧开启 TAA，固定镜头和穿云参考帧关闭 TAA。

`Render settings... → Clouds` 中的 `Fine detail strength` 和 `Self-shadow strength` 默认均为 1，可设为 0 做对照。命令行分别是 `--cloud-detail` 和 `--cloud-self-shadow`。以下命令播放约 16 秒轨道往返航线，或者冻结风和曝光生成逐帧对照及 D3D12 GPU 时间戳。验证脚本依赖 NumPy。

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain mars --exposure -1 --replay-cloud-flight
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain mars --exposure -1 --capture-cloud-flight results-cloud-flight
python scripts/validate-cloud-flight.py results-cloud-flight
```

回放记录五种配置各 209 帧。GPU 时间分为云积分和云重建，后者包含无效历史触发的补采样。对照固定轨道和云内镜头，以及同路线的全采样结果检测时序噪点。两组太阳方向截图验证自阴影改变光照且保持不透明度。原始数据保存在输出目录的 `cloud-flight.csv`，指标汇总在 `cloud-flight-metrics.json`。

### 局部云海形态

局部云海可同时出现砧顶塔云、双塔、弧形云列和浅层积云簇。部分大云团附近会生成一到两簇低层伴生云，在约 55–92 km 的距离内淡出。掠过近处的云缘时，积分区间向相机侧加密，对半透明区间补采两点，并按像素和积分步长过滤密度。用 `--capture-cloud-forms <目录>` 抓取四类轮廓、混合云海与连续穿云的关键帧。

### 行星级云海与天气种子

Classic、Mars Craters、Volcanic Highlands 和 Ecology 有各自的天气分布。加载或切换星球时，后台线程生成一张球面天气立方体纹理，记录大范围云带、云顶发展、缺口与密度。轨道、近处的体积云和云影读取同一张图。视距加大时逐步滤掉小尺度结构。

云海默认使用当前星球的种子。用 `--cloud-seed 123` 可以独立重现一个天气布局，也可以用 `--cloud-seed random` 每次启动随机生成。Rendering 页显示实际使用的种子。Clouds 页的 **Large cloud systems** 控制大范围云海的强度，对应启动参数 `--cloud-sea-strength 0.0–1.0`。

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --terrain ecology --cloud-seed random
.\build-windows-native\Release\VoxelWorldViewer.exe --terrain ecology --cloud-seed 42 --capture-cloud-seas results-cloud-seas --clipmap off --invokers 1 --no-vsync
```

## 天空光与渲染调试

UE 的 Sky Light 根据捕获的远景或指定的立方体贴图提供漫反射环境照明和镜面反射。VoxelWorld 的天空光使用当前大气的散射系数、海拔、太阳高度和局部径向计算低频天空照度，并按材质粗糙度估算天空反射。可用 **Ctrl+Y**、Atmosphere 页的 **Sky Light** 或 `--sky-light` / `--no-sky-light` 对比。默认关闭，开启时需要大气开启。[Epic Sky Light 文档](https://dev.epicgames.com/documentation/unreal-engine/sky-lights-in-unreal-engine)

**Ctrl+G** 循环渲染调试模式，**Ctrl+O** 切换 Overdraw。也可在 **Render settings → HDR → Render debug** 中直接选取。

| `--render-debug` 参数 | 输出 |
|---|---|
| `off` | 正常渲染 |
| `gbuffer` | 左上材质底色、右上世界法线、左下粗糙度、右下对数视深 |
| `albedo` / `normal` / `roughness` / `depth` | 分别显示单个通道 |
| `velocity` | 屏幕空间位移，紫色表示缺少上一帧位置 |
| `material-id` / `primitive-id` | 伪彩色材质标签和几何像素 ID |
| `overdraw` | 每像素片元数，蓝 1、青 3、绿 8、黄 23、红 64 以上 |
| `cloud-steps` | 半分辨率主射线采样次数，青约 3、绿约 15、黄约 63、红 255 以上 |

Overdraw 重绘已通过剔除的地形、模型、刚体和生态实例，累计通过 LOD 淡入淡出裁切的片元。计数时关闭深度测试，显示被挡住的几何可能造成的覆盖热区。云的光线积分开销用 `cloud-steps` 查看。

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --terrain ecology --sky-light --render-debug gbuffer
.\build-windows-native\Release\VoxelWorldViewer.exe --terrain ecology --render-debug overdraw
.\build-windows-native\Release\VoxelWorldViewer.exe --terrain ecology --capture-render-debug results-render-debug --no-clouds
```

## TAA 与体积云时域重建

默认开启 TAA，流程为 G-buffer → 地表材质/可选图集 → 云积分与云时域重建 → 延迟 HDR 光照 → 场景 TAA → 输出锐化、曝光与色调映射。投影采用 Halton(2,3) 亚像素抖动，可选择 8 / 16 / 32 帧周期，默认 16 帧、1 像素范围。场景历史在未曝光的线性 HDR 空间累积，使用深度和材质拒绝、YCoCg 邻域与方差裁剪、亮度加权混合，以及随运动降低的历史权重。锐化仅作用于最终输出，不反馈到历史。

场景 TAA 的输出与历史统一保存在不抖动的像素网格上：用当前投影偏移重建抖动后的 HDR 输入，再从运动数据中扣除上一帧投影偏移，并补偿选中深度样本的亚像素位置。天空也使用同一套坐标约定。直接把抖动后的栅格颜色输出到固定屏幕，会使整个画面跟随 Halton 序列高频晃动，即使历史重投影本身是正确的。这里保留投影抖动的抗锯齿采样作用，在重建阶段去掉它对最终画面位置的影响。

地形重投影使用前后帧相机基向量和 CPU double 计算后拆分的行星相对位移，避免把巨大世界坐标转成 float。刚体和 Invoker 标记通过稳定标识及顶点序号保存上一帧位置，包含自身平移与旋转；新增物体或拓扑变化不会继承无效运动。天空使用方向重投影，调试线框作为高响应覆盖层。切换场景、修改渲染参数、窗口缩放、相机瞬移或大角度转向都会清空历史；正常地形流式发布通过逐像素深度与材质检查处理。

云具有独立的半分辨率双缓冲历史，按贡献加权平均深度重投影，并补偿局部云形的风位移。采样方式可选全采样、二相棋盘格（每帧约 1/2 像素）或四相 2×2（约 1/4 像素），默认二相。相位在周期之间轮换，避免长期只使用 Halton 序列的一个子集；积分点随机偏移随时间变化，由历史累积降低条带和噪声。历史越界、遮挡变化、无可用邻域或冷启动时，缺失像素当帧补做完整射线积分。关闭 TAA 或云时域重建会自动回到全采样，并关闭云射线的时间抖动。最终场景 TAA 根据云不透明度降低二次累积，减少与地面运动不同的云拖影。

稀疏云只对当帧真正积分过的像素做当前邻域裁剪。未采样像素保留通过深度、遮挡及风重投影检查的自身历史，避免把四相模式下仅有一个有效邻居的退化裁剪框当成当前像素颜色，导致云图案随相位跳动。无效历史仍即时补采样。

参考：[Karis 的 High Quality Temporal Supersampling](https://www.advances.realtimerendering.com/s2014/index.html)、[Salvi 的 Temporal Supersampling 与方差裁剪](https://developer.download.nvidia.com/gameworks/events/GDC2016/msalvi_temporal_supersampling.pdf)。当前云重投影用单一平均深度近似整个体积，复杂多层云、快速移动与掠射角仍可能有误差。提高历史权重可降低闪烁，也可能增加残影；降低历史权重、提高 Motion response 可以提高运动响应。TAA 对极细特征可能产生软化，可调整裁剪、历史和输出锐化。

TAA 的运动目标和场景历史合计约为每个全分辨率像素 48 字节，云历史约为 12 字节，总计在 1920×1080 下约 119 MiB（不含资源对齐、原有 G-buffer 和云原始目标）。这些资源随窗口尺寸预分配；关闭时域过滤会跳过相关渲染与棋盘格流程，但保留分配。

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --taa --taa-samples 16 --taa-history 0.9 --taa-sharpen 0.15 --cloud-sampling checkerboard
.\build-windows-native\dist\VoxelWorldViewer.exe --cloud-sampling quarter --cloud-history 0.92 --cloud-ray-jitter 0.85
.\build-windows-native\dist\VoxelWorldViewer.exe --no-taa
.\build-windows-native\dist\VoxelWorldViewer.exe --capture-temporal results-temporal
python scripts/validate-temporal-captures.py results-temporal
.\build-windows-native\dist\VoxelWorldViewer.exe --warp --capture-temporal results-temporal-warp
python scripts/validate-temporal-captures.py results-temporal-warp
```

`--capture-temporal` 生成 36 个视图及 GPU 报告。它用 16 个独立抖动样本的线性 HDR 均值验证静态边缘误差，检查移动刚体的运动数据与色彩拖影、平移视角、相机切换、窗口缩放、10¹² 米公共平移、云采样档位、关闭／重启 TAA、前景遮挡出现和移除后的补采样，以及风驱动重投影。测试也输出中央 256² 像素的原始与累积 HDR 数据，避免仅凭色调映射后的截图判断抗锯齿。修正输出网格后，专项场景边缘 RMSE 约降低 63%，移动目标未检测到长色彩拖影，公共平移基准逐像素一致。轨道测试充分预热后，二相与四相云的主射线积分步数约为全采样的 50% 和 26%；这衡量主射线工作量，不等同于整个渲染器的耗时或帧率倍率。GPU 精度测试还编译发布版的图形、材质和图集计算着色器入口。

连续帧稳定性使用另一组固定机位、冻结模拟时间的场景验证。每组预热 64 帧，再采集 32 帧，覆盖无云轨道、全／二相云轨道、二相／四相云地平线，以及关闭投影抖动或云积分抖动的对照组。脚本检查历史连续有效、GPU 数值有限性和画面亮度的帧间二阶差分 RMS，避免单张截图通过但连续画面抖动。相对修复前的同机位结果，无云场景高频变化从 6.020 降到 0.229（约减少 96%），默认二相云轨道从 6.266 降到 0.788（约减少 87%），四相云地平线从 0.772 降到 0.140（约减少 82%）；数值单位为 8 位显示亮度级，属于这些固定测试场景的结果。

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --capture-stability results-stability
python scripts/validate-temporal-stability.py results-stability
.\build-windows-native\dist\VoxelWorldViewer.exe --warp --capture-stability results-stability-warp
python scripts/validate-temporal-stability.py results-stability-warp
# 可选：与保留的修复前连续帧目录比较
python scripts/validate-temporal-stability.py results-stability --baseline results-stability-before
```

## 渲染设置

工具栏 **`Render settings...`** 打开包含 **CSM / Atmosphere / Clouds / TAA / HDR / Terrain** 六个 tab 页的设置窗口。切换页签保留尚未应用的输入；点击 `Apply` 验证全部页面、应用到当前场景并清空时域历史，`Defaults` 恢复各页初始参数，`Cancel` 放弃本次编辑。`J`、`H`、`V` 和 `[` / `]` 继续快速切换阴影、大气、云和曝光。

| 分组 | 可调参数 |
| --- | --- |
| CSM | 开关、每级 Shadow Map 分辨率（1024² / 2048² / 4096²）、距离上限、近级范围（默认 64 米）、对数分割权重、法线和深度偏移倍率 |
| 大气 | 开关、厚度、Rayleigh / Mie 各自的尺度高度与散射强度、Mie 各向异性 |
| 体积云 | 开关、云底、厚度、覆盖、消光、天气与云团尺度、风速、细节与自阴影强度、采样质量、时域重建开关、全／二相／四相采样、历史权重、深度拒绝、射线抖动 |
| TAA | 开关、8 / 16 / 32 帧抖动周期、历史权重、抖动范围、方差裁剪 gamma、深度拒绝、运动响应、输出锐化、相机切换的距离与角度阈值 |
| HDR | 曝光（−10 到 +10 EV）和色调映射（ACES、Reinhard、线性裁剪） |
| Terrain | 材质方式、图集算法/分辨率、细节周期、法线/对比、mip、方差补偿和着色比例 |

`Thickness (km)` 同时调整大气外边界和密度曲线的垂直尺度。Rayleigh 与 Mie 的尺度高度按 100 公里厚度填写，运行时随厚度等比缩放。例如默认 Rayleigh 尺度高度为 8 公里，厚度调到 200 公里时对应的实际尺度高度为 16 公里。轨道截图验证固定机位，只切换 100 公里与 300 公里厚度，检查外缘光晕的变化。

四张 D32 阴影贴图的显存用量分别约为 16、64、256 MiB。切换分辨率时会重建阴影资源。HDR 场景仍通过色调映射输出到 sRGB/SDR 交换链。

命令行可用 `--shadow-resolution`、`--shadow-distance-km`、`--shadow-near-distance-m`（4–4096 米，默认 64）、`--shadow-split-blend`、`--shadow-normal-bias`、`--shadow-depth-bias` 设置 CSM。设置页的 `Near cascade range (m)` 调小会提高近级的空间分辨率，调大可延长近级覆盖；最远距离仍由距离上限控制。大气对应 `--atmosphere-height-km`、`--rayleigh-height-km`、`--mie-height-km`、`--rayleigh-strength`、`--mie-strength`、`--mie-anisotropy` 和 `--no-atmosphere`。HDR 使用 `--exposure` 和 `--tone-map aces|reinhard|linear`。

TAA 使用 `--taa` / `--no-taa`、`--taa-samples 8|16|32`、`--taa-history`、`--taa-jitter`、`--taa-variance`、`--taa-depth-threshold`、`--taa-motion-response`、`--taa-sharpen`、`--taa-cut-distance-km`、`--taa-cut-angle`。云时域参数为 `--cloud-temporal` / `--no-cloud-temporal`、`--cloud-sampling full|checkerboard|quarter`、`--cloud-history`、`--cloud-depth-threshold`、`--cloud-ray-jitter`。

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --shadow-resolution 2048 --shadow-distance-km 80 --atmosphere-height-km 80 --exposure -0.5 --tone-map reinhard
```
