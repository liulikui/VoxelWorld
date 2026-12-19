# 命令行参考

三个可执行文件的全部启动参数。参数名后面的 `on|off`、`a|b` 是可选值；未标注默认值的项目以查看器界面/设置页的初始值为准。

- `VoxelWorldViewer.exe`：DirectX 12 原生查看器，交互、截图采集、离线运镜都走它。
- `voxel_world.exe`：无窗口 CLI，用于基准、OBJ 导出和碰撞测量。
- `VoxelModelViewer.exe`：模型体素查看器。

> 参数作用的实现说明分散在 [rendering.md](rendering.md)、[terrain-and-lod.md](terrain-and-lod.md)、[materials.md](materials.md)、[ecology.md](ecology.md)、[models-and-navigation.md](models-and-navigation.md)、[optimization.md](optimization.md)。

## 场景与地形

| 参数 | 说明 |
| --- | --- |
| `--terrain classic\|mars\|volcanic\|ecology` | 选择星球预设，默认 `classic` |
| `--seed N` | 地形种子，决定起伏、撞击坑、天气与群落分布 |
| `--scheme mesh\|grid\|dag\|vdb` | 切换存储后端：Mesh BVH / 体素字段 / HashDAG / OpenVDB |
| `--morton` | Grid 后端使用 4×4×4 块内 Morton 排布 |
| `--clipmap on\|off` | 3D Clipmap 与自适应 HashDAG 切换，默认开启 |
| `--voxel-density M`（别名 `--density`） | LOD0 采样间隔（米），0.0625–2，默认 `1` |
| `--lod0-range N` | LOD0 每边单元数，32–4,194,304 的 2 的幂，默认 `128` |
| `--sdf-threads N` | SDF 构建线程数，`0`/省略时取可用逻辑线程的 75%，上限 16 |
| `--global` | CLI 导出/全局模式，覆盖整颗星球而非局部窗口 |

## 大气、天空光与色调映射

| 参数 | 说明 |
| --- | --- |
| `--atmosphere-height-km` | 大气厚度，默认 `100`（Mars 预设 300） |
| `--rayleigh-height-km` / `--rayleigh-strength` | Rayleigh 尺度高度与散射强度 |
| `--mie-height-km` / `--mie-strength` / `--mie-anisotropy` | Mie 尺度高度、强度与各向异性 |
| `--no-atmosphere` | 关闭大气散射与地形空气透视 |
| `--sky-light` / `--no-sky-light` | 天空光，默认关闭；需要大气开启 |
| `--exposure EV` | 曝光 −10…+10，默认 `0` |
| `--tone-map aces\|reinhard\|linear` | 色调映射曲线，默认 `aces` |

## CSM 级联阴影

| 参数 | 说明 |
| --- | --- |
| `--shadow-resolution N` | 每级阴影图分辨率 1024/2048/4096，默认 `1024`（Ecology 默认 4096） |
| `--shadow-distance-km` | 最远阴影距离；未指定时随相机高度在 10–200 km 自适应 |
| `--shadow-near-distance-m` | 最近一级覆盖视深，4–4096 米，默认 `64` |
| `--shadow-split-blend` | 对数/均匀混合分割权重 |
| `--shadow-normal-bias` / `--shadow-depth-bias` | 法线与深度偏移倍率 |
| `--no-shadows` | 关闭 CSM |

## 行星体积云

| 参数 | 说明 |
| --- | --- |
| `--clouds` / `--no-clouds` | 体积云开关，默认开启 |
| `--cloud-base-km` / `--cloud-thickness-km` | 云底高度与云层厚度 |
| `--cloud-coverage` | 天气覆盖率 0–1 |
| `--cloud-density` | 消光强度 |
| `--cloud-weather-km` / `--cloud-formation-km` | 天气区尺度与云团尺度（公里） |
| `--cloud-wind-speed` | 球面切向风速 |
| `--cloud-steps 32\|64\|96` | 采样质量，默认 `64` |
| `--cloud-detail` / `--cloud-self-shadow` | 边缘细节强度、自阴影强度，默认 1 |
| `--cloud-storm-strength` | 积雨云单元强度 |
| `--no-tall-clouds` | 关闭深对流云 |
| `--cloud-seed N\|random` | 云海天气布局种子，默认跟随星球种子 |
| `--cloud-sea-strength 0–1` | 大范围云海强度 |

## TAA 与云时域重建

| 参数 | 说明 |
| --- | --- |
| `--taa` / `--no-taa` | 场景 TAA，默认开启 |
| `--taa-samples 8\|16\|32` | Halton 抖动周期，默认 `16` |
| `--taa-history` / `--taa-jitter` | 历史权重、抖动范围（像素） |
| `--taa-variance` / `--taa-depth-threshold` | 方差裁剪 gamma、深度拒绝阈值 |
| `--taa-motion-response` / `--taa-sharpen` | 运动响应、输出锐化 |
| `--taa-cut-distance-km` / `--taa-cut-angle` | 相机切换清历史的距离/角度阈值 |
| `--cloud-temporal` / `--no-cloud-temporal` | 云独立时域重建，默认开启 |
| `--cloud-sampling full\|checkerboard\|quarter` | 全采样 / 二相棋盘格 / 四相 2×2，默认 `checkerboard` |
| `--cloud-history` / `--cloud-depth-threshold` / `--cloud-ray-jitter` | 云历史权重、深度拒绝、射线抖动 |

## 地表材质、图集与涂刷

| 参数 | 说明 |
| --- | --- |
| `--terrain-material legacy\|triplanar\|biplanar\|stochastic\|solid` | 材质求值方式，默认 `biplanar` |
| `--material-atlas off\|grid\|fastatlas\|tabi` | 着色路径：直接求值 / 逐帧图集 / FastAtlas (2025) / TABI (2026) |
| `--material-atlas-resolution N` | 图集分辨率 1024/2048/4096 |
| `--material-shading-rate` | 图集着色比例（0–1） |
| `--material-period-m` / `--material-normal` / `--material-contrast` | 细节周期、法线强度、颜色对比 |
| `--material-lod-bias` / `--material-variance` | mip 偏移、梯度方差补偿 |
| `--surface` / `--no-surface` | 分层表面管线开关 |
| `--surface-layers` / `--no-surface-layers` | 分层着色开关 |
| `--surface-layer-limit 1\|2\|4` | 材质交界保留层数，默认 2 |
| `--surface-height-blend` / `--no-surface-height-blend` | 高度图参与材质交界 |
| `--surface-macro` / `--no-surface-macro` / `--surface-macro-strength` | 宏观斑块及其强度 |
| `--surface-macro-scale-m` | 材质斑块周期，默认 48 米 |
| `--surface-lod` / `--no-surface-lod` | 屏幕足迹细节淡出 |
| `--surface-lod-start` / `--surface-lod-end` | 淡出起止（周期/像素），默认 0.08 → 0.65 |
| `--surface-detiling periodic\|random\|histogram\|off` | 铺贴去重复方式 |
| `--surface-height-width` | 高度图过渡宽度 |
| `--surface-paint-layer 0–3` / `--surface-brush-radius-m` | P 键涂刷的材质层与半径 |

## 相机与 Invoker

| 参数 | 说明 |
| --- | --- |
| `--invokers N` | Invoker 数量 1–10000，默认 `2` |
| `--invoker-cruise area\|great-circle` | 区域往返巡航 / 大圆巡航 |
| `--invoker-cruise-speed` | 巡航速度，默认 1.5 m/s |
| `--invoker-return-speed` | 脱控归航速度，默认 3 m/s |
| `--invoker-control-speed` | 受控基础速度，默认 4.5 m/s |
| `--invoker-patrol-radius-m` | 区域巡航半径，默认 1792 米 |
| `--free-camera-ground` / `--no-free-camera-ground` | 自由相机地表防穿入，默认开启 |
| `--free-camera-surface` / `--no-free-camera-surface` | 自由相机星球表面模式，默认关闭 |
| `--camera-clearance-m` | 防穿入最小间距，默认 0.3 米（0.05–100） |

## 生态与积雪

| 参数 | 说明 |
| --- | --- |
| `--no-ecology-objects` | 关闭生态实例，仅保留地形与材质 |
| `--no-ecology-wind` | 关闭草浪与树石风动 |
| `--no-ecology-contact-shadows` | 关闭近处细叶接触阴影 |
| `--no-ecology-distance-shadows` | 关闭远景树冠代理阴影 |
| `--no-ecology-valley-fog` | 关闭峡谷谷雾 |
| `--snow-capture-location LAT LON` | 指定积雪采集地点（度） |

## 模型、场景与导航

| 参数 | 说明 |
| --- | --- |
| `--model-scene FILE.vmodels` | 加载模型实例场景 |
| `--model-spacing` / `--model-coarsest-spacing` | 模型局部体素最细/最粗间隔，默认 0.0625 / 0.25 米 |
| `--nav-from X Y Z` / `--nav-to X Y Z` | 区域寻路起终点（世界坐标，米） |

## 离线运镜与回放

| 参数 | 说明 |
| --- | --- |
| `--export-flight DIR` | 导出 PNG 序列 |
| `--flight-route forest\|alpine\|cloud` | 运镜航线 |
| `--flight-resolution WxH` | 导出分辨率，独立于窗口 |
| `--flight-fps` / `--flight-seconds` | 帧率与时长 |
| `--flight-trajectory CSV` | 复用已导出的相机轨迹做同机位对照 |
| `--replay-cloud-flight` | 播放约 16 秒轨道往返云层航线 |

## 采集与验证入口

所有 `--capture-*` 都接收一个输出目录，多数配套 `python scripts/validate-*.py`。

| 参数 | 输出 |
| --- | --- |
| `--capture-dir` | 基础渲染对照（阴影、曝光、色调映射、大气、缩放）+ `.pipeline.txt` |
| `--capture-shadows` | 人类尺寸阴影 15 张对照 |
| `--capture-clouds` / `--capture-cloud-flight` / `--capture-cloud-forms` | 体积云 18 视图 / 209 帧回放 / 局部云海形态 |
| `--capture-cloud-seas` / `--capture-cloud-storm` / `--capture-cloud-grazing` | 行星云海 / 积雨云 / 相机贴地 36 对照 |
| `--capture-temporal` / `--capture-stability` | TAA 36 视图 / 连续帧稳定性 |
| `--capture-surfaces` / `--capture-materials` | 地表材质 96 场景 / 五材质×四路径 |
| `--capture-render-debug` | G-buffer、Overdraw 等调试视图 |
| `--capture-ecology` / `--capture-ecology-pick` / `--capture-meadow` | 五种地貌 / 树石拾取 / 草浪与接触阴影 |
| `--capture-alpine` / `-lookout` / `-native` / `-cliff` / `-flight` | 雪山峡谷、崖壁近景、飞行帧时间 |
| `--capture-snow` / `--capture-invoker-snow` / `--capture-live-snow` | 积雪压痕 / WARP 逐帧 / 真实体素地形细分 |
| `--capture-lod-ranges` / `--capture-clipmaps` / `--capture-clipmap-loading` | LOD 范围 / clipmap 加载 / 逐批发布 |
| `--capture-invokers` / `-invoker-stress` / `-invoker-contract` / `-invoker-moving-load` | Invoker 数量状态 / 完整压测 / 契约检查 / 边移动边加载 |
| `--lod0-only` | 只认证 LOD0 驻留的有界检查 |

## 呈现、调试与自测

| 参数 | 说明 |
| --- | --- |
| `--vsync` / `--no-vsync` | 垂直同步，默认开启 |
| `--warp` | 强制 Direct3D 12 WARP 软件渲染 |
| `--hardware` | 让 GPU 精度/图集测试使用真实显卡而非 WARP |
| `--render-debug off\|gbuffer\|albedo\|normal\|roughness\|depth\|velocity\|material-id\|primitive-id\|overdraw\|cloud-steps` | 渲染调试视图 |
| `--show-ranges` | 启动时显示 LOD/驻留范围线框 |
| `--self-test` / `--self-test-global` | 地形、拾取、ShapeCast、刚体与全星球覆盖自测 |

## voxel_world（无窗口 CLI）

| 参数 | 说明 |
| --- | --- |
| `--scheme mesh\|grid\|dag\|vdb\|all` | 后端；`all` 依次比较四种 |
| `--global` / `--clipmap` | 全局覆盖 / clipmap 驱动 |
| `--frames N` / `--warmup N` | 测量帧数与预热帧数 |
| `--queries N` / `--bodies N` | 每帧每类查询数、动态刚体数 |
| `--stream-every N` | 每 N 帧更新一次块覆盖，默认 6 |
| `--obj` | 额外导出 OBJ 渲染网格 |
| `--out DIR` | 输出目录（`summary.csv`、`frames.csv`、`streaming.csv` 等） |
| `--compare-terrain` | 同回放依次运行 Grid+Clipmap 与自适应 HashDAG |
| `--capsule-stress` | 胶囊 ShapeCast 压力测试 |
| `--resident-dag-moves` | 自适应 HashDAG 驻留移动测试 |
| `--seed` / `--voxel-density` / `--lod0-range` / `--morton` / `--sdf-threads` | 与查看器同义 |
| `--self-test` / `--self-test-global` | 同查看器 |

## VoxelModelViewer

| 参数 | 说明 |
| --- | --- |
| `OBJ 路径` | 位置参数，打开封闭 Wavefront OBJ（米，+Z 朝上） |
| `--model-spacing` / `--model-coarsest-spacing` | 模型局部体素最细/最粗间隔 |
| `--capture DIR` | 批量导出模型预览对照 |
