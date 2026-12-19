# 基准、验证与离线工具

无窗口 CLI 的测量口径、Invoker/LOD 压测入口、浏览器预览、胶囊 ShapeCast 压力测试。碰撞算法本身见 [collision.md](collision.md)，完整数值见 [BENCHMARK.md](../BENCHMARK.md) 与 [CAST_BENCHMARK.md](../CAST_BENCHMARK.md)。


## 验证脚本

| 脚本 | 作用 |
| --- | --- |
| `validate-render-captures.py` | 基础渲染对照、`.pipeline.txt`、公共平移前后比对 |
| `validate-shadow-captures.py` | 接收面投影对比度、滤波边缘随分辨率收窄、TAA 保留 |
| `validate-cloud-captures.py` | 云视图、不透明度与 GPU 缓冲检查 |
| `validate-cloud-flight.py` | 209 帧回放的云积分/重建时间与噪点 |
| `validate-cloud-grazing.py` | 贴地镜头 36 组对照，生成 `grazing-report.html` |
| `validate-temporal-captures.py` | TAA 静态边缘 RMSE、运动拖影、公共平移 |
| `validate-temporal-stability.py` | 连续帧二阶差分 RMS，可加 `--baseline` 对比修复前 |
| `validate-surface-captures.py` | 去重复、对比度、分层、涂刷与图集，生成 `surface-report.html` |
| `validate-material-captures.py` | 五材质×四路径的 `material-report.html` 滑块对照 |
| `validate-invoker-streaming.py` | 完整报告、逐点网格与碰撞、600 tick 全体移动 |
| `validate-lod-mesh.py` | 全星球多层网格的 LOD 结构检查 |
| `run-guarded.ps1` | 带内存/时长上限的保护性重放，超限返回 42 |
| `make-preview.py` | 由 OBJ 生成离线 `VoxelWorld.html` |
| `capture-nvidia.ps1` | 配合 Nsight Graphics 采集硬件吞吐率 |

## 对照图集

| 目录 | 内容 |
| --- | --- |
| [benchmarks/alpine-glaciation](benchmarks/alpine-glaciation) | 雪山刃脊、冰川与崖壁近景 |
| [benchmarks/alpine-detail](benchmarks/alpine-detail) | 岩块细节、草影、雪线飞行 |
| [benchmarks/cloud-forms](benchmarks/cloud-forms) | 砧顶塔云、双塔、云海与穿云 |
| [benchmarks/planet-cloud-seas](benchmarks/planet-cloud-seas) | 四个星球的轨道云海与种子对照 |
| [benchmarks/weathering-and-storms](benchmarks/weathering-and-storms) | 沟蚀、碎石坡、积雨云柱 |
| [benchmarks/foliage-lighting](benchmarks/foliage-lighting) | 森林与草地同机位光照、模型检查器 |
| [benchmarks/meadow-communities](benchmarks/meadow-communities) | 草甸群落、近地草穗 |
| [benchmarks/snowpack](benchmarks/snowpack) · [snow-edges](benchmarks/snow-edges) | 积雪厚度与雪槽边缘的前后对照 |
| [benchmarks/cloud-lighting-debug](benchmarks/cloud-lighting-debug) | 云光照、G-buffer、Overdraw、天空光 |
| [benchmarks/drainage-and-clouds](benchmarks/drainage-and-clouds) | 坡面比较、岩块细节、中距离云 |

## 浏览器预览

双击生成的 `VoxelWorld.html` 可离线查看同一份覆盖全星球的多层 Marching Cubes 网格。支持全星球、地表、Invoker 位置切换、LOD 着色和窗口线框。线框使用 OBJ 导出的窗口坐标，包括当时的摄像机 Invoker。此预览展示导出时的地形快照，实时碰撞、动态块更新和 df64 大气由原生查看器执行。预览保留 double 坐标，通过高低位顶点和相机相对消减显示，避免旧的 Int16 格式在地球尺度下溢出。

```bash
./build/voxel_world --scheme mesh --global --frames 1 --warmup 0 --bodies 0 --obj --out results-windows-preview
python scripts/make-preview.py results-windows-preview/mesh.obj results-windows-preview/VoxelWorld.html
python scripts/validate-lod-mesh.py results-windows-preview/mesh.obj
```

## Invoker、LOD 和测量

- `--invokers N` 控制回放的演员 Invoker 数量，默认两条不同路径，CLI 另加一条摄像机路径。全局模式按各源的距离范围从粗到细递归划分；多个源共用叶节点，相邻采样间距至多相差 2 倍。全局 LOD 块固定每边 32 个单元，LOD0 的默认块边长为 32 米，块边长和间隔随 LOD 逐级翻倍，直至全场回退。原生状态栏显示 LOD 0/1/2/3/4+ 块数。局部基准模式继续使用四个有限窗口。
- `--stream-every N` 指定多少帧更新一次块覆盖，默认每六帧。局部模式用固定大小的块更新进入和离开窗口的切片；全局模式只重选穿过变化切片的八叉树分支，并局部平衡。归属变动和接缝受影响的块在构建完成后一起发布。发布前继续使用旧树、碰撞块和线框。CLI 使用同步构建来测量完整更新成本。
- `--frames`、`--queries`、`--bodies`、`--seed` 和 `--warmup` 可调。默认每帧每类 12 次查询，48 个动态刚体，90 个测量帧。无窗口基准逐个运行四个独立物理世界，按同样的顺序重放输入。查询与物理步进串行执行，地形分块并行构建。查询只包含地形。
- `summary.csv` 包含四类查询的 P50/P95/P99、命中、未判定、与网格方案的分歧及共同命中的 TOI 差值。`vs_first_field_different` 逐条比较字段后端的状态、初始重叠和 TOI。`frames.csv` 包含各层块数、移动扫描和构建阶段。`streaming.csv` 分开统计有块变更、无块变更的调度，并列出字段、碰撞体、CPU 渲染网格、调度元数据与新旧块并存时的内存估算。实际进程峰值 RSS 可用 `/usr/bin/time -f %M` 按后端单独测量。

### 胶囊 ShapeCast 压力测试

[查询性能报告](../BENCHMARK.md) 包含默认回放、全星球和多种子压力组的实测结果。

```bash
./build/voxel_world --scheme all --capsule-stress --frames 90 --queries 30 --bodies 0 --out results-capsule-opt
```

`capsule-cases.csv` 按倾斜、贴地擦边、跨块长扫掠、明确未命中和起始重叠五类报告延迟、命中、未判定和相对网格的差异。体素字段含有实体内部信息，起始重叠会返回 `t=0`。网格基线采用 Bullet 的三角网格 sweep 回调，起点重叠后向外移动的返回语义可能不同。对比时可单独查看 `initial_overlap` 和 `grazing` 行。`--self-test` 另用解析平面验证倾斜长胶囊、切触、静止重叠、跨块 TOI 和批量角点读取。
