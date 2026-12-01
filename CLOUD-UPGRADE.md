# 体积云改进路线：向 Star Citizen / MSFS 观感靠拢

分析对象：`src/shaders/clouds.hlsl`、`src/cloud_noise.cpp`、`src/dx12_renderer.cpp` 中的云常量与资源绑定，以及 README 的「行星体积云原型」「TAA 与体积云时域重建」两节。
结论面向观感收益与改动成本排序，不是穷举清单。

## 现状（已经做到的部分）

- 球壳区间求交（内/外球，保留空心层的两段区间，支持相机在层内），df64 承担视线求交与积分锚点。
- 密度分三级：1,400 km 级球面天气遮罩（三尺度噪声 + curl 扰动 + sin 锋面）、45 km 级三维形状场、三档 Worley 细节（约 1.4 km / 370 m / 155 m），逐档按 footprint 做 Nyquist 淡出，零均值后只侵蚀边界。
- 光照：太阳方向逐点光深（两段、3–6 步、光深 8 提前退出）、双瓣 HG 相函数、经验多次散射补光、按高度的双色 ambient。
- 采样：半分辨率积分 + 二相棋盘/四相 2×2，独立双缓冲时域重建（平均深度重投影 + 风偏移回溯 + 邻域裁剪），深度感知 4-tap 上采样。
- 合成：预乘辐亮度 + 透过率，按平均距离近似大气段。
- 地面：`cloudGroundShadow()` 用天气遮罩 × 厚度 × 消光乘进太阳阴影。

也就是说，结构上已经接近 Hillaire 的实时配置；差距不在「再加几层噪声」，而在下面五块。

## 结论

和 SC / MSFS 的差距集中在四件事：

1. **光的能量传递**：厚云只有单次散射，云核死灰；太阳颜色是常数，日落不变色；ambient 是手调两色，不是天空辐照；缺 powder 与宽瓣，逆光没有银边。
2. **层的组织**：只有一层壳、一种「馒头」形状、刚体平移不演化。
3. **阴影的信息量**：地面云影是天气遮罩的大斑，不是真实投影。
4. **掠射与远景的表示**：每像素固定 64 步，掠射路径几百公里时细节被 footprint 拉平，退化成一条灰纱；轨道视角是一层均匀薄膜。

按性价比，先做第一梯队的三项就能拿到大部分观感提升；第二、三梯队决定「像不像一个真实天气系统」；第四梯队是架构级修正，越早改越省事。

## 参考图

外部实机截图放在 `ref/clouds/`，逐张注明来源与「看什么」。下文各节引用对应图片作为观感目标，尺寸与压缩见 `ref/clouds/README.md`。这些图只作对照，版权归微软与 CIG 及截图作者。

| 文件 | 用来校准 |
| --- | --- |
| `star-citizen-orbit.jpg` | 轨道尺度的云区组织（第四梯队） |
| `star-citizen-cumulus-field.jpg` | 积云穹顶与冷色云底（第二梯队） |
| `star-citizen-deck.jpg` | 云层侧视与大气透视（第二梯队） |
| `msfs-cumulus-closeup.jpg` | 近距离细节与光比（第一梯队） |
| `msfs-cumulus-field.jpg` | 大范围覆盖率组织（第二梯队） |
| `msfs-cloud-shadow.jpg` | 地面云影形状（第三梯队） |
| `msfs-sunset-backlight.jpg` | 日落色温与层次（第一梯队） |

## 第一梯队：让云「透光」

### 1. 多次散射 octave 替换 `0.28 * pow(sun, 0.35)`

现状：`cloudSun()` 返回单值 `exp(-optical)`，光深过 8 就归零，厚云内部只剩 `float3(0.075,0.105,0.155)` 起步的 ambient，于是「中心死黑、边缘发光」。

改法：三阶 octave，第 i 阶消光按 `b^i`（b≈0.5）缩放重做一次粗粒度太阳光深，每阶权重 `a^i/(1−a^i)`；`cloudSun()` 返回 `float3`，在 `traceCloud()` 里按阶加权。省成本：只对 `amount > 0` 的采样走第 2、3 阶，步数减半、光深上限压到 3–4。

这一项是「灰棉花 → 会透光的云」的分界线。

![MSFS 2024 近距离积云：亮顶、冷色云底与花椰菜状细节](ref/clouds/msfs-cumulus-closeup.jpg)

MSFS 的近景积云可以直接当尺子：云顶被太阳照到近乎纯白，云底是偏蓝的冷灰而不是黑，边缘的团块有明确的体积感。当前实现里厚云内部只能靠 `ambient` 的两色渐变，目标和这里的光比差得很远。

### 2. 太阳颜色走大气透过率

现状：`float3(1.0, 0.97, 0.91) * 20` 常量，日落时云不变橙，这是 CG 感最直接的来源。

改法：复用 `atmosphere.hlsl` 的 `sunlightDepth()` 与 `extinction()`，按采样点海拔算 `T_sun` 再乘；或烘一张 `altitude × sunAngle` 的 64×1 LUT，每帧更新一次。

### 3. ambient 换成真实天空辐照

现状：`lerp(float3(0.075,0.105,0.155), float3(0.26,0.32,0.41), h) * day` 是固定两色，云底永远同一块冷灰、云顶永远同一块亮灰。

改法：每帧或隔几帧用 `scatter()` 烘一张 32×8 的 sky irradiance LUT（或 SH2），按海拔与朝向查；再加地形反照率的 bounce。SC 云底偏蓝紫、云顶偏暖的层次主要来自这一步。

![MSFS 2020 日落侧逆光：云顶暖色、云底冷色，层间有明显大气透视](ref/clouds/msfs-sunset-backlight.jpg)

日落这张是两个待补项的合并验收：太阳光进入云层之前已被大气染色（云顶橙、云底紫），而云底仍保留天空散射的冷色。现在太阳颜色是常数、ambient 是固定两色，做不出这种随视角与高度变化的色温。

### 4. 相函数补 powder 与宽瓣

现状：双瓣 HG（g = 0.65 / −0.2），缺逆光薄边的银边，也缺正对太阳看厚云时的中心压暗。

改法：加 powder 项 `1 − exp(-2σ)`；加一个 g ≈ 0.05 的宽瓣混进多次散射相位。

### 5. 云内空气透视逐段化

现状：用加权平均距离一次性合成整个体积。

改法：至少把 `meanDistance` 拆成前/后表面两段分别查大气，或按采样点叠加空气 in-scatter。云内飞行与掠射视角的雾层次依赖这一项。

## 第二梯队：层的组织与演化

### 1. 单壳 → 2–3 层

`cloudLayer` 是 `float4(inner, outer, coverage, extinction)`，`cloudIntervals()` 只处理一个空心壳。扩成数组（低积云 / 中积层 / 高卷云），`traceCloud()` 的 segment 循环天然支持。代价是每层步数要降，按层重要性分配总预算（例如低层 48、中层 32、高层 24）。

MSFS 的层次感一半来自分层，SC 也按云型分层。

![星际公民低空云层侧视：云层向远处衰减、与地形和大气透视贴合](ref/clouds/star-citizen-deck.jpg)

低空侧视最能暴露「单层壳」的局限：真实天气里云层有底有顶、远近之间还有第二层，视线穿过时会叠出不同的灰阶；只有一层时，远处的云只能整体变淡。

### 2. 三种以上云型

现状 `profile = smoothstep(0, 0.10, h) * (1 − smoothstep(top*0.55, top, h))` 只有一种形状。需要：

- 积云：平底 + 更硬的底切 + 穹顶（顶部高度由 `weather.y` 调）。
- 层云：薄、coverage 阈值低、垂直拉伸压到 1。
- 卷云：高、极薄、强各向异性拉丝，只用一档 detail。

纯函数改动，收益大。

![星际公民积云场俯瞰：穹顶轮廓清晰、云底统一偏冷、云块之间留出蓝天](ref/clouds/star-citizen-cumulus-field.jpg)

这张是用来看「云型函数」而不是看分辨率的：云顶不是球，而是有肩部的穹顶；云底几乎齐平；相邻云块的间距受天气遮罩控制，不是噪声随机撒点。

### 3. 演化（4D）

`cloudRotationOffset()` 是刚体平移，云只会整块滑走，不会长出来/散掉。加两个相位错开的 64³ 噪声交叉淡入（+7–9 MB），或 detail 相位低频漂移 + weather 阈值缓慢调制，做出生消。

### 4. 噪声质量

`cloud_noise.cpp` 是 64³ value + Worley + 2×2×2 盒式 mip。value 噪声有格向异性，盒式 mip 会产生 alias 台阶。

建议：shape 提到 128³（约 8.4 MB，含 mip 约 11 MB）；mip 生成改 band-limited（按频率权重预过滤，而不是简单均值）；detail 单独一张 64³，两级 tiled 采样。

### 5. 近距离细节止步于 155 m

三档 detail 为 1.4 km / 366 m / 155 m，且 footprint 超过特征尺寸 0.67 就淡出。飞到云下抬头看就是棉花糖。

需要第 4 档约 40 m（仅 footprint < 20 m 时启用）；另外把 shape 采样坐标先做一次低频 domain warp（0.1–0.2 个 shape 周期），才有花椰菜的团块边缘。

## 第三梯队：阴影

### 1. 地面云影改真实投影

现状 `cloudGroundShadow()` 只用天气遮罩 × 厚度 × 消光，形状是模糊大斑（掠射截图里地面的灰斑即此）。

改法：从太阳方向对密度场 march 到 512²/1024² 的 transmittance 贴图，PCF 采样，带距离淡出；多层时按层累积。同时解决「云影形状不随云变、移动速度不对」。

![MSFS 2024 城市上空的云影：影子有形状、边缘软硬随云高变化](ref/clouds/msfs-cloud-shadow.jpg)

这张的云影不是色块：城市街道上能看出云块的轮廓和边缘的半影，阴影浓淡还跟着云的光学厚度变化。`cloudGroundShadow()` 现在只能给出一片形状固定的灰斑。

### 2. 自阴影精度

`cloudSun()` 3–6 步、步长按 t² 拉大、光深 8 退出，厚云核心遮蔽不准、边缘偏软。

建议 8–12 步，前两步小步距，远距用宽 mip；或做沿太阳方向的 1D 光深缓存（按海拔/覆盖率），配 blue-noise 偏移 + 时域累积。多层云还要互相投影。

## 第四梯队：掠射与远景的采样表示

掠射糊成灰纱的根因不是步数不够，而是「每像素沿射线固定步数」：掠射路径几百公里，每步几十米以上，细节被 footprint 拉平，再叠半分辨率跨大深度插值。

短期（便宜）：

- 步数按「路径长度 / 特征尺寸」自适应。
- coarse occupancy 3D mip 做空跳。
- 上采样从 4-tap 改「最近深度选择 + joint bilateral」。
- 重投影深度换用前表面（`distances` 目前只输出加权平均深度，多层云与掠射下必然错）。

中期（建议）：迁到 camera-frustum froxel 体积（如 160×90×128，指数深度切片），先算密度体与光照体，再逐像素前向合成。掠射、薄层、云内视角天然稳定，顺带得到云影（沿太阳方向积分 froxel）与云环境光。现有半分辨率 + 独立时域是增量改造的基础，不是重写。

远景（> 50–100 km）：加 far-field 表示，把云顶高度、不透明度、顶部光照预烘成 2.5D 图，按 footprint 与近场 blend。现在轨道视角基本是一层均匀薄膜，缺的就是这个。

![星际公民轨道视角：云区有组织、有边界，地面还能看到云影](ref/clouds/star-citizen-orbit.jpg)

注意看弧线附近：云不是均匀噪声，而是成团、成带，大小云块混在一张天气图里；地面上还有对应的云影，城市灯光从云缝里透出来。远景要做到这一步，靠的是预烘的 far-field 表示加天气图，而不是把 mip 拉粗。

## 第五梯队：内容管线

- **weather map**：把程序化阈值换成可导入的 2k×1k 等距柱状图（coverage / type / base / top / density 多通道）。SC 与 MSFS 的大尺度可信度来自这张图，不是噪声。

![MSFS 2020 云场俯瞰：覆盖率与云顶高度在大范围上保持一致的组织](ref/clouds/msfs-cumulus-field.jpg)

云块大小、间距、云顶起伏是分区渐变的：有的区域密、有的区域疏，但过渡连续。纯程序化阈值在这么大尺度上很难出这种「天气图」感。
- **云资产**：主角云雕 SDF 团块烘成 3D 纹理，与噪声混合，得到 SC 那种厚实块状的雕塑感。
- **预设**：积云 / 层云 / 卷云 / 雷暴 × 时段。UI 目前只有 8 个全局滑块。

## 性能预算（粗估，1080p，中端独显）

| 项目 | 增量 |
| --- | --- |
| 多次散射 octave | 云积分 +30–40%；挪到 1/4 分辨率光照体后基本持平 |
| 128³ 噪声 | 显存 +10 MB，bake 时间 ×8（离线一次） |
| 多层云 | 层数 × 每层步数；按层 LOD 预算，总步数不变 |
| 云影贴图 1024² | 约 0.3–0.8 ms |

## 验收判据（延续现有 capture 体系）

1. **逆光银边**：太阳-视线夹角 150–170°，云边亮度/不透明度比显著高于内部。
2. **云核亮度**：光深 > 6 的核，RGB 不得低于 ambient 的若干倍（防死黑）。
3. **云影**：地面固定点影子移动速度 = 风速，边缘对比达标，且不再是「天气遮罩大斑」。
4. **分层**：固定机位垂直剖面至少两个不同高度的云顶，层间晴空可见。
5. **掠射**：路径 > 50 km 的视角，云的局部方差（结构信息）不得低于阈值——当前这一项大概率不通过。
6. **远景**：100 km / 400 km 轨道下云顶高度直方图与近场一致。

## 顺手可做的低风险优化

- `cloudDetailBand()` 每次都 `SampleLevel(0.5, 6)` 取均值，该值恒定，应提到常量/常量缓冲。
- `cloudSun()` 每个太阳步都重算 `cloudWeather()`（3 次采样），可按采样点缓存。
- `cloudLayer[3] = density * 0.00035` 的系数可提为 uniform，方便调。

## 建议实施顺序

1. 光照三件：多次散射 octave、太阳颜色走大气、地面云影贴图。做完云从「灰棉花」变成「会透光的云」。
2. 相函数 powder、ambient LUT 与「顺手可做」三条，补齐逆光与日落。
3. 多层 + 云型 + 4D 演化。
4. froxel 体积与 far-field 表示（架构级，和上一步一起排）。
5. weather map 与 SDF 云资产（决定「雕塑感」与「天气组织」的最后一段差距）。

剩余差距里，算法只占一半，另一半是资产与艺术控制。

## 第一轮落地：光照三项（已完成）

`src/shaders/clouds.hlsl` 的 `cloudSun()` / `traceCloud()` 已改为：

1. **多次散射从经验式子换成三阶透射率**：太阳光深 `optical` 不再只喂给 `exp(-optical)`，而是同时给出 `exp(-τ)`、`exp(-0.5τ)`、`exp(-0.25τ)` 三档，按 0.72 / 0.44 / 0.22 加权成辐射亮度。厚核不再因为 `optical >= 8` 被整段掐死（旧代码在这里直接返回 0），云核有了「往里越来越亮」的层次。
2. **太阳颜色改由大气给出**：每个像素每段用 `extinction(sunlightDepth(delta, sunRadial, …))` 求太阳光穿过大气的透过率，再做 `pow(…, 0.45)` 软化色偏后作为直射光颜色。日落/火星尘埃的暖偏色现在是算出来的，不是 `float3(1.0, 0.97, 0.91)` 常数。
3. **ambient 改由天空辐照给出**：用垂直光深 `density(delta) * atmosphere.zw` 求 `1 - exp(-τ)` 得到天空项，再向中性灰蓝收敛 55%，替代原来按高度插值的两色 ambient；同时加 `powder = 1 - exp(-2 * density)`，直射项按 0.30 / 0.70 混入，逆光边缘不再是硬过渡。

顺带：太阳色与 ambient 只在每像素的每个球壳区间算一次（`sunlightDepth` 每次 6 次 `density()`），不随采样步数线性增长。

**验证**（WARP，`--terrain mars --warp --exposure -1 --clouds --capture-clouds`，14 个场景全部通过，`invalid_values` 为 0）：

- `cloud-inside`（层内）：平均亮度 137.9 → 138.6，平均像素差 14.4/255 —— 变化集中在云内，符合「多次散射只影响厚介质」的预期。
- `cloud-orbit`（轨道）：平均亮度 29.7 → 29.2，平均像素差 0.45/255 —— 被直射照亮的云顶几乎不动，说明改动没有整体提亮画面。
- `cloud-below`（云下）：像素差 0 —— 该机位云占比极低，光照项无从体现。

结论：这三项把「厚云死灰、日落不变色、逆光硬过渡」从代码层面修掉了，但截图上观感提升有限。原因不在光照，而在**云的形状本身还是一张 24 km 厚、覆盖率 0.35 的均匀薄饼**：没有对流塔、没有分层、没有真实自阴影贴图，光照再准也只能把薄饼照得更准。要继续接近 SC / MSFS，下一步应当直接做第二梯队（多层 + 云型 + 4D 演化）与第三梯队（云影投影 pass），而不是继续在光照上磨系数。

## 第二轮：穿透衰减 + 参数扫描（已完成）

**代码**：`traceCloud()` 新增垂直穿透衰减

```hlsl
float shade = exp(-(1 - h) * cloudLayer.w * (cloudLayer.y - cloudLayer.x) * 0.38);
light = (ambient * (0.35 + 0.65 * h) + 20 * phase * sunRadiance * (0.30 + 0.70 * powder)) * day * shade + 0.002;
```

云内受光按「从云顶往下走多远」指数衰减。此前整个云层被均匀照亮，每一朵云都是同色纸片，这是相函数怎么调都像不出来的直接原因；有了这一项，云底/云中才可能比云顶暗。

**参数扫描**：命令行已有 `--cloud-base-km / --cloud-thickness-km / --cloud-coverage / --cloud-density / --cloud-weather-km / --cloud-formation-km / --cloud-detail / --cloud-self-shadow`，用火星预设跑了 5 组：

| 组合 | base/thick | coverage | density | formation | 观感 |
| --- | --- | --- | --- | --- | --- |
| 原预设 | 6 / 24 | 0.35 | 1 | 45 | 轨道上零星白斑，地平线是一条白纱 |
| A | 3 / 4 | 0.60 | 2.0 | 30 | 地平线出现成片积云，但近处过顶成阴天 |
| B | 3 / 4 | 0.45 | 2.2 | 22 | 云太少，只剩零散小白点 |
| D | 3 / 4 | 0.55 | 1.8 | 12 | 尺度变小后覆盖率被稀释，远景更稀 |
| E | 3 / 5 | 0.72 | 2.0 | 16 | 地平线最像积云场，但**轨道视角整颗星被灰雾糊住** |

**关键结论**：单一全局 coverage 无法同时服务两种视角——地平线要 0.7 才有云场感，轨道要 0.35 才不成阴天。这不是调参能解的，正是第五梯队「weather map」的必要性证明：覆盖率必须由一张低频天气图给出区域差异，而不是一个常数。

**真正的天花板**：`cloudDetailBand()` 的三档细节按 footprint 在 3–35 km 淡出，超过这个距离只剩 45 km 尺度的 shape 噪声，于是远景必然糊成「mottled 地毯」。这是第四梯队的 far-field 表示问题（多尺度 LOD 或 froxel），不是光照、也不是覆盖率。

**下一轮建议**：优先做「云顶高度场」（用低频场让不同列的对流高度不同，直接破坏当前等高薄饼轮廓），再做云影投影 pass；两者都不依赖架构改动，收益比继续调参大。

## 第三轮：云顶高度场（已落地，收益有限）

`cloudSample()` 增加一列低频「对流高度」场，并把顶部锥度收窄：

```hlsl
float tower = cloudNoise.SampleLevel(cloudSampler, position / period, cloudLod(footprint, period)).r;
float top = lerp(0.38, 1.0, saturate(lerp(weather.y, tower, 0.65)));
float profile = smoothstep(0, 0.10, h) * (1 - smoothstep(top * 0.72, top, h));
```

代价是云内每步多一次纹理取样（只在天气遮罩内执行），旧行为 `top = lerp(0.62, 1.0, weather.y)` 的等高轮廓被打散。

**实测**（组合 E 参数，改前 vs 改后同机位）：

| 场景 | 平均像素差 |
| --- | --- |
| `cloud-horizon` | 2.38 / 255 |
| `cloud-below` | 1.72 / 255 |
| `cloud-orbit` | 0.21 / 255 |

默认火星预设的 `orbit_cloud_pixels` 从 1158 变 1149，没有缩小覆盖。

**结论：收益远低于预期，原因是几何上限，不是实现问题。** 云层厚度只有 5 km（默认预设 24 km 但没有覆盖率撑起来），顶部锥度变化只能影响最上面那一小段；在地平线视角看到的是云体的**侧壁**，而侧壁高度由云层厚度决定，和 `top` 无关。继续加厚又会被 `shade` 项压成灰饼（组合 F：厚度 12 km、覆盖率 0.6，云整体发灰）。

也就是说：**单层薄壳里，无论怎么改顶/底轮廓，都长不出 MSFS 那种几十公里高的对流塔**。要做塔，必须让云层厚度按区域变化（weather map 决定「哪里有深对流」），而这又回到第五梯队的天气图；没有区域化的覆盖率与厚度，「云顶高度场」只是一个局部补丁。

**因此下一步不该继续在 `cloudSample()` 里叠噪声**，应当先做：低频 weather map（覆盖率 + 云型 + 厚度三通道区域化），再用它驱动云顶/云底高度。这条路线一次性解决三个已知问题：轨道过曝阴天、地平线云场太薄、远景糊成地毯（远景可只保留 weather 层与解析高度）。

## 第四轮：区制（regime）调制（分支 feature/cloud-weather-map）

`cloudWeather()` 现在返回三分量：`coverage`、`regime`（由最粗通道 `a.a` + 中尺通道 `b.a` 合成，代表「这一片是深对流区还是薄层区」）、原始 `weather` 值。`cloudSample()` 用 `regime` 同时调制三件事：

1. **有效云顶高度**：`regimeHeight = lerp(0.34, 1.0, regime)`，浅层区云只能长到层厚的三分之一；
2. **边缘锐度**：`edgeGain = lerp(4.2, 6.0, regime)`，对流区云体边界更硬；
3. **消光倍率**：`return amount * profile * lerp(0.75, 1.35, regime)`，对流区更实。

另外把上一轮的穿透衰减改成带下限的形式：

```hlsl
float tau = min(4.0, cloudLayer.w * (cloudLayer.y - cloudLayer.x) * 0.30);
float shade = 0.35 + 0.65 * exp(-(1 - h) * tau);
```

原来纯 `exp()` 在 24 km 的默认预设上把整个云层压成黑块（轨道视角整片发黑），0.35 的下限代表云深部的多次散射光，默认预设恢复成灰白，同时薄层（5 km）仍有可见的顶底差异。

**模块拆分**：`clouds.hlsl` 超过 16,380 字节上限再次触发 C2026，已拆为 `clouds.hlsl`（密度与噪声）/ `clouds_trace.hlsl`（求交与光照积分）/ `clouds_composite.hlsl`（地面阴影与合成入口）三块，各约 8.7 / 8.4 / 2.1 KB。

**实测**：默认火星预设 `orbit_cloud_pixels` 1150（改前 1149，无覆盖回退）；轨道云比改前偏灰蓝、不再纯白；地平线（组合 E 参数）云的顶高与边缘开始出现差异，但仍是「同一片云毯」的观感。

**结论**：区制调制方向正确但力度不够——它只改「这一列云能长多高」，改不了「云层本身有多厚」，而后者被 `cloudLayer.x/y` 这个全局半径对锁死。真正要做塔，必须让云层厚度与底高按区域变化，即半径区间从常量变成随方向变化的函数（`cloudTopHeight(direction)`、`cloudBaseHeight(direction)`），这是下一步的成本所在：`cloudIntervals()`、`cloudSolarIntervals()`、`traceCloud()` 三处都要改成用方向相关的上下界。

## 第五轮：方向相关的局部云层（分支 feature/cloud-weather-map）

没有走「改三个求交函数」的重路线，改用包围盒保留、局部壳裁剪的等价做法：射线求交仍然用全局球壳（`cloudLayer.x/y` 只作为包围体），但 `cloudSample()` 里按方向重新定义这一列云的底与厚：

```hlsl
float localThickness = thickness * lerp(0.24, 1.0, weather.y);
float localBase = bottom + thickness * 0.10 * (1 - weather.y);
float h = (height - localBase) / localThickness;
if (h <= 0 || h >= 1) return 0;
```

效果上等价于「半径上下界随方向变化」：深对流区的列占满整个壳，薄层区的列只占 24%，且底板抬高，云顶高度因此真正随区域变化，而求交数学一行没动（`cloudIntervals()` / `cloudSolarIntervals()` 不用改）。代价是稠密步进的采样点里有一部分会提前返回 0，浪费一点带宽。

同时把云底过暗的问题收敛：`tau = min(3.0, density*thickness*0.18)`、`shade = 0.5 + 0.5*exp(-(1-h)*tau)`，云底不再压成近黑（之前从云下看是一块黑板）。

**实测**（组合：base 3 km、厚 8 km、coverage 0.62、density 1.8、formation 18 km）：`orbit_cloud_pixels` 17274，场景全过。云下视角第一次出现「厚云底 + 一个透光的洞」，有体积感；但**地平线仍然是一片同色云毯，轮廓几乎没有变化**。

**这就是本轮最重要的判断**：局部壳把「塔的几何」做出来了，但看不清，因为**远景结构在 3–35 km 处被 `cloudDetailBand()` 的 footprint 淡出全部抹平**。几何有了、纹理没了，画面还是糊的。所以下一刀必须落在细节 LOD 上，而不是继续加几何自由度：

- 给 `cloudDetailBand()` 增加一到两档更大尺度的 Worley（约 300–800 m 特征），且淡出阈值从 35 km 抬到 150–300 km；
- 远景不再靠「降级到只剩 45 km shape 噪声」，而是保留低频但高对比的结构；
- 这一步做完再评估是否需要真正的多层/塔顶 sculpting。






## 第六轮：细节 LOD 重做——把远景从"云毯"变回"云场"（分支 feature/cloud-weather-map）

第五轮的结论是"几何有了、纹理没了"，这一轮就落在 LOD 上，三处改动都在 `clouds.hlsl`：

**① 细节带淡出窗口放宽（Nyquist 让步换取远景结构）**

```hlsl
// 旧：float visible = 1 - smoothstep(feature * 0.25, feature * 0.67, footprint);
float visible = 1 - smoothstep(feature * 0.55, feature * 1.6, footprint);
```

原来细节带在特征尺寸刚接近像素大小时就被抹掉，等于在 300 km 外的地平线云层上把三档细节全部关掉，只剩 45 km 尺度的 shape 噪声，于是整片地平线就是一张同色的绒毯。放宽到 1.6× 后，代价是轻微欠采样（远景细节会有低频闪烁），换回的是画面上的起伏。真正换了质量等级的地方在这一刀之后才出现。

**② shape 噪声尺度减半**

```hlsl
float period = cloudShape.y * 3.2;   // 旧 *8，特征 45*8/16 ≈ 22 km → 现在 9 km
```

22 km 的特征尺寸意味着整块云场只有几个团块，撑不起"积云场"的密度感。降到 9 km 后，同一片 screen 里能放下十几个可分辨的云团，边缘锐度 `edgeGain` 才开始起作用。

**③ 新增大尺度 macro 细节带（不受近景 gate 限制）**

```hlsl
[branch] if (cloudShape.z > 0 && amount > 0 && amount < 1) {
    float macro = cloudDetailBand(position, detailFootprint, cloudShape.y * 5.5, float3(0.47, 0.83, 0.31));
    amount = saturate(amount + amount * (1 - amount) * cloudShape.z * 1.1 * macro);
}
```

前三档细节带都被 `detailFootprint < cloudShape.y * (0.5*0.67/16)` 这个近景 gate 挡住，远景拿不到任何细节调制。macro 带周期 `cloudShape.y*5.5`（formation 18 km 时约 100 km、特征 6 km），淡出阈值在 3.4–10 km footprint，能一路活到兆米级距离，负责把远景压成"成团成块"而不是"一片均匀"。

**实测**（同一组合：base 3 km / 厚 8 km / coverage 0.62 / density 1.8 / weather 900 / formation 18 / detail 1.4 / self-shadow 1.5）：

- 地平线：**第一次出现真正的积云场**——白亮的云顶、灰的云侧、云隙里透出火星红地面，远近有大小层次变化；改前是整片同色绒毯。
- 云下视角：从"黑板 + 一个洞"变成厚云底、带明暗起伏的阴天感。
- 轨道：`orbit_cloud_pixels = 17271`（改前 17274，无覆盖回退），云块呈团状分布。

**仍然没解决的**：远景云块目前只是"变清楚了"，还没有 MSFS/星际公民那种沿风向拉长的**云街（cloud streets）**结构——那是各向异性的 domain warp，属于天气层的工作，不是 LOD 能补的。下一刀如果要继续，优先做云街而不是继续加细节带。

## 第七轮：云街（cloud streets）——各向异性的采样域（分支 feature/cloud-weather-map）

远景"清楚了"之后剩下的差距就是组织形态：MSFS / 星际公民的积云场是**沿风向拉长的云街**，而我们的云是各向同性的团块。这一轮在 `cloudWeather()` 里加了两层机制，都由新参数 `--cloud-streets`（默认 0.8，0 关闭）驱动。

**① 各向异性采样域（`cloudStreetDomain`）**

```hlsl
float3 cloudStreetDomain(float3 position) {
    [branch] if (cloudWind.z <= 0.001) return position;
    const float3 axis = normalize(float3(0.62, 0, 0.78));
    float stretch = 1.0 / (1.0 + 1.4 * cloudWind.z);   // 强度 1 → 沿轴拉长约 2.4 倍
    return position + axis * (dot(position, axis) * (stretch - 1));
}
```

沿一条固定轴压缩采样坐标，垂直于该轴的方向不动，覆盖量守恒，云胞被拉成沿轴的长条。`cloudWeather`、塔高场 `tower`、shape 采样都走这个域，细节带仍用原始坐标（细节不该被一起拉伸）。

**② 纬向带遮罩（`cloudStreetMask`）** 作为大尺度补充：`latitude*45` 的正弦把覆盖阈值按带偏移，`weather += (street-0.5) * 0.18 * strength`，让带与带之间出现干净的晴空缝，云胞本身不被切碎。

**实测**（同一组合 base 3 / 厚 8 / coverage 0.62 / density 1.8 / formation 18）：

| 强度 | 地平线观感 | orbit_cloud_pixels |
| --- | --- | --- |
| 0（关闭） | 各向同性圆团块（第六轮的云场） | 17271（与第六轮逐像素完全一致，diff=0） |
| 0.6 | 视区恰好落在晴空带，几乎看不到云 | 16920 |
| 0.8 | **云胞拉成明显的风条纹，缝隙透出红色地面** | 16433 |
| 1.5 | 过度拉伸，糊成"波纹布" | 14166 |

**这一轮暴露的真实问题（比效果更重要）**：这种压缩是对整个天气场的一次全局坐标重映射，位移量是 `(1-stretch) * dot(position, axis)`，量级到百万米（火星半径 × 0.4），所以**每次改强度就等于换一颗星球的云分布**，同一机位不同强度会落在天气场的不同区域——0.6 的视区恰好是晴空，0.8 才是云场。默认火星预设也因此从 1149 云像素涨到 1656（+45%），而 `--cloud-coverage 0.25` 直接低于覆盖率阈值导致 capture 报 "no significant cloud coverage"。

`--cloud-streets 0` 可以逐像素还原上一轮的画面，所以这条是干净的开关，不是不可逆的污染。

**结论**：视觉上达到了"风条纹云街"，但代价是天气场不可复现。要真正做对，必须换掉"压缩 3D 采样坐标"这条路——用一层**等距柱状/经纬二维天气图**（沿街坐标是图上的真实图表坐标，拉伸精确且局部），也就是第五梯队 weather map 的正式版本。下一轮如果继续，优先做二维天气图，而不是在这条压缩域上继续调强度。
