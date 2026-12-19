# 地表材质：分层表面、铺贴去重复与材质图集

五种材质求值方式、四种着色路径、分层表面、铺贴去重复与屏幕足迹 LOD。算法细节与当前边界见 [materials-algorithms.md](materials-algorithms.md)；从零讲解见 [pbr-from-zero.html](pbr-from-zero.html)。

## 地表细节与材质图集对比

`Render settings... → Terrain` 可独立选择五种材质求值方式，以及四种着色路径：

| 材质方式 | 用途 |
| --- | --- |
| Legacy procedural | 保留原有程序化材质，作为基线 |
| Triplanar | 标准三轴投影，混合三组颜色和梯度 |
| Biplanar | 保留两个主要投影方向 |
| Stochastic | 每像素选择一个投影，依赖 TAA 累积；关闭 TAA 自动恢复三轴混合 |
| Solid 3D | 分层管线使用无 UV 的三维实体噪声；旧管线保留三维纹理采样 |

着色路径有 `Direct shading`、逐帧按需的 `Grid atlas baseline`、论文方法的 `FastAtlas (2025)` 和 `TABI (2026)`。图集路径在当前可见三角形上建立共享边连通分区、投影参数化、GPU 装箱，再重新光栅化实际几何进行材质着色和回采；无需为整颗星球预分配纹理。地形网格发布后按新的拓扑重建图集。这里的图集不跨帧保留着色，也不是六面球面虚拟纹理。算法细节与当前边界见 [materials-algorithms.md](materials-algorithms.md)。

可调细节周期（米）、法线强度、颜色对比、纹理 mip 偏移、梯度方差补偿、图集着色比例，以及 1024² / 2048² / 4096² 图集。默认使用 Biplanar + Direct 和下述分层表面；Legacy 或取消 Terrain 页的 `Layered surface pipeline` 可对照旧实现。切换后重置 TAA 历史。底部 `Rendering` 页显示材质类型、去重复方式、材质层数、体积涂刷数、GPU 耗时、图块数与实际缩放率，`Memory` 页显示 GPU 资源估算及进程实际用量。图集准备、重绘和回采有额外成本；投影数或纹理读取数减少不保证帧率提升。

`Render settings... → Surface` 对 Classic、Mars Craters 和 Volcanic Highlands 全部生效。内置四层程序化材质：细土/尘沙/火山灰、碎石、裸岩、暗色岩石。三个预设分别配置土壤/灰岩、铁锈尘沙/深色玄武岩、火山灰/冷却熔岩的配色与三维地质分布。纹理库以 `Texture2DArray` 保存完整 mip 链；高度图参与材质交界，默认保留主要两层，也可选择 1 或 4 层。法线细节不改变网格轮廓或物理碰撞。

去重复提供 `Periodic`、`Random tiles`、`Histogram-preserving random tiles` 三档。随机模式使用三角格、确定性的偏移和 90 度旋转，颜色、梯度、粗糙度和高度共用变换；直方图档对内置灰度细节做 CDF 高斯化、方差归一化及逐 mip 预过滤的逆 CDF，减少线性混合造成的对比度损失。该随机铺贴不依赖 TAA；Terrain 页的 Stochastic 仍表示随机投影轴。CPU double 拆分整数格点与小数相位，GPU 只计算附近位移，跨相机格点、负坐标和 LOD 网格更新不改变铺贴身份。格点哈希按 28 位包裹，最小 0.125 米周期下仍覆盖大于整颗地球的范围。

宏观变化由米级细节、默认 48 米材质斑块和八倍尺度区域组成。`Screen-footprint detail LOD` 按世界空间导数相对于纹理周期的大小淡出细节，默认从 0.08 到 0.65 个周期/像素；完整 mip、梯度平方矩与粗糙度补偿共同控制远处高频。调节起止值时结束必须大于开始。这不改变体素采样范围或几何 LOD。

`P` 沿屏幕中心射线命中当前已加载的地形，在星球局部三维空间增加球形材质覆盖。`Surface` 页选择 0–3 层和半径，`Ctrl+P` 清除当前星球的涂刷。覆盖保留在独立的 CPU 数据中，经相机相对坐标传入 GPU，重建或替换网格后继续生效；挖掘夹具的新切面也查询同一三维材质场。各星球分别保留本次运行的覆盖，切换星球不会互相污染；尚未提供涂刷文件保存/加载或交互式 SDF 挖掘工具。覆盖数量增加时查询成本随之增长，目前没有跨帧表面着色缓存。

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain classic --surface-detiling histogram --surface-layer-limit 2
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain mars --surface-detiling off --no-surface-height-blend --no-surface-macro
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain volcanic --surface-macro-scale-m 64 --surface-height-width 0.2 --surface-lod-start 0.08 --surface-lod-end 0.65
.\build-windows-native\dist\VoxelWorldViewer.exe --surface-paint-layer 3 --surface-brush-radius-m 5
.\build-windows-native\dist\VoxelWorldViewer.exe --capture-surfaces results-surfaces --lod0-range 32 --no-vsync
python scripts/validate-surface-captures.py results-surfaces
```

另有 `--surface` / `--no-surface`、`--surface-layers` / `--no-surface-layers`、`--surface-height-blend` / `--no-surface-height-blend`、`--surface-macro` / `--no-surface-macro`、`--surface-lod` / `--no-surface-lod` 和 `--surface-macro-strength`。`--capture-surfaces` 生成三个真实星球近景和统一夹具的 96 个 GPU 对照场景，验证重复周期破除、对比度、分层/高度/宏观变化、LOD、静止帧、三维涂刷、网格重新发布、三种图集和 10¹² 米平移；输出 `surface-gpu.csv`、指标 JSON 和可离线滑块比较的 `surface-report.html`。

```powershell
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain mars --terrain-material solid
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain mars --terrain-material biplanar --material-atlas fastatlas --material-atlas-resolution 1024 --material-shading-rate 0.5
.\build-windows-native\dist\VoxelWorldViewer.exe --terrain mars --terrain-material solid --material-atlas tabi --material-period-m 2 --material-normal 1 --material-contrast 1 --material-lod-bias 0 --material-variance 1
.\build-windows-native\dist\VoxelWorldViewer.exe --capture-materials results-materials --terrain mars --lod0-range 32
python scripts/validate-material-captures.py results-materials
```

`--capture-materials` 保留旧细节源，对所有五种材质与四种路径使用相同镜头、冻结时间和 TAA 预热，输出 Mars、平面、纹理 LOD、SDF 挖坑切面与 10¹² 米平移对照，以及关闭垂直同步并预热后的逐帧 GPU 时间、静止帧、JSON 指标和可离线打开的 `material-report.html` 滑块对比。显式设置非 `off` 的 `--material-atlas` 可只测该路径。记录的 `material_ms` 包含图集烘焙和回采，或直接材质求值；`pipeline_ms` 从 GBuffer 到色调映射，不含 CSM、上传和 Present。SDF 挖坑是专用测试夹具；P 键是材质涂刷，不修改 SDF。

新增 `voxel_material_atlas` 回归验证真实 GPU 装箱的排序、确定性、边界、两像素图块间距、TABI 的凹口及混合优化路径，以及共享边分区和大坐标近裁剪。它和原有测试一起由 CTest 执行；`--hardware` 可单独测试硬件 GPU。
