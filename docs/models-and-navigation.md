# 模型体素与地面寻路

独立模型查看器（`VoxelModelViewer.exe`）、模型体素化档位、场景内摆放与区域地面导航。模型与地形共用的碰撞查询见 [collision.md](collision.md)。

## 独立模型查看器

`VoxelModelViewer.exe` 可以检查内置树木、灌木、岩块，也可以用 **Open OBJ** 打开封闭网格。拖动鼠标环绕，滚轮改变距离。**Source mesh** 显示原网格，内置植被可以单独切换渲染 LOD 和风动。**Voxel surface** 显示 HashDAG 零等值面，**Voxel slice** 可以沿 X、Y、Z 轴移动切片，蓝色表示实心格，橙色表示表面格。

在 **Finest** 和 **Coarsest** 输入模型局部体素间隔（米），点击 **Apply** 后由后台重建。**Voxel LOD** 按二倍间隔选择档位。底栏显示实际间隔、砖块数、体素内存和预览三角形数。树、灌木的体素预览显示木质碰撞体，原网格视图可以查看完整叶片。查看器参数作用于当前预览。场景导入时可用 `--model-spacing` 和 `--model-coarsest-spacing` 设置相同参数。

```powershell
.\build-windows-native\Release\VoxelModelViewer.exe
.\build-windows-native\Release\VoxelModelViewer.exe .\examples\voxel-models\bridge.obj
.\build-windows-native\Release\VoxelModelViewer.exe --capture results-model-viewer
```

目前支持封闭的 Wavefront OBJ，单位为米，局部 +Z 朝上。三角面和凸多边形面可直接导入，凹面和非平面面先三角化。可以用 `examples/voxel-models/bridge.obj` 和 `doorway.obj` 测试上下层和门洞。

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --terrain mars --clipmap off --voxel-density 0.0625 --model-scene mars.vmodels
```

打开 Controls 页可查看按键。F5 导入，F6 在画面中心指向的地面摆放，F7 拾取实例，F8 移动选中实例，F9 旋转，F10 等比缩放，Delete 删除。按住 Ctrl 使用 F6 或 F8，可在相机前 5 m 摆放。按住 Shift 反向旋转或缩小。Ctrl+S 保存实例 ID、变换和资产路径，重新启动时用 `--model-scene` 加载。模型体素按需生成，源 OBJ 依然由场景文件引用。

模型以局部坐标下的 32³ 单元砖块存储，实例共享资产的同档 HashDAG 和提取网格。世界用相交地形块的最细间隔为整个实例选档，最细和最粗局部间隔由 `--model-spacing`（默认 0.0625 m）与 `--model-coarsest-spacing`（默认 0.25 m）设置。没有相交地形需求，或相交地形间隔大于 8 m 时，对应实例释放对体素的引用。最后一个引用释放后，下次使用该档时从源模型重建。模型和地形按同一批发布。查看器对靠近相机的模型复用 DX12 顶点页，仅在入驻、切换 LOD、变换或选中状态改变时上传。

模型体素覆盖不到已登记的实例时，穿过其包围盒的查询可以返回 `Unresolved`。`Hit::instance` 在命中时返回持久实例 ID，值为 0 表示地形。同距接触按地形优先、模型 ID 较小优先处理。薄墙和临界宽度通道需要以资产的最粗碰撞档验证。

F11 分两次拾取起终点，显示 30 m 内的区域寻路预览，F12 清除。地面导航从地形和模型的统一碰撞场提取多层可走面，用胶囊验证净空、台阶和移动段。每个 8×8 导航簇缓存边界通行信息和簇内路径，局部碰撞版次变化时复用未受影响的采样与边。未驻留或精度不足的区域会使无法确定的路线返回 `Pending`。

无窗口调用用世界坐标（米）传入起终点。`voxel_world` 会沿区域走廊请求地形和模型，并把路径写到 `navigation-path.csv`。状态保存在 `navigation.txt`，退出码 0、2、3 分别对应找到路径、等待数据、区域内无路。C++ 可以持有 `GroundNavigation` 重复查询同一区域并复用缓存。这一版的导航以明确给定的区域为范围，整颗星球的远距离路线仍需要跨区域门户图。

```powershell
.\build-windows-native\Release\voxel_world.exe --terrain mars --voxel-density 0.0625 --model-scene mars.vmodels --nav-from $startX $startY $startZ --nav-to $goalX $goalY $goalZ --out results-nav
```
