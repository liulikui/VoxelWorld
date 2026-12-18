# Ecology Ctrl+3 雪坡交互对比

| 修复前（`38ac128`） | 修复后 |
| --- | --- |
| ![修复前的雪坡与雪槽](../snowpack/after.png) | ![修复后的雪坡与雪槽](after.png) |

两次采集都使用 RTX 4070 Ti SUPER、原生 DX12、768×432 分辨率和单 Invoker，关闭 WARP 和 DX12 Debug Layer。使用同一组移动输入和跟随相机设置。积雪厚度影响移动速度，画面终点各自对应实际走到的位置。

| 走到终点后的测量 | 修复前 | 修复后 |
| --- | ---: | ---: |
| 接触点积雪厚度 | 122.2 cm | 92.0 cm |
| 雪槽下凹 | 59.0 cm | 53.2 cm |
| 雪沿隆起 | 16.5 cm | 19.7 cm |

单独的双地形页测试在接缝两侧分别测到 20.5 cm 和 15.9 cm 的凹陷。

复测命令

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --capture-live-snow results-snow-edges --flight-resolution 768x432 --invokers 1 --voxel-density 1 --sdf-threads 8
```
