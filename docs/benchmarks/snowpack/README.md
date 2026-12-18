# Ecology Ctrl+3 厚雪对比

| 改动前 | 改动后 |
| --- | --- |
| ![改动前的雪槽](before.png) | ![改动后的深雪槽和隆起的雪沿](after.png) |

两版都在 RTX 4070 Ti SUPER 上用原生 DX12 运行，分辨率为 768×432，使用 1 米体素档位和单 Invoker，关闭 WARP 和 DX12 Debug Layer。两版使用相同的跟随相机设置和移动输入序列。厚雪增加了移动阻力，所以两张图的终点略有不同。

| 深度缓冲读回 | 改动前 | 改动后 |
| --- | ---: | ---: |
| 雪槽下凹 | 18.8 cm | 59.0 cm |
| 雪沿隆起 | 5.7 cm | 16.5 cm |

复测命令

```powershell
.\build-windows-native\Release\VoxelWorldViewer.exe --capture-live-snow results-snow --flight-resolution 768x432 --invokers 1 --voxel-density 1 --sdf-threads 8
```
