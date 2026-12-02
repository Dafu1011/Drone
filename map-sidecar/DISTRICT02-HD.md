# 02 核心北区高清地图

范围：原始 AirSim NED X（北向）7000～12100 米，Y（东向）-6100～-2900 米，面积 16.32 平方公里。目标 0.1 米网格，等效整区 32000×51000 像素，采用 416 个带重叠的 4096×4096 RGBD 采集块。01 区及六场景数据保留在新版本中。

网页 http://127.0.0.1:8765/ 刷新后，在“高清区域定位”选择“02 核心北区 · 全范围”。状态显示本区完成块数 / 416。采集期间未完成位置仍显示旧底图；放大后按需加载高清数据。

后台采集日志：data/district02.log；错误日志：data/district02-error.log；当前状态：data/atlas-job.json。

新缓存目录：data/atlases/atlas-7ddafcd9dbd1-v9/。完成后自动生成 district02.zip（02 区专用成果），district02/index.json（坐标与有效覆盖统计），district02/*-overview-0.5m.png（6400×10200 概览），以及 atlas.zip（完整缓存）。原始 0.1 米成果以瓦片存储，概览不是原始分辨率。

关闭网页不停止采集；保持电脑与独立采集仿真运行。中断后正常启动 Run-Live.cmd 将优先恢复 v9，或手动运行：

```powershell
& 'C:\hjy\software\anconda\envs\airport\python.exe' -u .\ensure_atlas.py --district02
```

采集仅控制独立的 41454 端口 ComputerVision 实例，不控制 41451 端口任务无人机。网格间距不是绝对测量精度；简化模型保持原貌，遮挡缺口保留未知，不虚构纹理，不计入任务搜索覆盖。
