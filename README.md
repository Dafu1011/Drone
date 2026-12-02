# Drone

本仓库收录 CityAVOS 与 EmbodiedCity 仿真环境中的地图、覆盖预测、相机观测和任务记录代码，以及六个场景的地图与覆盖复核结果。

| 目录 | 内容 |
| --- | --- |
| `CityAVOS/` | Python 启动入口、目标搜索、实验配置与测试 |
| `map-sidecar/` | 地图界面、离线预测、AirSim 接口、六场景地图和验收记录 |
| `qwen/` | 本地视觉语言模型服务及启动脚本 |
| `EmbodiedCity/` | 上游模拟器的获取说明与使用条件 |

## 开始使用

在项目原用的 Windows Python 3.9 环境中，覆盖模块依赖见 `map-sidecar/coverage_mission/requirements.txt`。首次克隆到新目录后，先在本机重建地图索引。历史地图几何指纹包含开发机的校准文件路径。以下命令从随仓库提供的地图数据重新导出六场景地图，再启动离线预评估页面。

```powershell
cd map-sidecar
python -m coverage_mission.prepare_scene_maps --skip-predictions
cd ..
python CityAVOS/predict_main.py
```

打开 `http://127.0.0.1:8771/` 选择场景。AirSim 飞行需要另外配置模拟器。启用 CityAVOS 云端视觉模型时，请通过环境变量 `DASHSCOPE_API_KEY` 和 `DASHSCOPE_BASE_URL` 配置自己的兼容接口。本地模型、模拟器和部分历史启动脚本含原开发环境路径，使用前请核对。

- [覆盖预测、地图和执行说明](map-sidecar/PREDICTION.md)
- [六场景地图索引](map-sidecar/coverage_runs/scene-maps/catalog.json)
- [时间预算与覆盖面积对照](map-sidecar/coverage_runs/prediction-budget-comparison/20261126-160426/budget-comparison.json)
- [CityAVOS 依赖和模型权重获取方式](CityAVOS/readme.md)
- [EmbodiedCity 模拟器说明](EmbodiedCity/README.md)

发布内容包括六场景数值地图、地图复核所需的当前发布数据、主要影像以及代表性任务记录。完整城市图集、模型权重、模拟器安装包、运行缓存和原始历史日志单独保存在开发环境中。高分辨率整图可由对应影像瓦片重建。Grounded-SAM 的上游代码以 Git 子模块固定版本，需要该模块时运行 `git submodule update --init CityAVOS/GroundSAM`。
