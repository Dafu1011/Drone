# 飞行录像与决策排查

在项目的 AirSim Python 环境中运行：

```powershell
python main.py --task 1 --record-video --video-fps 5 --video-camera 1
```

不指定 `--task` 时使用原有批量任务范围。录像默认关闭，摄像头默认使用与导航 RGB 相同的 `1`。录像使用独立 AirSim RPC 连接，在导航循环中持续采集，包括模型思考期间；不会修改运动方式。

每次任务生成独立的 `output/experiemnt_data/ours/runs/task_<ID>_<时间>_<随机后缀>/` 目录（测速模式以程序的 result_output_dir 为准）：

- `flight.mp4`：开启录像后生成的相机视频。
- `frames.jsonl`：每帧实际采集时间与模拟器时间戳。视频按指定 FPS 播放；若采集速度不足，播放时长会短于实际运行时间。
- `recording.json`：录像状态、帧数及错误。摄像头或编码失败只停止录像，不中断导航。
- `rgb_image_N.png`、`depth_image_N.png`：本次运行的观察图，不再被其他任务覆盖。
- `progress.json`：正常结束、Python 异常或 Ctrl+C 时保存动作、位姿与决策审计。强制杀进程或断电不能保证收尾保存。

任务结果 JSON 新增 `run_directory`、`video`、`decision_history`。每次模型响应记录原文、标准化动作和合法性；请求异常记录错误。重试耗尽的终止原因改为 `llm_action_failed`，不再与 `llm_stop` 混用。既有结果不会自动回填这些信息。

当前 `MovetoPose` 使用 `simSetVehiclePose` 直接设置位姿，因此视频会看到跳变。这是实际模拟画面录像，不是连续动力学飞行，也不是插值轨迹动画。既往运行没有保留的视频帧无法从轨迹 JSON 还原。

验证：`python -m unittest discover -s tests -p test_recording_and_decisions.py -v`。测试使用模拟 AirSim 响应和真实 OpenCV 编码/解码；真实场景仍需运行上面的命令验证。
