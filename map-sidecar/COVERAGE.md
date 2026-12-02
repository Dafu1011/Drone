# 动态视角规划与限时区域排查

更新：2026-11-07。双击 `Run-Coverage.cmd`，访问 http://127.0.0.1:8770 。系统基于现有外部五层地图，默认载入 **01 核心南区**，优化时间预算内深度确认的去重地面覆盖面积。

## 四阶段

| 阶段 | 已实现功能 | 主要代码 |
|---|---|---|
| 1 可见性融合 | 2.5D Viewshed 遮挡、OpenCV projectPoints 投影、成像质量、实测 DepthPlanar 确认 | `coverage_mission/m1/` |
| 2 涂鸦地图 | 基础、高度、地面分区、难度、覆盖五层；原始瓦片；实际/计划航迹；逐帧回放 | `district.py`, `district_mission.py`, `web/` |
| 3 动态补扫 | 新增面积/耗时评分、双视点前瞻、换位/抬高/转向、视点去重、A*、逐段返航预算 | `planner.py`, `mission.py`, `airsim_adapter.py` |
| 4 验收 | 合成三策略对比；实际 AirSim 连续飞行、原始深度、真实位姿、碰撞与返航判据 | `benchmark.py`, `live_acceptance.py`, `verify_browser.py` |

Viewshed 使用本地高度场 supercover 视线遍历，不依赖 GRASS 可执行程序。预测范围 = 几何可见 ∩ 相机视场 ∩ 质量门限；真实扫描还需四个相邻深度像素通过校验。预建图不计扫描，扇形不直接涂绿。

## 南区范围和清晰度

ENU 边界：E −6100～−2900 m，N 4900～7000 m，总面积 **6,720,000 m²**。NED 转换为 E=y、N=x、U=−z。

| 数据 | 分辨率与用途 |
|---|---|
| 原始影像 | 176 块 0.1 m 栅格；4096×4096 实际采集投影成瓦片；放大直接加载原始 PNG，不做 2048 整区压缩或 AI 放大 |
| 显示金字塔 | 整区 1 m、中等缩放 0.25 m、近景 0.1 m；共 528 块 |
| 地面掩膜 / 实测覆盖 | 0.5 m；实际细格稀疏累计，单格 0.25 m² |
| 全区规划概览 | 10 m 保守最大表面聚合，用于候选收益与概览 |
| 局部避障 | 通常 1 m；长距离回程窗口按内存上限保守降采样；执行仍检查安全间距 |

**0.1 m 是影像栅格间距，不是全区定位误差承诺。** 点击“超清查看无人机 / 验收位置”进入原始瓦片，角标显示实际加载级别。绿色已扫，黄色当前遮挡且未扫，灰色未知/待校准，其余保留底图。历史绿色不会因转向撤销。点击地图查询 0.5 m 细格，不把 10 m 概览格整体当成已扫。

## 地面目标掩膜校准

南区已替换原 Scene 预览的平地常数与高度阈值：
1. 将原始 DSM 保守聚合至 0.5 m，保留有效深度支持比例。
2. 渐进形态学估计地形，结合坡度、粗糙度、高程残差，划分地面候选、非地面、未知。
3. 未知区保留在目标分母中，不因预测可见而涂绿。
4. 实际深度反投影与地面对应，交错样本分为拟合/留出验证；仅向有足够观测支持的瓦片应用垂直偏移。
5. 验收后重新采集独立帧，用已有修正算绝对误差；`after` 不重新拟合并应用修正。

全区地面候选 4,217,702.75 m²，非地面 1,961,141.75 m²，未知 541,155.5 m²；排查分母 **4,758,858.25 m²**。跨瓦片周边低地形锚点复核将 34,038.5 m² 缺少地形支持的高平面转为未知，目标分母不变。以 `data/coverage-district01/manifest.json` 为准。

起始道路实测校准偏移约 −0.8164 m；7,782 个留出样本的 P95 残差约 0.0349 m。它只支持被观测瓦片的局部几何校准，**不代表全区语义准确率、全区定位精度或树下/室内地面真值**。`groundVerified=false` 保留这一边界。

## 建筑背面盲区

看不到的地面保持未扫/遮挡。规划器评估换位后新增可见地面，沿安全路径移动，再用真实深度确认。原地转动不能穿透楼体；高度上限内无法越过高楼时，需要沿楼侧走廊到另一侧。

实测发现部分碰撞体高于俯视渲染 DSM，失败碰撞记录保留。因此连续飞行采用保守通道：**非地面和未知列禁止飞越，不根据未验证屋顶高度推断可越顶**。模型是静态 2.5D，不支持动态障碍预测或多层室内空间。候选搜索不保证全局最优；未找到收益不代表永远不可见。

## 启动和真实飞行

```powershell
.\Start-Coverage.ps1
.\Start-Coverage.ps1 -NoBrowser
```

默认加载校准南区，无南区数据才回退合成场景。启动器不自动起飞。合成单楼、街区仍可从下拉菜单选择。

“只读观测”核对场景指纹并读取实际相机位姿、FOV、DepthPlanar，不发送飞行控制。“执行连续飞行”要求无人机已起飞且位于已知安全走廊。外部任务占用 API 时拒绝接管，本模块自己的悬停通过短时交接记录继续。

独立线程持续发送三轴速度指令，外部位置闭环控制水平与高度；图像采集和规划不暂停控制。每段检查实际到点、航向、碰撞和返航余量。任务停止/失败/完成后持续悬停，点击“结束后降落”才释放 API。不要在空中强杀服务，打包版模拟器释放 API 后可能下落。

```powershell
python -m coverage_mission.cli --mode observe --region District01 --budget 180
python -m coverage_mission.cli --mode fly --region District01 --budget 180 --max-altitude 60
```

CLI 飞行结束后降落；降落失败则保持进程悬停，Ctrl+C 重试降落。不要同时从网页和 CLI 控制同一无人机。

## 真实仿真验收

端口：AirSim 41451、覆盖页面 8770、原五层地图 8765、只读桥接 8766。初始化将仿真无人机放到校准道路起点，再实际起飞。初始化/诊断重置和恢复移动单独记录，均排除在任务轨迹与覆盖外；任务执行过程中不调用 simSetVehiclePose 或 simSetKinematics。

```powershell
# 服务已启动且没有其他控制任务时，一键准备、飞行、复测和降落
python -m coverage_mission.live_acceptance run --budget 180 --max-altitude 60
# 无其他控制任务时初始化；随后立即从页面接入连续飞行
python -m coverage_mission.live_acceptance prepare
# 局部校准，会更新有观测支持的瓦片
python -m coverage_mission.live_acceptance capture --label airborne
# 任务结束后独立复测和生成验收报告
python -m coverage_mission.live_acceptance finalize
python -m coverage_mission.verify_browser
```

报告：`coverage_runs/district01-live/acceptance.json`，以 status 和逐项判据为准。要求真实控制、任务完成、无新碰撞、预算内、返航误差 <3 m、连续水平移动 ≥20 m、≥10 个不同时间戳深度帧、实测面积 ≥1000 m²、独立局部地面 P95 误差 <0.4 m。

2026-11-07 实际通过任务 `20261107-113441-0596d0c9`：用时 158.53 / 180 s，48 帧，连续遥测航程 143.92 m（水平 95.35 m），已扫 10,811.5 m²，全区分母覆盖率 0.22719%，无新碰撞，返航误差 0.061 m。返航后独立深度地面复测 12,248 个对应点，不重新拟合的绝对 P95 为 0.2851 m。修订全区掩膜后，已扫的 43,246 个细格仍全部为地面候选；原飞行掩膜另存 `ground-mask-during-flight.json`。

其中 1,434 m² 为先前被模型判为遮挡、后来由实际深度确认的区域；955 m² 的确认发生在水平换位 ≥5 m 之后。详见 `blindspot-recovery.json`。降落回归另行记录，不计覆盖：最终稳定 LandedState=0，已解除武装，API 控制=false。打包版标准 land 指令曾停在空中，南区降落现采用低速闭环和实际接地/稳定速度联合确认。

证据包含 mission.json、相机 PNG、原始深度 NPZ、每帧时间戳和位姿、控制指令/实际位置遥测、页面截图。失败尝试保存在各自任务 ID 的 JSON，不覆盖成通过。一次 180 秒试验验证局部闭环，**地图扩展到全南区不等于已飞完 6.72 km²**；覆盖率始终使用全区目标分母。

## 回归测试与接口

```powershell
python -m unittest coverage_mission.test_system coverage_mission.test_district
node --test tests/*.test.mjs coverage_mission/web/replay.test.mjs
python -m coverage_mission.benchmark --budget 120
```

Python 27 项、Node 18 项涵盖盲区、深度确认、地面/屋顶/未知、坡度、细格面积、保守避障、视点去重、预算、HTTP 和回放。浏览器验收使用独立无头 Edge，依赖安装在 coverage_runs/test-runtime，不读取用户浏览器配置。最近实测可从 http://127.0.0.1:8770/?replay=latest 打开；页面明确标记为历史回放。

| 接口 | 用途 |
|---|---|
| GET /api/coverage/world、state | 地图、覆盖、航迹与控制线程状态 |
| GET /api/coverage/district-map | 全区范围、校准统计、528 块瓦片索引 |
| GET /api/coverage/district-tile?id=...&layer=... | 原始 RGB / 高度 / 难度 / 掩膜 / 未知瓦片 |
| GET /api/coverage/district-point?x=...&y=... | 0.5 m 分区和高程查询 |
| POST /api/coverage/configure | 新任务，source 支持 District01 |
| POST /api/coverage/start、step、pause、stop | 任务控制 |
| POST /api/coverage/live | camera / vehicle / port / control |
| POST /api/coverage/land | 结束后降落并释放 API |
| GET /api/coverage/export | 暂停或结束后的完整回放 |
| GET /api/coverage/live-evidence、live-camera | 验收报告、真实相机画面 |
| POST /api/coverage/compare | 合成三策略×两场景实验 |

HTTP 仅监听 127.0.0.1，拒绝跨域控制及非 JSON 写请求。每 20 帧保存检查点，结束/异常再保存。实际墙钟计入 RPC、图像计算、规划；不是硬实时系统。

API 与深度口径参考：[AirSim Image APIs](https://microsoft.github.io/AirSim/image_apis/)、[AirSim API 文档](https://microsoft.github.io/AirSim/api_docs/html/)。
# 目标搜索与限时实验更新

限时目标搜索的新入口、停止条件、3／5／10 分钟实验口径及真实验收边界见 [SEARCH_EXPERIMENTS.md](SEARCH_EXPERIMENTS.md)。旧覆盖任务和此前实飞证据继续保留；它们不能代替目标搜索验收。

