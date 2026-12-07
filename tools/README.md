# 实验工具

## 1. 创建实验目录

```bash
python3 tools/create_experiment.py mission_01 20261013_sitl_001
```

程序会复制本次使用的输入和参数快照，并建立 `planning`、`execution`、
`px4`、`qgc`、`ros` 和 `analysis` 目录。已经存在的实验编号不会被覆盖。

## 2. 启动实验

先启动PX4 SITL和Micro XRCE-DDS Agent，再运行：

```bash
tools/run_experiment.sh \
  experiments/mission_01/runs/20261013_sitl_001 \
  sortie_id:=1 flight_altitude_m:=2.0 \
  depot_x_m:=-0.4 depot_y_m:=0.0 \
  row_axis:=east field_min_along_m:=-0.4 field_max_along_m:=30.0 \
  simulate_drop:=true auto_start:=false
```

确认航线后，创建一个新的实验编号，把 `auto_start` 改为 `true`。ROS日志会
直接进入该实验的 `ros/`，规划和执行CSV分别进入 `planning/` 和 `execution/`。
实际使用的启动参数和计算机环境会自动写入 `config/launch_arguments.yaml`、
`config/environment.yaml` 和 `experiment.yaml`。

此入口直接调用 C++ 筛选器与 TSP 规划器，并保留所有被选中靶点及其 ID；
`planning/selection.csv` 记录每个原始点的保留/排除原因。Python E12 流水线只
用于离线基准复现。示例坐标仅适用于 mission_01，mission_02 必须先完成 KML 到
局部 ENU、行号与田界确认，并实测田外起飞点，再传入自己的坐标参数。`simulate_drop`
仅启用仿真投放模型，不能代替实机投放驱动。

当前 mission_01 的默认 `min_coverage:=0.95` 与 Python 基准一致，筛除 90 个
远处独立噪声点，保留 1,710/1,800 个点。行内相邻靶点超过
`work_gap_threshold_m:=0.3` 的空白段改以转场速度飞行；
`max_sortie_time_s:=460.0` 时 C++ 生成 16 架次，逐架离线轨迹最长约 378 秒。
这不是旧 E12 的 16 架次航线；旧版采用另一套航速及简化时间模型。
修改架次预算时使用启动参数
`max_sortie_time_s:=...`；规划器与执行器的 `work_speed_mps`、
`transit_speed_mps` 由同一组启动参数设置，避免时间估算口径不一致。

生成航线后，先对所有架次做只读预检：

```bash
python3 tools/check_mission01_cpp_route.py \
  --route-file experiments/mission_01/runs/20261013_sitl_001/planning/route_waypoints.csv
```

该检查核对筛选记录和 95% 覆盖率、每个被选中靶点是否恰好出现一次、每架次
是否闭环、执行端是否保留 C++ 顺序，并使用当前 `RouteFollower` 计算逐架轨迹
时长，再在理想跟踪条件下检查投放调度。通过此预检不等于
PX4 SITL 已完成飞行；仍需检查实际起降、轨迹跟踪与投放日志。

## 3. 收集PX4和QGC日志

飞行结束并让PX4/QGC完成日志写入后运行：

```bash
python3 tools/collect_flight_logs.py \
  experiments/mission_01/runs/20261013_sitl_001
```

工具只复制日志，PX4和QGC原目录中的文件不会被删除。自动判断不可靠时，使用
`--px4-log /绝对路径/flight.ulg` 和 `--qgc-log /绝对路径/telemetry.tlog` 明确指定。

## 4. 16 架次离线时间预估

先建立一个独立实验编号，再统计 Ubuntu 基准规划航线：

```bash
python3 tools/create_experiment.py mission_01 20261018_offline_estimate_all_sorties
python3 tools/estimate_all_sorties.py \
  --run-dir experiments/mission_01/runs/20261018_offline_estimate_all_sorties
```

每次运行请换用新的实验编号；工具拒绝覆盖已有统计结果。规划航线会快照到本次
`planning/route_waypoints.csv`，参数沿用本次 `config/offboard_params.yaml`，
结果写入 `analysis/sortie_estimates.csv`，来源和公式记录在
`analysis/estimate_manifest.json`。

`constant_motion_s` 是执行航线的 `作业距离/0.3 + 转场距离/2.0`；
`trajectory_motion_s` 使用当前 Offboard `RouteFollower` 的逐段限速、限加速度和
限 jerk 时间。`*_total_s` 另加 20 秒固定起降假设，不含真实起飞、等待、投放反馈
或环境扰动。统计只提供时间，不按 460 秒或 540 秒给架次分类。

注意：目前飞行节点另有独立的 `max_execution_duration_s=460` 加载检查；
离线预估不会改动或绕过这一检查。执行较长航线前需单独核对节点参数与任务安排。
