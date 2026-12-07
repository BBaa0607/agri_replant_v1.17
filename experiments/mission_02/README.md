# mission_02：真实水稻田对靶补苗任务数据集

该目录保存真实 9,144 点大田水稻缺苗 KML（99.0 m × 49.5 m，行距 0.30 m，株距 0.21 m，主行向倾角 -2.11°，内含 3 条不可起降的内部田埂）及从中精选提取的 5 块代表性子区实验集（`Z1`–`Z5`）。

## 目录结构

```text
mission_02/
├── raw/        原始 WGS-84 实测 KML（navigation_map.kml，9,144 点）
├── zones/      5 块精选子区（Z1–Z5）各自独立的 field.yaml / missing_points.csv / targets.kml / map.svg
├── input/      默认首飞子区（Z1 低密首飞区）的标准输入，供 create_experiment.py 开箱使用
├── analysis/   全局卫星叠加图、缺苗密度热力图与行弯折诊断图（高清矢量 SVG）
└── runs/       每次 SITL、HITL 或实机飞行的自包含实验目录
```

## 5 块实测子区参数总览

- **仿真起飞点策略**：全部按地块就近设于**整块大田外侧宽阔水泥机耕道**（绝不占内部窄田埂）；
- **实机起飞点策略**：CUAV X7+ Pro 上电锁定 C-RTK 2P 后，以飞机真实所在位置作为动态起飞点。

| 子区 | 所属格田与定位 | 缺苗点数 | 行数 | 最大行弯折 | 仿真起飞点（局部 x, y / m） | 推荐 `field_min/max_along_m` |
| :---: | --- | ---: | ---: | ---: | :---: | :---: |
| `Z1` | 格田 1 西南 · 低密首飞区（默认） | 208 | 58 | 29.7 cm | `(-3.50, 7.00)` 西侧水泥路 | `-3.50` / `20.50` |
| `Z2` | 格田 1 西北 · 极高密压测区 | 1,372 | 72 | 31.6 cm | `(-4.50, 4.50)` 西侧水泥路 | `-4.50` / `20.50` |
| `Z3` | 格田 2 中南 · 极稀疏转场区 | 151 | 46 | 13.6 cm | `(10.00, -5.50)` 南侧水泥路 | `-0.50` / `20.50` |
| `Z4` | 格田 2 中北 · 中密斑块区 | 438 | 56 | 11.9 cm | `(-30.50, 15.50)` 西侧水泥路 | `-30.50` / `20.50` |
| `Z5` | 格田 4 东侧 · 密度梯度过渡区 | 878 | 76 | 21.9 cm | `(24.50, 8.00)` 东侧水泥路 | `-0.50` / `24.50` |

## 启动 PX4 v1.17 SITL 闭环实验示例

`Z1`（默认首飞子区，西侧水泥路起飞点）：

```bash
python3 tools/create_experiment.py mission_02 20261207_z1_sitl_001
tools/run_experiment.sh \
  experiments/mission_02/runs/20261207_z1_sitl_001 \
  sortie_id:=1 flight_altitude_m:=2.0 \
  depot_x_m:=-3.5 depot_y_m:=7.0 \
  row_axis:=east field_min_along_m:=-3.5 field_max_along_m:=20.5 \
  work_gap_threshold_m:=0.5 \
  simulate_drop:=true auto_start:=false
```

指定其他子区（如 `Z4` 中密斑块区，西侧水泥路起飞点）：

```bash
python3 tools/create_experiment.py mission_02 20261207_z4_sitl_001 \
  --input-dir experiments/mission_02/zones/Z4
tools/run_experiment.sh \
  experiments/mission_02/runs/20261207_z4_sitl_001 \
  sortie_id:=1 flight_altitude_m:=2.0 \
  depot_x_m:=-30.5 depot_y_m:=15.5 \
  row_axis:=east field_min_along_m:=-30.5 field_max_along_m:=20.5 \
  work_gap_threshold_m:=0.5 \
  simulate_drop:=true auto_start:=false
```

## 真实弯行跟踪支持说明

1. **C++ 规划层（`route_planner_node`）**：直接读取 `Z1`–`Z5` 的 `missing_points.csv`（含确认的 `row_id`、`plant_id`、`distance_to_depot_m` 与 `validation_flag=ok`），完成稀疏点筛选、行向 TSP 排序与多架次闭环拆分。
2. **Offboard 执行层（`agri_replant_bridge`）**：`build_flyby_route()` 采用三层行几何校验规范——整行全局横向跨度（`max_row_lateral_span_m=0.50`）、相邻点局部斜率（`max_row_local_slope=0.50`）与连续作业段内半行距横跳上限（`max_work_step_lateral_jump_m=0.15`），既放行真实稻田微弯折行，又能即时拦截 30 cm 相邻行串行误标；同时首尾切线对齐外延，并由 `RouteFollower` 自动构建弦长参数化 $C^2$ 自然三次样条，将向心加速度与加加速度一并纳入限时求解，确保速度、加速度、加加速度与 4 cm 投放精度全部达标。
