# mission_01：E12 M08任务与实验数据

该目录集中保存任务输入、不可变基准和每次新的飞行实验，与 `src/` 下的
算法代码完全分离。

- `input/missing_points.csv`：1,800个已验证的M08缺苗点；
- `input/field.yaml`：场景尺寸、Depot和ENU坐标约定；
- `baseline/e12/imported_windows/`：Windows端
  `20260927T_E12_M08_SDBSCAN` 原始基准结果；
- `baseline/e12/ubuntu_reproduction/`：Ubuntu端完整流水线复现结果；
- `runs/<run_id>/`：以后每次SITL、HITL或实飞的自包含实验目录。

两套基准的 `route_waypoints.csv` 内容不同，因此必须保持在各自目录中，不能
合并或互相覆盖。任务级 `input/` 也不直接写入运行结果；创建实验时会把输入
复制到该次运行的 `input/`，从而保留精确快照。

ROS2 规划节点默认选择 `sortie_id: 1`，其路线含 113 个服务点、起点和
终点两个 `DEPOT` 航点。使用参数 `sortie_id:=N` 可在 SITL 中选择其他架次。
