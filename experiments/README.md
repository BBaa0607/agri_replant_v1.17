# 实验数据区

`experiments/` 只保存实验输入、基准结果和每次运行产物；算法和ROS节点只保存在
`src/`。每个 `runs/<run_id>` 都是一个独立、不可覆盖的实验单元。

```text
mission_XX/
├── input/       任务级原始输入
├── baseline/    已确认的基准实验
└── runs/        每次SITL、HITL或实飞实验
```

不要手工复用已有 `run_id`。使用 `tools/create_experiment.py` 建立新实验，使用
`tools/run_experiment.sh` 启动，最后使用 `tools/collect_flight_logs.py` 归档PX4和
QGC日志。
