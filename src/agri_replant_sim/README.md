# agri_replant_sim

基于 `experiments/mission_02` 真实水稻田参数构建的 Gazebo Sim (`gz sim` Harmonic) 农田仿真世界与离线合批资产包。

## 设计要点

1. **直接复用 `mission_02` 真实参数**：整田 `99.0 m × 49.5 m`，行距 `0.30 m`，株距 `0.21 m`，主行向倾角 `-2.1089°`，WGS-84 锚点源自 `experiments/mission_02/zones/metadata.json`。
2. **三个竖条带建模为内部田埂（非缺苗点）**：原始 KML 在 `xf ≈ 24.55 / 49.25 / 74.10 m` 处的高密竖条带为田间分隔田埂（共剔除 1,595 个带内误标点），建模为高 `0.18 m`、带碰撞的隆起田埂，将整田划分为 4 块格田，仅在 4 块格田内保留真实缺苗空穴与 `r = 0.04 m`（4 cm 投放容差）靶点标记。
3. **无日照阴影的补苗专用光照**：关闭全局阴影和太阳倾角，仅使用正上方均匀无阴影平行光，聚焦无人机对靶补苗飞行与投放验证，同时显著提高渲染帧率。
4. **高性能静态合批**：约 6.8 万株水稻秧苗按 4 块格田合批为 4 个无碰撞 `.obj` 网格，确保 Gazebo Harmonic 实时率 `RTF ≈ 1.0`。
5. **严格遵守 PX4 v1.17 插件契约**：生成的 `.sdf` 世界默认不内嵌基础系统插件，避免覆盖 PX4 的 `server.config`；独立预览时通过 `config/standalone_server.config` 挂载基础插件。

## 重新生成世界文件

```bash
python3 src/agri_replant_sim/agri_replant_sim/generate_mission02_world.py --variants full Z1
```

可选生成其他子区（如 `Z2`–`Z5`）或叠加风扰实验：

```bash
python3 src/agri_replant_sim/agri_replant_sim/generate_mission02_world.py \
  --variants full Z1 Z2 Z3 Z4 Z5

# 例如叠加 2.5 m/s 东风（ENU）风扰
python3 src/agri_replant_sim/agri_replant_sim/generate_mission02_world.py \
  --variants Z1 --wind-mps 2.5 0.0 0.0
```

## 独立预览（不启动 PX4）

```bash
GZ_SIM_SERVER_CONFIG_PATH=/home/bb88/research/agri_replant_ws/src/agri_replant_sim/config/standalone_server.config \
GZ_SIM_RESOURCE_PATH=/home/bb88/research/agri_replant_ws/src/agri_replant_sim/models:/home/bb88/research/agri_replant_ws/src/agri_replant_sim/world \
gz sim -r mission02_paddy.sdf
```

> 在 Gazebo 右侧 Entity Tree 中可随时勾选显隐 `missing_target_markers`（4 cm 缺苗靶点圆盘）和 `zone_and_depot_overlays`（`Z1–Z5` 子区边界与水泥路停机坪）。

## 一键 ROS 2 Launch 启动（推荐）

支持**交互式终端菜单选择（场景/World + 机架）**与**命令行参数直传**两种模式；自动把无人机停放到该场景对应的水泥路起飞点，并可选一并拉起 `MicroXRCEAgent`，`Ctrl+C` 时自动清理残留 `gz sim`。

```bash
# 编译一次（如尚未编译 agri_replant_sim）
source /opt/ros/humble/setup.bash
source ~/research/px4_ros2_ws/install/setup.bash
colcon build --packages-select agri_replant_sim agri_replant_bridge --symlink-install
source install/setup.bash

# 1. 交互式菜单启动（按提示输入编号选择 World 场景与机架，自动对齐起飞点）
ros2 launch agri_replant_sim px4_sim.launch.py

# 2. 命令行直接指定场景与机架（适合脚本复现）
ros2 launch agri_replant_sim px4_sim.launch.py scenario:=mission02_z1 airframe:=gz_x500
ros2 launch agri_replant_sim px4_sim.launch.py scenario:=mission02_z3 airframe:=gz_x500_lidar_down
ros2 launch agri_replant_sim px4_sim.launch.py scenario:=mission02_paddy_z1 airframe:=gz_x500_mono_cam_down

# 3. 也可不编译直接通过文件路径启动
ros2 launch src/agri_replant_sim/launch/px4_sim.launch.py
```

> **起飞点一步闭环对齐说明**：`px4_sim.launch.py` 默认使用自由视角（不锁定无人机；如需跟拍可加 `follow_vehicle:=true`），并按 `config/sim_scenarios.yaml` 把无人机停在对应场景的起飞点（如 `Z1` 西侧水泥路 `(-3.5, 7.0)`），同时 `agri_replant_bridge` 已默认开启 `align_depot_to_initial_position:=true`，自动将任务起点 `DEPOT` 与 PX4 EKF2 初始停机位置对齐——启动终端会直接打印配套 `tools/run_experiment.sh` 指令，零偏移垂直起飞、精准过靶、原路降回停机坪。

## 挂载到 PX4 v1.17 SITL 运行（脚本/手动方式）

> **注意**：PX4 v1.17 的 `px4-rc.gzsim` 在启动 Gazebo 时会读取 `gz_env.sh` 里的 `PX4_GZ_WORLDS`（默认指向 `PX4-Autopilot/Tools/simulation/gz/worlds`），**不会**仅靠 `GZ_SIM_RESOURCE_PATH` 去其他目录搜索 `.sdf` 世界文件。

**推荐方式（一键按子区自动停靠对应水泥路起飞点并启动 PX4）：**

```bash
# 停在 Z1 西侧水泥路起飞点 (-3.5, 7.0) 并打开 mission02_z1.sdf（支持 Z1~Z5）
bash /home/bb88/research/agri_replant_ws/src/agri_replant_sim/scripts/start_px4_mission02.sh Z1

# 在整田坐标系 mission02_paddy.sdf 中停在 Z1 起飞点 (-2.5, 8.0)
bash /home/bb88/research/agri_replant_ws/src/agri_replant_sim/scripts/start_px4_mission02.sh Z1 full
```

**手动命令行方式（软链接一次后直接通过 `PX4_GZ_MODEL_POSE` 指定起飞点）：**

```bash
# 1. 将世界文件与模型资产软链接到本机 PX4-Autopilot 目录（默认指向 ~/research/PX4_Dev/PX4-Autopilot）
bash /home/bb88/research/agri_replant_ws/src/agri_replant_sim/scripts/link_to_px4.sh

# 2. 进入 PX4-Autopilot 目录，指定世界名与对应水泥路起飞点位姿启动
cd ~/research/PX4_Dev/PX4-Autopilot
# Z1 首飞区（局部坐标系西侧水泥路起飞点 x=-3.5, y=7.0）
PX4_GZ_WORLD=mission02_z1 PX4_GZ_MODEL_POSE="-3.5,7.0,0.02,0,0,0" make px4_sitl gz_x500

# 或整田坐标系（西侧水泥路 Z1 起飞点 x=-2.5, y=8.0）
PX4_GZ_WORLD=mission02_paddy PX4_GZ_MODEL_POSE="-2.5,8.0,0.02,0,0,0" make px4_sitl gz_x500
```

**备选方式（不改动 PX4 目录，双终端 Standalone 模式，方便直接看 Gazebo 日志）：**

```bash
# 终端 1：用 PX4 的 gz_env.sh 环境先单独拉起 Gazebo
cd ~/research/PX4_Dev/PX4-Autopilot
source build/px4_sitl_default/rootfs/gz_env.sh
export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH}:/home/bb88/research/agri_replant_ws/src/agri_replant_sim/models:/home/bb88/research/agri_replant_ws/src/agri_replant_sim/world"
gz sim -r -v 3 mission02_z1.sdf

# 终端 2：启动 PX4 SITL 接入已经打开的世界
cd ~/research/PX4_Dev/PX4-Autopilot
PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=mission02_z1 make px4_sitl gz_x500
```
