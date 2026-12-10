# 开题报告研究现状与已有工作基础素材（顶刊图表规范版）

**课题方向**：大田水稻对靶补苗重型无人机平台搭建（基于 PX4 二次开发）与动力学一致路径规划  
**整理日期**：2026-12-08  
**目录文件清单**：
- 5 张农业工程顶刊标准图表（**600 DPI PNG** 供 PPT/Word 插入 + **矢量 SVG** 供无损编辑与论文投稿）：`figures/fig1_field_five_zones.{png,svg}` ～ `figures/fig5_z1_closedloop_real_flight.{png,svg}`
- 5 张顶刊标准三线表（可直接在 Windows 浏览器打开并 `Ctrl+C → Ctrl+V` 贴入 Word/PPT）：[tables_academic_threeline.html](tables_academic_threeline.html)
- 可复现 Python 数据提取与出图脚本：`scripts/extract_opening_plot_data.py`、`scripts/opening_plot_data.json`、`scripts/plot_opening_figures.py`、`scripts/plot_z1_closedloop_verification.py`、`scripts/z1_closedloop_plot_cache.json`（重绘命令：`MPLCONFIGDIR=/tmp/mpl python3 -s docs/opening_proposal/scripts/plot_opening_figures.py` 与 `plot_z1_closedloop_verification.py`）

> **学术严谨性与证据边界声明**：本文严格区分**实机地面无桨调试进展**与**高保真软件在环（SITL，E3 级）仿真验证数据**。目前实机已完成整机装机与两轮无桨测试诊断，尚未开展装桨首飞；闭环仿真中的对靶抛投采用 `simulate_drop = true` 的理想弹道假设（无侧风与下洗气流），用于定量验证规划最优性、重型机轨迹跟踪与姿态稳定性，后续实机物理抛投精度将在实飞与机构台架标定阶段（E4/E5）补齐。

---

## 一、重型对靶补苗无人机实机搭建与地面调试进展

### 1.1 当前阶段定位

目前已完成 **2.37 m 级百公斤重载四旋翼对靶作业平台** 的整机机械装机、动力/飞控/导航/遥控链路电气集成、PX4 v1.17.0 固件参数基线配置及两轮无桨地面/户外测试诊断；遵循重型无人机外场安全规范，**尚未开展装桨首飞**，正针对无桨测试暴露的结构共振与安全保护项执行整改复测（详见 [表 1](tables_academic_threeline.html)）。

### 1.2 无桨地面/户外测试与诊断整改成果

基于两次无桨飞行日志（`log_14` `STAB` 模式 `70.65 s` 与 `log_15` `POSCTL` 模式 `192.45 s`，全程 0 丢包），系统验证与整改结果如下：

1. **已验证通过项**：
   - 飞控 5 V 轨（`5.05–5.12 V`）、3.3 V 轨（`3.33 V`）、CPU 负载（`37%`）、RAM（`39%`）及 18 通道遥控链路（0 失联）全面健康；
   - `STAB` 模式下三轴打杆四电机增减速方向及 `POSCTL` 模式下 7 次人工抬机架的闭环纠偏力矩方向 **100% 正确**；
   - 户外空旷场景 C-RTK 2P 双天线搜星 `31–38` 颗、`HDOP = 0.50`，`estimator_aid_src_gnss_yaw` 稳定融合（创新量 `±1.5°`、`test_ratio ≤ 0.01`）。
2. **排查定位并已整改的 5 类问题**：
   - **结构共振**：定位空转俯仰陀螺 **`29–33 Hz`** 共振峰（`accel_vibration_metric = 4.63–5.04 m·s⁻²`）源自机头悬臂塑料底板弯曲模态及紧绷线束硬桥接，制定底板刚度加固 + 线束去应力 + `IMU_GYRO_CUTOFF = 20–30 Hz` 联合整改方案；
   - **纯双天线停磁规范化**：关闭受 18S 百安级大电流母线强磁干扰的内外罗盘（`SYS_HAS_MAG = 0`、`COM_ARM_WO_GPS = 0`），彻底消除原 `154°–178°` 航向告警；
   - **重型机安全保护补齐**：配置急停 `RC_MAP_KILL_SW`、一键返航 `RC_MAP_RETURN_SW`、低电阶梯保护（`COM_LOW_BAT_ACT = 2/3`）、电压推力补偿（`MC_BAT_SCALE_EN = 1`）与首飞倾角限制（`MPC_TILTMAX_AIR = 20°–25°`）；
   - **几何与杆臂修正**：修正 `CA_ROTOR0_PX` 5 mm 偏差（`0.790 → 0.785`），完成水平面校准（消 `+0.85°` 滚转偏置），明确以重心（CoG）为原点补齐约 `50 cm` 的 GPS-IMU 杆臂偏置；
   - **电流极性排查**：定位空转电流读数符号反向（`-47.4 A`），纳入二次无桨复测验收。
3. **装桨首飞前 4 项硬性量化验收门槛**：（1）`accel_vibration_metric < 1.5 m·s⁻²` 且 `29–33 Hz` 峰显著衰减；（2）电池电流随油门单调为正；（3）Kill Switch 触发后 4 路 PWM 瞬时归 `1000 μs`；（4）户外双天线锁星机头朝向与 QGC 指示一致。

---

## 二、面向大型重载无人机的五级动力学一致路径规划与控制算法

针对 `2.37 m / 85–108 kg` 重型机在大田水稻补苗中面临的**航时预算失真、固定短阈值碎切段、行间折返与碎尾架次、低带宽姿态环（$\tau_{\text{att}} \approx 285\text{ ms}$）与弯行滞后脱靶** 4 类核心痛点，提出五级动力学一致规划与控制架构：

1. **稀疏靶点覆盖率筛选**：保留 `≥ 95%` 缺苗靶点，剔除最远端极孤立 5% 噪点，避免极高边际空驶代价；
2. **动力学解析临界行内合并 $g^*$**：联立连续作业与“刹停–转场–稳态”的精确时间方程，由重型机动力学包线唯一解析导出临界合并间距（`gz_5620` 7 段 S-Curve 对应 $g^* = 1.74\text{ m}$），辅以三层几何安全校验避免跨行误合，压缩 `47.2%` 无效启停；
3. **端点感知 2-状态 Viterbi DP + 2-Opt/Or-Opt(1) 行间路由**：以全对行端点 $2\times 2$ 真实动力学转场时长表为权重，在 $O(M)$ 内精确求解最优正反向组合；相对元启发式（GA/ACO）或强化学习，确定性可复现、无跨田块泛化风险，单区 C++ 求解仅 **`24–44 ms`**；
4. **三层字典序精确 DP 均衡架次划分**：优化目标 $\min(K,\;\max_k T_k,\;\sum_k T_k)$（约束 $T_k \le 460\text{ s},\;N_k \le 200$），彻底消除贪心切分产生的“5 点/16 点碎尾架次”与超航时违约；
5. **85 kg 带宽匹配 7 段 S-Curve + 弯行 $C^2$ 样条向心限速 + 各向异性稳态门控**：
   - 将转场与作业加加速时间 $t_j$ 匹配至重型机姿态时间常数 $\tau_{\text{att}} \approx 0.285\text{ s}$（转场 $t_j = 0.88\text{ s} \approx 3\tau_{\text{att}}$，作业 $t_j = 0.40\text{ s} > \tau_{\text{att}}$），使主作业段全程处于零切向加速度近水平巡航态；
   - 对弯行 $C^2$ 三次样条施加统一时间伸缩约束 $a_{\text{lat}} = \kappa v^2 \le 0.025\text{ m}\cdot\text{s}^{-2}$（C++ 规划端同步离散三点 Menger 曲率限速）；
   - 入行稳态门控严格控制跨行误差（`≤ 2.5 cm, v ≤ 0.04 m·s⁻¹`）、适度放宽沿行误差（`≤ 10 cm`）。

---

## 三、真实水稻田五分区实验设计与仿真环境标注

基于真实测绘的 `99.0 m × 49.5 m`（9,144 个原始缺苗点）水稻田导航图，滤除 3 条田内田埂误检点后，按缺苗密度、行弯折度与外侧水泥机耕道进场方位精选 **5 块典型试验田块（Z1–Z5）**，并在 **Ubuntu 22.04 + ROS 2 Humble + PX4 v1.17.0 + Gazebo Harmonic 8.15.0** 中构建与实机 1:1 参数映射的 85 kg 重型机数字孪生模型 `gz_5620`（详细参数见 [表 2 与表 3](tables_academic_threeline.html)）。

![图 1 真实大田水稻缺苗分布与 5 个典型试验田块（Z1–Z5）空间布局](figures/fig1_field_five_zones.png)

> **图 1** 真实水稻田（99.0 m × 49.5 m）滤埂后缺苗点空间分布、田内禁降田埂、外围水泥机耕道及 5 个典型试验田块（Z1–Z5）与场外起降点（D-Z1～D-Z5）布局示意图。  
> **Fig. 1** Spatial distribution of filtered missing-seedling points in the real paddy field (99.0 m × 49.5 m), internal raised bunds (no-landing barriers), outer concrete farm roads, five representative test zones (Z1–Z5), and off-field concrete-road depots (D-Z1–D-Z5).

---

## 四、定量实验结果与机理分析

### 4.1 Z2 极高密压测区四阶段闭环消融与全局规划效益

在最具挑战性的 **Z2 极高密弯行压测区**（1,372 点，密度 `4.57 点/m²`，最大弯度 `31.6 cm`）开展 `run01 → opt1 → opt2 → opt2b` 四阶段控制变量闭环消融（完整数据见 [表 4](tables_academic_threeline.html)）：

- **航时与起停收益**：`run01` 首架次 `460.25 s` 直接踩穿 460 s 续航上限且全区 6/11 架次违约；`opt2b` 降至 `382.40 s`（省 `77.85 s`）、入行稳态停顿由 `54` 次压缩至 `22` 次（`-59.3%`，0 超时），C++ 航时预报相对误差仅 **`0.15%`**（偏差 `0.54 s`）；
- **抛投姿态与动力学负载**：`opt2` 因未匹配 85 kg 低带宽姿态环导致加速度峰值飙升至 `1.50 m·s⁻²`、单点激励积分升至 `0.86 m²·s⁻³`；`opt2b` 引入带宽匹配与弯行曲率限速后，加速度峰值回落至全历史最低 **`0.97 m·s⁻²`**（`-35.3%`），单点激励积分骤降 **`-46.5%`**（`0.46 m²·s⁻³`），抛投瞬时倾角中位数低至 **`0.22°`**（`69.8% ≤ 0.5°`、最大 `2.05°`）；
- **五区全局规划效益（2,899 靶点）**：总架次由 `32` 架次（12 次超限）减至 **`26` 架次（`-18.8%`，0 超限）**，总飞行耗时由 `215.4 min` 降至 **`171.7 min`（`-20.3%`，省 `43.7 min`）**，总起停稳态次数由 `1,352` 次减至 **`714` 次（`-47.2%`）**。

![图 2 Z2 极高密压测区四阶段闭环消融与五区全局规划效益对比](figures/fig2_z2_4stage_ablation.png)

> **图 2** `gz_5620`（85 kg）重型机在 Z2 极高密区的四阶段闭环消融与五区全局规划效益对比。(a) Z2 首架次时长分解与启停稳态次数；(b) 抛投瞬时机身倾角分布及近水平（≤0.5°）占比；(c) 水平加速度峰值与单位靶点激励积分 $\int a^2\mathrm{d}t/N$；(d) 五试验区（2,899 靶点）总架次 $K$、超限情况与总作业时长。  
> **Fig. 2** Four-stage closed-loop ablation in zone Z2 on the 85 kg `gz_5620` platform and global five-zone planning gains: (a) sortie-1 duration breakdown and settle-stop counts; (b) fuselage tilt distributions at drop triggers; (c) peak horizontal acceleration and per-target kinetic effort $\int a^2\mathrm{d}t/N$; (d) total sorties $K$, budget violations, and total flight duration across all five zones (2,899 targets).

### 4.2 弯行向心加速度限速治愈急弯脱靶的物理机理验证

为定量揭示 `opt2b` 治愈 `opt2` 急弯漏抛（5/5 全部命中）的物理机理，提取了 Z2 第 18 行最大曲率弯道段（`Z2_R18_P0424`～`P0428`，其中 `P0426` 处曲率 $\kappa = 0.772\text{ m}^{-1}$）的 Gazebo 真值轨迹与速度时程：

- 在 `opt2` 中，未限速起步使 85 kg 机体出现 `0.39 m·s⁻¹` 速度超调，进入弯道时过高的向心需求与低带宽横滚响应耦合，导致过 `P0426` 时机体向南甩偏 **`-9.1 cm`**（越出 `±4 cm` 命中容差圈而漏抛）；
- 在 `opt2b` 中，带宽匹配 7 段 S-Curve 消除起步超调，且向心加速度约束 $a_{\text{lat}} = \kappa v^2 \le 0.025\text{ m}\cdot\text{s}^{-2}$ 将弯道行进速平滑调制在 **`~0.19 m·s⁻¹`**，使机体过 `P0426` 时真值跨行偏差收敛至 **`+1.0 cm`**、抛投倾角仅 **`0.14°`**（精确 FIRE 触发点插值 `+0.8 cm / 0.093°`），稳定命中。

![图 3 弯道行 Z2_R18 向心加速度限速治愈急弯漏抛机理验证](figures/fig3_r18_curvature_mechanism.png)

> **图 3** Z2 弯道行（`Z2_R18`）中 `opt2`（无曲率限速）与 `opt2b`（带宽匹配 + $a_{\text{lat}} \le 0.025\text{ m}\cdot\text{s}^{-2}$）闭环追踪机理对比。(a) 局部平面 $(E, N)$ 追踪轨迹与 `P0426`（±4 cm 容差圈）命中对比；(b) 沿行水平速度 $v(t)$ 时程响应；(c) 跨行追踪误差 $dN(t)$ 与 ±4 cm 容差带对比。  
> **Fig. 3** Closed-loop tracking mechanism along curved row `Z2_R18` comparing `opt2` (unthrottled) vs. `opt2b` (bandwidth-matched + $a_{\text{lat}} \le 0.025\ \mathrm{m\cdot s^{-2}}$): (a) planar $(E, N)$ trajectory and ±4 cm tolerance ring at `P0426`; (b) horizontal speed profile $v(t)$; (c) cross-track error $dN(t)$ against the ±4 cm bound.

### 4.3 全五试验区（Z1–Z5）零调参闭环泛化验证

在完全不修改任何单区参数的条件下，将终版方案 `opt2b` 部署至 5 块差异化试验田块完成全闭环仿真（完整指标见 [表 5](tables_academic_threeline.html)）：

- **航时可控性与模型一致性**：5 块田块首架次时长 `359.8–441.7 s` **5/5 严格满足 `< 460 s`**；C++ 规划 `W+T` 耗时与 Gazebo 实测耗时相对误差 `0.15%–0.31%`（**均值 `0.25%`**，全部 `< 1.2 s`）；
- **对靶精度与姿态平稳性**：五区合计触发命中 **`392/399`（`98.25%`）**（Z1、Z3 均 `100%`），作业段跨行追踪 RMSE 稳定在 **`1.59–1.90 cm`**；全部 392 次抛投瞬时倾角 **`≤ 2.14°`**（远低于 `6.0°` 安全红线），全程水平加速度峰值一致稳定在 **`0.97–1.03 m·s⁻²`**，返航着陆误差 `0.9–6.6 cm`；
- **7 处漏点物理解析**：ULog 真值分解表明 7 处漏点均发生于机身平稳段（倾角 `0.37°–2.06°`），主因是 Gazebo 模拟未差分普通 GPS 存在 `4–11 cm` 随机游走漂移，后续搭载实机 C-RTK 2P 厘米级固定解后该传感误差本底将显著收窄。

![图 4 全五试验区 Z1-Z5 终版方案 gz_5620 + opt2b 零调参闭环泛化验证](figures/fig4_5zones_opt2b_validation.png)

> **图 4** 全 5 试验区（Z1–Z5）在 `gz_5620 + opt2b` 统一参数下的闭环泛化验证结果。(a) C++ 规划与 Gazebo 实测 `W+T` 耗时一致性及总时长相对 460 s 续航红线；(b) 各区抛投瞬时机身倾角分布（共 392 次有效抛投）、中位倾角及命中率；(c) 各区所需架次 $K$（基线 vs. `opt2b`）与作业段跨行追踪 RMSE。  
> **Fig. 4** Zero-retuning closed-loop generalization across all five zones (Z1–Z5) under `gz_5620 + opt2b`: (a) C++ forecast vs. Gazebo actual `W+T` duration and total sortie time against the 460 s limit; (b) drop-trigger tilt distributions across 392 drops with medians and hit rates; (c) per-zone sortie count reduction (baseline vs. `opt2b`) and cross-track RMSE during work segments.

### 4.4 Z1 试验区“规划预测—闭环实飞”四层遥测一致性验证

为直观核验离线路径规划与 PX4 飞控闭环执行的一致性，利用 [export_plotjuggler_csv.py](../../tools/export_plotjuggler_csv.py) 将 Z1 终版飞行的离线规划层（`plan`）、20 Hz 参考指令层（`ref`）、PX4 EKF 实测层（`ekf`）与 Gazebo 物理真值层（`gt`）统一至田块 ENU 坐标系，并与 63 次抛投事件同步对齐：

![图 5 Z1 试验区架次 1 规划预测与闭环实飞四层遥测一致性验证](figures/fig5_z1_closedloop_real_flight.png)

> **图 5** Z1 试验区架次 1（`gz_5620 + opt2b`，E3 级 SITL）规划预测与闭环实飞四层遥测一致性验证。(a) 田块 ENU 坐标系下的参考指令（`ref`）、飞控实测（`ekf`）、物理真值（`gt`）平面航迹及 63/63 命中靶点分布；(b) 离线规划、参考指令与实测水平速度剖面 $v(t_m)$ 对照（含 `WORK` 阶段底纹与 R39 弯行区间）；(c) 全程机身倾角、水平加速度与 63 次 `FIRE` 抛投触发时刻耦合响应；(d) 跨行追踪误差 $dN$、GPS/EKF 定位漂移与 63 次真值落点偏差分解。  
> **Fig. 5** Four-layer telemetry consistency verification between offline planning and closed-loop flight in zone Z1 sortie 1 (`gz_5620 + opt2b`, E3 SITL): (a) planar trajectories (`ref`, `ekf`, `gt`) and 63/63 target hits in field ENU coordinates; (b) planned, commanded, and measured horizontal speed profiles $v(t_m)$ with shaded `WORK` intervals; (c) fuselage tilt, horizontal acceleration, and the 63 `FIRE` trigger instants; (d) cross-track error $dN$, GPS/EKF localization drift, and ground-truth impact error across all 63 drops.

---

## 五、农业工程顶刊绘图与三线表规范要点自查（供后续论文复用）

本次交付的全部 4 张图与 5 张三线表严格对标 ***Computers and Electronics in Agriculture* (COMPAG)**、***Biosystems Engineering*** 与 **《农业工程学报》/《农业机械学报》** 投稿要求：

1. **分辨率与格式**：同时提供 **600 DPI PNG**（直接插入 PPT/Word 保证高清不模糊）与 **SVG 矢量图**（已将文字转为轮廓路径 `svg.fonttype = path`，在 Windows 上用 Illustrator / Inkscape / Visio / PowerPoint 打开不会缺字体或错位）；
2. **色盲友好与黑白打印兼容**：采用 **Okabe-Ito 学术配色**，并同步区分线型（实线/虚线/点划线）、标记形状（圆/方/菱/叉）与填充纹理（斜线网格），即使开题评审材料黑白打印也能 100% 区分各组别；
3. **物理量与单位规范（GB/T 3100）**：坐标轴与表头统一采用 `物理量 / 单位` 形式，复合单位加圆括号（如 `水平加速度峰值 / (m·s⁻²)`、`抛投瞬时倾角 / (°)`），数学上下标全部以矢量公式排版，杜绝字形缺失；
4. **图形构图与标注规范**：图中不堆砌冗余主标题（完整中英文图题置于图下正文）；多子图左上角统一加粗标注 `(a)` `(b)` `(c)` `(d)`；开放式右侧/顶部去框线配合内向刻度线（空间地图类图 1、图 3a 保留四边框线）；
5. **标准三线表规范**：顶底线 `1.5 pt`、栏目线 `0.75 pt`、**零竖线**、同列数值小数位对齐、中英文表题居中置顶、表底统一附 **`注：`** 说明实验条件与 E3 仿真证据边界。
