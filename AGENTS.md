# Project Rules — agri_replant_ws

本文件为 `agri_replant_ws` 仓库的项目级常驻规范，后续所有实验分析、论文绘图、开题/答辩材料制作与制表均必须默认遵守。

---

## 一、农业工程顶刊科研绘图与三线表强制规范

所有科研图表默认对标 ***Computers and Electronics in Agriculture* (COMPAG)**、***Biosystems Engineering*** 及 **《农业工程学报》/《农业机械学报》** 投稿与学位论文排版标准（完整代码模板与 CSS 见 `docs/standards/academic_plot_table_standard.md`）。

### 1. 绘图工作流规范（Python 解耦 + 视觉验收）
1. **数据提取与绘图解耦**：严禁手动抄数画图。必须拆分为“原始日志/ULog/CSV 提取脚本 → 结构化 `.json/.csv` → `matplotlib` 出图脚本”两步，确保所有数据可溯源、改样式 5 秒重绘。
2. **本机 Ubuntu 22.04 Matplotlib 调用方式**：因 `~/.local` 中 NumPy 2.x 与系统 `matplotlib 3.5.1` 存在 ABI 冲突，运行 `matplotlib` 出图脚本统一使用：
   ```bash
   MPLCONFIGDIR=/tmp/mpl python3 -s <plot_script.py>
   ```
   （解析 `pyulog` / `yaml` 的数据提取脚本使用默认 `python3`）。
3. **双格式导出**：每张图必须同时导出 **600 DPI `.png`**（用于 PPT/Word 高清插入）与 **矢量 `.svg`**（且必须设 `svg.fonttype = "path"`，保证在 Windows PowerPoint / Visio / Illustrator 中零缺字、零错位），`bbox_inches="tight", pad_inches=0.08`，纯白背景。
4. **出图后强制视觉核验**：每次生成或修改图片后，必须用图像读取工具逐张检查渲染后的 `.png`，确认**零中文缺字方框（`□`/`☒`）、零图例/标注/数值遮挡、零越界裁切**后方可交付。

### 2. 图形美学与国标排版规范
1. **配色与黑白打印兼容**：统一采用 **Okabe-Ito 色盲友好色板**（深蓝 `#0072B2`、天蓝 `#56B4E9`、朱红 `#D55E00`、青绿 `#009E73`、琥珀 `#E69F00`、紫 `#CC79A7`、深灰 `#595959`），并同步使用**线型（实/虚/点划）、标记形状（圆/方/菱/叉）或斜线填充（hatch）**区分组别，确保黑白打印 100% 可辨。
2. **字体与数学上下标**：
   - 中文环境采用 `font.sans-serif = ["Noto Sans CJK JP", "WenQuanYi Micro Hei", "DejaVu Sans"]`，配合 `mathtext.fontset = "dejavusans"` 与 `axes.unicode_minus = False`；
   - **禁止使用原始 Unicode 负上标（如 `⁻²`、`⁻¹`、`⁻³`）**，所有复合单位与公式必须用 Matplotlib mathtext 渲染（例如 `r"水平加速度峰值 / ($\mathrm{m\cdot s^{-2}}$)"`、`r"$\int a^2\mathrm{d}t/N$"`），杜绝字形缺失警告。
3. **国标 GB/T 3100 物理量写法**：坐标轴与表头严格使用 `物理量 / 单位`（如 `单架次时长 / s`、`跨行误差 dN / cm`），复合单位及角度符号加圆括号：`抛投瞬时倾角 / (°)`、`水平速度 v / (m·s⁻¹)`。
4. **构图与坐标轴**：
   - **图内不放冗余主标题**，完整中英文图题（`图 X ...` / `Fig. X ...`）写在文档正文图下方；
   - 多子图左上角统一加粗标注 **`(a)` `(b)` `(c)` `(d)`**；
   - 统计图/时程图隐藏顶部与右侧边框（开放轴），统一使用**内向刻度线（`direction="in"`）**与浅灰虚线辅助网格（`alpha=0.35`）；二维空间地图/平面轨迹图保留完整四边框线与四边内向刻度。

### 3. 学术三线表规范（Three-Line Tables）
1. **交付形式**：凡涉及论文、开题报告或答辩用的正式数据表，除 Markdown 摘要外，应同时提供**可直接复制到 Word/PPT 的自包含 HTML 三线表文件**（宋体 + Times New Roman，等宽数字 `tabular-nums`）。
2. **边框与表头**：顶线与底线 `1.5 pt` 实线、表头栏目线 `0.75 pt` 实线、**零竖线**、零内部冗余横线；同列数值小数位数保持一致；表题采用中英文对照置顶居中（`表 X ...` / `Table X ...`）。
3. **证据边界表注（`注：`）**：所有实验表格与分析结论必须严格区分**实机地面测试、实机外场飞行（E4/E5）与软件在环仿真（E3 SITL）**，在表底 `注：` 中显式声明仿真前提（如 `simulate_drop = true`、无侧风/下洗气流、零单区调参等），严禁将仿真指标表述为实机外场实测。
