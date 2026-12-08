# 农业工程顶刊图表与三线表工程规范（参考手册与代码模板）

**适用范围**：本课题所有仿真消融实验、实机试飞分析、开题/中期/毕业论文及期刊投稿（对标 *Computers and Electronics in Agriculture* [COMPAG]、*Biosystems Engineering*、《农业工程学报》、《农业机械学报》）。  
**自动生效机制**：项目根目录 [AGENTS.md](../../AGENTS.md) 已注册本规范摘要，后续在该工作区内的每一次绘图与制表任务都会自动遵循。

---

## 一、标准工作流（数据提取与出图解耦）

```text
原始数据（PX4 flight.ulg / ROS2 CSV / KML / metadata.json）
    │  [python3 extract_*.py]        （解析日志、对齐时钟、计算指标，杜绝手抄）
    ▼
中间数据（*_plot_data.json）          （轻量、可随仓库版本控制，5 秒重绘）
    │  [MPLCONFIGDIR=/tmp/mpl python3 -s plot_*.py]
    ▼
交付图表（600 DPI .png + 路径化 .svg） + 人工视觉验收（零缺字 / 零重叠）
```

> **本机环境说明（Ubuntu 22.04）**：由于 `~/.local` 中装有 `numpy 2.x` 与系统 `matplotlib 3.5.1`（基于 NumPy 1.x 编译）存在 ABI 冲突，运行 `matplotlib` 出图脚本统一加 `-s` 参数跳过 `~/.local`：
> ```bash
> MPLCONFIGDIR=/tmp/mpl python3 -s <your_plot_script.py>
> ```

---

## 二、Matplotlib 顶刊样式标准模板（直接复用）

```python
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# Okabe-Ito 色盲友好学术色板（黑白打印配合线型/标记/斜线填充双重区分）
PALETTE = {
    "blue": "#0072B2",
    "sky": "#56B4E9",
    "vermilion": "#D55E00",
    "green": "#009E73",
    "amber": "#E69F00",
    "purple": "#CC79A7",
    "slate": "#595959",
    "light_gray": "#CBD5E1",
    "dark": "#1E293B",
}


def setup_academic_style() -> None:
    plt.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": ["Noto Sans CJK JP", "WenQuanYi Micro Hei", "DejaVu Sans"],
        "mathtext.fontset": "dejavusans",
        "axes.unicode_minus": False,
        "font.size": 9.5,
        "axes.titlesize": 10.0,
        "axes.labelsize": 10.0,
        "xtick.labelsize": 9.0,
        "ytick.labelsize": 9.0,
        "legend.fontsize": 8.2,
        "axes.linewidth": 0.9,
        "axes.edgecolor": "#222222",
        "axes.labelcolor": "#111111",
        "xtick.color": "#111111",
        "ytick.color": "#111111",
        "xtick.direction": "in",
        "ytick.direction": "in",
        "xtick.major.size": 3.8,
        "ytick.major.size": 3.8,
        "xtick.major.width": 0.8,
        "ytick.major.width": 0.8,
        "grid.color": "#94A3B8",
        "grid.linestyle": "--",
        "grid.linewidth": 0.55,
        "grid.alpha": 0.35,
        "figure.facecolor": "white",
        "axes.facecolor": "white",
        "savefig.facecolor": "white",
        "savefig.dpi": 600,
        # 将 SVG 字体转为矢量路径，保证 Windows 下 Office/AI/Visio 打开零缺字
        "svg.fonttype": "path",
    })


def style_open_axes(ax: plt.Axes, grid_axis: str = "y") -> None:
    """统计柱状图、箱线图、时程图使用开放式坐标轴。"""
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.yaxis.set_ticks_position("left")
    ax.xaxis.set_ticks_position("bottom")
    if grid_axis:
        ax.grid(True, axis=grid_axis, zorder=0)
        ax.set_axisbelow(True)


def add_panel_label(ax: plt.Axes, label: str, x: float = -0.11, y: float = 1.07) -> None:
    """多子图左上角加粗标注 (a), (b), (c), (d)。"""
    ax.text(x, y, label, transform=ax.transAxes, fontsize=11.5,
            fontweight="bold", color="#111111", va="top", ha="left")
```

### 常见易错点避坑清单

1. **禁止写 Unicode 负上标 `⁻²` / `⁻¹` / `⁻³`**：`Noto Sans CJK` 缺少 U+207B 字形会导致方框 `☒`！一律写 mathtext：
   - 正确：`r"水平加速度峰值 / ($\mathrm{m\cdot s^{-2}}$)"`、`r"水平速度 $v$ / ($\mathrm{m\cdot s^{-1}}$)"`
   - 错误：`"水平加速度峰值 / (m·s⁻²)"`
2. **国标 GB/T 3100 坐标写法**：用 `物理量 / 单位`，复合单位与角度符号加圆括号，如 `抛投瞬时倾角 / (°)`、`跨行误差 dN / cm`。
3. **图内不写总标题**：完整中英文图题放正文图下方（`图 1 ...` / `Fig. 1 ...`），图内仅放子图编号 `(a)` `(b)` 与必要图例/机制标注。
4. **视觉复核必做**：每次生成 PNG 后必须打开肉眼（或工具）检查，特别排查双 y 轴图右侧标注、图例框与柱顶数值、箱线图顶部文字与水平参考线的碰撞。

---

## 三、学术三线表 HTML/CSS 标准模板（可无损贴入 Word/PPT）

参考实作见：[docs/opening_proposal/tables_academic_threeline.html](../opening_proposal/tables_academic_threeline.html)。核心 CSS 规则：

```css
table.threeline {
  width: 100%;
  border-collapse: collapse;
  border-top: 1.5pt solid #000000;       /* 顶线 1.5 pt */
  border-bottom: 1.5pt solid #000000;    /* 底线 1.5 pt */
  font-family: "Times New Roman", "SimSun", serif;
  font-size: 9.2pt;
  font-variant-numeric: tabular-nums;    /* 等宽数字便于小数点对齐 */
}
table.threeline thead tr:last-child th {
  border-bottom: 0.75pt solid #000000;   /* 栏目线 0.75 pt */
}
table.threeline th, table.threeline td {
  border-left: none;                     /* 严禁任何竖线 */
  border-right: none;
  padding: 5px 7px;
}
```

### 制表自查 5 条
1. 中英文表题置顶居中（`表 X ...` / `Table X ...`）；
2. 零竖线、零冗余内部网格线（仅汇总行可用 `0.5 pt` 细灰分隔线）；
3. 同列数字小数位完全一致，必要时右对齐；
4. 表头按 `物理量 / 单位` 标注单位，避免在每个单元格重复写单位；
5. 表底统一附 **`注：`**，说明实验条件、符号定义与证据等级边界（如 E3 SITL 理想抛投 vs. 实机外场实测）。
