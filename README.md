# INT8 Systolic Array GEMM Accelerator (RTL-to-GDSII, 45nm)

面向边缘端定点推理的 **INT8 脉动阵列矩阵乘（GEMM）硬件加速器 IP**，完整走通 **Verilog-2001 可综合 RTL 设计 → 零依赖周期级多架构验证（53/53 PASS）→ Cadence Genus 45nm 逻辑综合 → Cadence Innovus 45nm 物理实现与签核（0 DRC / 0 LVS / 双工艺角时序收敛）→ GDSII 版图流片交付** 全流程。

---

## 一、项目概览：我做了什么

| 阶段 | 工具链 / 工艺 | 核心工作与实测结果 |
|---|---|---|
| **1. 前端 RTL 架构设计** | 纯 Verilog-2001（9 个模块）<br>`iverilog -g2001 -Wall` | 构建“统一 MMIO 与片上存储外壳 + 参数化计算核（`NUM_PE ∈ {1, 4, 16}`）”体系；全仓库 **0 Warning** 编译，全芯片仅 `pe_mac.v` 含唯一乘法器，所有 AGU 采用无乘法器增量递推。 |
| **2. 零依赖验证与多架构评估** | `iverilog` + `vvp -N`<br>`scripts/run_week12.sh` | 搭建完全脱离 Python 的自检测试台与 14 项故障注入负例，一键回归 **53/53 PASS（FAIL=0）**；完成 1-PE / 4-PE / 16-PE 18 点周期与片上访存对比：`K=64` 时 16-PE 加速 **14.08×**、算力利用率 **85.3%**、A/B 读流量降至 **1/16**。 |
| **3. 45nm 逻辑综合** | Cadence Genus 21.10<br>45nm `gsclib045` (`PVT_0P9V_125C`) | 以 16-PE 核心计算核 `gemm_core_16pe` 为综合顶层，在 **100 MHz（10.0 ns）** 约束下完成 `syn_generic → syn_map → syn_opt`：Setup WNS = **`+1.623 ns`**（0 违例），总计 **5,640 单元**，面积 **`17,213.886 μm²`**，预估总功耗 **`0.5539 mW`**。 |
| **4. 45nm 物理实现与签核** | Cadence Innovus 21.38<br>MMMC (`wc`/`bc` + `gpdk045.tch`) | 完成 Floorplan、259 IO Pin 落位、Powerplan、Placement、CTS（56 级时钟缓冲驱动 886 触发器）、SI/Timing 驱动详细布线、Post-Route OCV Setup/Hold 联合优化与 6,414 个 Filler 填充；最终 Die 面积 **`183.20 × 182.59 μm²`**（`33,450.49 μm²`），Setup WNS = **`+0.077 ns`**、Hold WNS = **`+0.025 ns`**，总功耗 **`0.7560 mW`**，**DRC = 0 违例**、**连通性（LVS）= 0 违例**，成功导出 **GDSII**（8.98 MB）与物理网表。 |

---

## 二、硬件架构与 RTL 模块说明

顶层 `gemm_accel_top` 采用单拍响应 16 位字节地址 / 32 位数据 MMIO 总线壳，外接分体同步单端口片上 SRAM（`sram_a` 4 KiB、`sram_b` 4 KiB、4-Bank `sram_c` 16 KiB）及 64×32b 4-Bank 偏置寄存器组；通过静态参数 `NUM_PE ∈ {1, 4, 16}` 切换三档计算核，在完全相同的存储带宽与主机协议约束下实现公平周期对比：

| 模块文件 | 核心职责 | 关键设计要点 |
|---|---|---|
| [`hdl/gemm_accel_top.v`](hdl/gemm_accel_top.v) | 参数化系统顶层 | `NUM_PE ∈ {1, 4, 16}` 静态例化（非法参数在 `t=0` 报错终止）；1-PE 仅例化 1 路后处理，4/16-PE 例化 4 路并行后处理。 |
| [`hdl/mmio_csr_shell.v`](hdl/mmio_csr_shell.v) | 单拍 MMIO 外壳与 CSR | 严格三步错误优先级（对齐/空洞 → 运行忙拒 → 方向错）；沿前快照与 3 只 32 位硬件计数器（`CYCLE_CNT` / `MAC_OPS_CNT` / `SRAM_RD_CNT`）。 |
| [`hdl/sync_sram_1rw.v`](hdl/sync_sram_1rw.v) | 同步单端口片上 SRAM | 1 拍同步读延迟；A/B 各 1024×32b，C 为 4-Bank × 1024×32b（总计 24 KiB）。 |
| [`hdl/bias_regfile.v`](hdl/bias_regfile.v) | 64×32b 偏置寄存器组 | 4-Bank 组合读、同步写，写回同拍输出 4 路偏置 `bias[4*tj+0..3]`，零额外流水延迟。 |
| [`hdl/post_proc_unit.v`](hdl/post_proc_unit.v) | `d=0` 组合后处理单元 | 34 位有符号运算链：加偏置 → ReLU → 半值向正无穷舍入右移（`shift_amt ≤ 24`）→ INT8 / INT32 饱和截断。 |
| [`hdl/pe_mac.v`](hdl/pe_mac.v) | 输出驻留 MAC PE | 全芯片唯一乘法器所在（`INT8 × INT8 → INT32` 累加），同步东向传递 `a/va`、南向传递 `b/vb`。 |
| [`hdl/gemm_core_1pe.v`](hdl/gemm_core_1pe.v) | 1-PE 标量基准核 | 1 路 MAC + 无乘法器增量 AGU，周期公式 `16T(K+2)`。 |
| [`hdl/gemm_core_4pe.v`](hdl/gemm_core_4pe.v) | 4-PE (1×4) 输出并行核 | 4 路 MAC + 4-Bank 并行写回，周期公式 `4T(K+2)`。 |
| [`hdl/gemm_core_16pe.v`](hdl/gemm_core_16pe.v) | **16-PE (4×4) 脉动阵列核** | **45nm 后端实现顶层**：4×4 `pe_mac` 网格 + 左右/上下三角错拍缓冲（Skew Buffer）+ 5 状态零气泡切块 FSM + 无乘法器增量 AGU，周期公式 `T(K+11)`。 |

---

## 三、周期级验证与多架构性能对比

### 3.1 零依赖自动化回归（53/53 PASS）

测试台 [`tb/gemm_tb.v`](tb/gemm_tb.v) 配合纯 Verilog-2001 定长 `$fgetc` 向量装载器 [`tb/hex_loader_inc.vh`](tb/hex_loader_inc.vh) 与一键脚本 [`scripts/run_week12.sh`](scripts/run_week12.sh) 运行在完全无 Python 环境中，完整日志归档于 [`sim/run/week12_regression.log`](sim/run/week12_regression.log)：

- **G0 冒烟与 4 档零警告编译（6/6 PASS）**：`NUM_PE ∈ {1, 4, 16, 8}` 均以 `iverilog -g2001 -Wall` 零警告通过。
- **三档全功能正例（33/33 PASS）**：每档覆盖全输出毒化回读（`basic_poison`）、三轨迹末写沿仲裁（`arb_c / arb_status / arb_cycle`）、非法 `START` 拦截、舍入与溢出边界（`post_corner`，含 `-3, s=1 → 0xFFFFFFFF`）、18 点规模扫频、`K=5`、稀疏脉冲、`8×8×8` 跨 4 Tile 零气泡（76 拍）及 `64×64×64` 最大尺寸（最大地址精确 `1023`，零越界）。
- **故障注入与损坏向量负例（14/14 PASS）**：覆盖非法 `NUM_PE=8`、缺文件、缺行/超行/超长/短宽/非法字符/缺尾换行/空行，以及三档错期望注入，均精准报错并以退出码 `1` 终止。

### 3.2 实测 18 点多架构对比（`M = N = 4, T = 1`）

| 规约维 `K` | `MAC_OPS` | `1-PE` 周期 (`U_task`) / 读字 | `4-PE` 周期 (`U_task`) / 读字 | `16-PE` 周期 (`U_task`) / 读字 | `C1/C16` | `C4/C16` |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 16 | 48 (33.3%) / 32 | 12 (33.3%) / 8 | 12 (8.3%) / 2 | 4.00× | 1.00× |
| 4 | 64 | 96 (66.7%) / 128 | 24 (66.7%) / 32 | 15 (26.7%) / 8 | 6.40× | 1.60× |
| 8 | 128 | 160 (80.0%) / 256 | 40 (80.0%) / 64 | 19 (42.1%) / 16 | 8.42× | 2.11× |
| 16 | 256 | 288 (88.9%) / 512 | 72 (88.9%) / 128 | 27 (59.3%) / 32 | 10.67× | 2.67× |
| 32 | 512 | 544 (94.1%) / 1024 | 136 (94.1%) / 256 | 43 (74.4%) / 64 | 12.65× | 3.16× |
| **64** | **1024** | 1056 (97.0%) / 2048 | 264 (97.0%) / 512 | **75 (85.3%) / 128** | **14.08×** | **3.52×** |

- **8×8×8 跨 4 Tile**：1-PE `640` 拍 / 4-PE `160` 拍 / 16-PE **`76` 拍**（零气泡，末写沿精确 `19/38/57/76`）。
- **64×64×64 最大尺寸**：1-PE `270,336` 拍 / 4-PE `67,584` 拍 / 16-PE **`19,200` 拍**（读字由 `524,288` 压至 `32,768`）。

### 3.3 Icarus Verilog 实测 VCD 波形

**16-PE `K=8` 错拍波前推进与 4-Bank 并行写回（`pe_en_flat`：`0001 → 0013 → 0137 → 137F → 37FF → 7FFF → FFFF → ... → 8000`）：**

![K=8 脉动波前实测波形](docs/images/wave1_systolic_k8.svg)

**第 19/20 拍末写沿 MMIO 仲裁拒绝（`wb_last=1` 时访问 `0x4030` 触发 `rsp_err=1`，次拍 `busy=0, done=1, CYCLE_CNT=19`）：**

![末写沿仲裁实测波形](docs/images/wave2_arb_t19_20.svg)

**`8×8×8` 跨 4 Tile 零气泡连续计算（76 拍，无 `IDLE` 间隔，无乘法器 AGU 增量步进）：**

![8x8 跨 4 Tile 零气泡实测波形](docs/images/wave3_multitile_8x8.png)

---

## 四、45nm Cadence Genus 逻辑综合

综合脚本 [`rtl2gds/synthesis/genus_script.tcl`](rtl2gds/synthesis/genus_script.tcl) 与时序约束 [`rtl2gds/constraints/constraints_top.sdc`](rtl2gds/constraints/constraints_top.sdc) 基于 **Cadence Genus 21.10-p002_1** + 45nm `gsclib045`（`slow_vdd1v0_basicCells.lib`, `PVT_0P9V_125C`, 100 MHz）跑通，原始报告见 [`rtl2gds/synthesis/reports/`](rtl2gds/synthesis/reports/)：

- **时序**：Setup WNS = **`+1,622.8 ps (+1.623 ns)`**，TNS = **`0.0 ps`**，违例路径 = **`0`**；关键路径为 `feed_valid → PE(0,0) CSA/32 位 ADDFX1 进位链 → acc_out_reg[31]/D`（Data Path `7,172 ps`）。
- **面积与单元**：总计 **5,640** 单元（886 时序占 33.0% + 4,754 组合占 67.0%），总面积 **`17,213.886 μm²`**；单个 `pe_mac` 约 `261–306` 单元（`827–962 μm²`），高频单元以 `ADDFX1`（1,101 个，32.8%）、`DFFRHQX1`（573 个）、`DFFRX1`（308 个）、`AOI22X1`（929 个）为主。
- **功耗（Vectorless）**：总功耗 **`0.5539 mW`**（Internal 83.12% / Switching 16.82% / Leakage 0.06%）。

**Genus 21.10 综合后单个 `pe_mac` 门级原理图（直观呈现对角 CSA 部分积压缩树、底部 32 位进位链与右侧 32 位 `acc_out` 寄存器阵列）：**

![Genus PE 门级原理图](docs/images/10_genus_pe_schematic.png)

---

## 五、45nm Cadence Innovus 物理设计与签核（PnR → GDSII）

后端脚本 [`rtl2gds/physical_design/run_pnr.tcl`](rtl2gds/physical_design/run_pnr.tcl) 与双角 MMMC 配置 [`rtl2gds/physical_design/gemm.view`](rtl2gds/physical_design/gemm.view) 在 **Cadence Innovus 21.38-s099_1**（Stylus 4 核、OCV + CPPR、`wc` Slow 0.9V 125°C / `bc` Fast 1.1V 0°C、45nm QRC `gpdk045.tch`）下完成全流程物理实现与签核。

### 5.1 全阶段 QoR 演进与工程排错闭环

| 设计阶段 | 逻辑单元数 (含 Filler) | 有效逻辑面积 (`μm²`) | Core 净利用率 | Setup WNS (`wc`, ns) | Hold WNS (`bc`, ns) | 总功耗 (mW) | DRC / 连通性 |
|---|---:|---:|---:|---:|---:|---:|:---:|
| Genus 逻辑综合 | 5,640 | 17,213.886 | — | +1.623 | — | 0.5539 | — |
| Pre-CTS Placement | 5,860 | 17,682.100 | 66.70% | +0.032 | — | — | — |
| Post-CTS (56 Buf) | 5,916 | 17,815.000 | 67.20% | +0.029 | -0.032 | — | — |
| **Post-Route Signoff** | **7,030 (13,444)** | **20,457.756** | **77.17%** | **+0.077** | **+0.025** | **0.7560** | **0 / 0 (PASS)** |

**关键物理签核排错记录：**
1. **11 条 Metal10/11 间距 DRC 清零**：初版电源环/条间距 `0.8 μm` 触发 11 条 `ParallelRunLength Spacing` 违例；查 `gsclib045_tech.lef` 规则表确认宽线（`WIDTH ≥ 0.75 μm`、并行长度 `> 3.5 μm`）最小间距须 `≥ 1.25 μm`，将环/条间距修正为 **`1.5 μm`** 后彻底实现 **0 DRC 违例**。
2. **259 顶层 IO 引脚落位**：引入 `assign_io_pins` 将 259 个引脚合法分布于 Metal2–Metal11 四边边界，消除时钟树连通性与未摆放引脚告警。
3. **快角 `-32 ps` Hold 违例清零**：针对 Post-CTS 在 `bc` 角暴露的错拍移位链短路径保持违例，开启 45nm OCV + CPPR 与 `post_route` RC 抽取、设 `opt_hold_target_slack = 0.03 ns`，精准插入 400 个 `DLY` 延时单元后双工艺角实现 **Setup `+0.077 ns` / Hold `+0.025 ns`（0 违例）**。

- **芯片物理规模**：Die `183.20 × 182.59 μm²`（`33,450.49 μm²`），Core `163.20 × 162.45 μm²`（`26,511.84 μm²`，142 行，加 6,414 个 Filler 后填充率 100.0%）。
- **互连统计**：8,616 Nets，总信号线长 `111,093.24 μm`（M2/3/4 占 84.8%），信号过孔 `50,288` 个，电源过孔 `6,944` 个。

### 5.2 各阶段物理版图实拍图

| 阶段一：Floorplan 与 259 IO 引脚落位 | 阶段二：Powerplan 电源环条与 M1 轨 |
|:---:|:---:|
| ![Floorplan IO](docs/images/01_floorplan_io_pins.png) | ![Powerplan](docs/images/02_powerplan.png) |

| 阶段三：Amoeba 16-PE 层次化模块聚类 | 阶段四：CTS 纯净时钟树拓扑（56 Buf / 886 FF） |
|:---:|:---:|
| ![Amoeba Modules](docs/images/03_amoeba_modules.png) | ![CTS Clock Tree](docs/images/04_cts_clean_tree.png) |

| 阶段五：45nm 最终签核全芯片版图（0 DRC / 0 LVS） | 阶段六：Post-Route 建立时间关键路径物理高亮 |
|:---:|:---:|
| ![Final Layout](docs/images/05_final_layout_full.png) | ![Critical Path](docs/images/06_critical_timing_path.png) |

| 阶段七：400 个 Hold `DLY` 与 56 个 CTS 单元分布 | 阶段八：核心区 22×22 μm² 寄存器与 M1–M5 微距图 |
|:---:|:---:|
| ![Hold DLY and CTS Map](docs/images/07_hold_dly_and_cts_map.png) | ![Stdcell Macro Zoom](docs/images/08_stdcell_macro_zoom.png) |

**Cadence Innovus 21.38 签核 GUI 工作界面实拍：**

![Innovus GUI Window](docs/images/09_innovus_gui_window.png)

---

## 六、仓库目录与一键复现

```text
.
├── hdl/                             # 9 个纯 Verilog-2001 可综合 RTL 模块
├── tb/                              # 统一自检测试台与定长 $fgetc 向量装载器
├── sim/
│   ├── vectors/                     # 63 份正例 + 8 份损坏格式/错期望负例 .hex 向量
│   └── run/week12_regression.log    # 53/53 PASS 实测回归日志
├── scripts/run_week12.sh            # 零 Python 一键回归验收脚本
├── dev_tools/gen_vectors.py         # 静态测试向量与黄金结果离线生成器
├── rtl2gds/
│   ├── constraints/                 # 100 MHz SDC 时序约束
│   ├── synthesis/                   # Cadence Genus 综合脚本、报告与 SDC
│   └── physical_design/             # Cadence Innovus MMMC/PnR 脚本、全套签核报告、GDSII 与物理网表
└── docs/images/                     # 实测 VCD 波形、Genus 原理图与 Innovus 各阶段版图实拍
```

### 一键运行 53/53 前端仿真回归（仅需 `iverilog` 与 `vvp`）

```bash
bash scripts/run_week12.sh
```

预期终端末尾输出：`SUMMARY: PASS=53 FAIL=0`。

### 运行后端 45nm 综合与物理实现（需配置 Cadence Genus / Innovus 及 45nm `gsclib045` PDK）

```csh
# 1. Cadence Genus 逻辑综合
cd rtl2gds/synthesis && genus -f genus_script.tcl

# 2. Cadence Innovus 布局布线、签核与 GDSII 导出
cd ../physical_design && innovus -stylus -no_gui -files run_pnr.tcl
```
