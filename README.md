# INT8 Systolic Array GEMM Accelerator (RTL-to-GDSII, 45nm)

## 一、项目概览

本项目面向边缘端定点推理需求，完成了一款 INT8 脉动阵列矩阵乘（GEMM）硬件加速器 IP 的前端与后端设计。工作覆盖 Verilog-2001 RTL 实现、周期级仿真验证、45nm 逻辑综合以及物理实现与签核，最终导出 GDSII 版图文件与物理网表。各阶段对应的工具链与主要工作如下表所示。

| 阶段 | 工具链 / 工艺 | 主要工作与交付内容 |
|---|---|---|
| 前端 RTL 设计 | Verilog-2001（9 个模块）、`iverilog -g2001 -Wall` | 构建统一 MMIO 与片上存储外壳，并通过静态参数 `NUM_PE ∈ {1, 4, 16}` 例化三档计算核；仅 `pe_mac.v` 包含乘法器，其余地址生成单元均采用无乘法器增量递推。 |
| 周期级验证与对比 | `iverilog`、`vvp -N`、`scripts/run_week12.sh` | 搭建不依赖 Python 的自检测试台与故障注入负例，完成自动化回归验证以及 1-PE、4-PE、16-PE 三档架构的周期和访存对比。 |
| 45nm 逻辑综合 | Cadence Genus 21.10、45nm `gsclib045`（`PVT_0P9V_125C`） | 以 16-PE 计算核 `gemm_core_16pe` 为综合顶层，在 100 MHz（10.0 ns）约束下完成逻辑综合与优化，输出门级网表及各类综合报告。 |
| 45nm 物理设计与签核 | Cadence Innovus 21.38、MMMC（`wc`/`bc` + `gpdk045.tch`） | 完成布局规划、IO 引脚分配、电源网络构建、单元布局、时钟树综合、详细布线及双工艺角时序优化，通过 DRC 与连通性检查并导出 GDSII 版图文件与物理网表。 |

## 二、硬件架构与 RTL 模块说明

顶层模块 `gemm_accel_top` 采用单拍响应的 16 位字节地址、32 位数据 MMIO 总线接口，内部挂载分体式同步单端口片上 SRAM（`sram_a` 4 KiB、`sram_b` 4 KiB、4-Bank `sram_c` 16 KiB）和 64×32b 4-Bank 偏置寄存器组。系统通过静态参数 `NUM_PE ∈ {1, 4, 16}` 切换三档计算核，从而在相同的片上存储带宽与主机协议约束下开展周期对比。各 RTL 模块的职责与设计要点见下表。

| 模块文件 | 核心职责 | 主要设计内容 |
|---|---|---|
| [`hdl/gemm_accel_top.v`](hdl/gemm_accel_top.v) | 参数化系统顶层 | 按 `NUM_PE ∈ {1, 4, 16}` 静态例化计算核，非法参数在 `t=0` 时报错终止；1-PE 例化 1 路后处理单元，4-PE 与 16-PE 例化 4 路并行后处理单元。 |
| [`hdl/mmio_csr_shell.v`](hdl/mmio_csr_shell.v) | 单拍 MMIO 外壳与 CSR | 按地址对齐/空洞、运行忙拒绝、读写方向错误的顺序判定访问异常；包含沿前快照逻辑及 `CYCLE_CNT`、`MAC_OPS_CNT`、`SRAM_RD_CNT` 三只 32 位硬件计数器。 |
| [`hdl/sync_sram_1rw.v`](hdl/sync_sram_1rw.v) | 同步单端口片上 SRAM | 同步读延迟为 1 拍；A、B 存储区各为 1024×32b，C 存储区为 4-Bank × 1024×32b，总容量 24 KiB。 |
| [`hdl/bias_regfile.v`](hdl/bias_regfile.v) | 64×32b 偏置寄存器组 | 采用 4-Bank 组合读、同步写结构，可在写回同拍输出 4 路偏置 `bias[4*tj+0..3]`，不引入额外流水延迟。 |
| [`hdl/post_proc_unit.v`](hdl/post_proc_unit.v) | `d=0` 组合后处理单元 | 34 位有符号组合链路，依次执行加偏置、ReLU、半值向正无穷舍入右移（`shift_amt ≤ 24`）及 INT8/INT32 饱和截断。 |
| [`hdl/pe_mac.v`](hdl/pe_mac.v) | 输出驻留 MAC PE | 全设计唯一的乘法器位于该模块，完成 `INT8 × INT8` 乘加并累加至 INT32，同时按拍向东传递 `a/va`、向南传递 `b/vb`。 |
| [`hdl/gemm_core_1pe.v`](hdl/gemm_core_1pe.v) | 1-PE 标量基准核 | 包含 1 路 MAC 与无乘法器增量 AGU，任务周期为 `16T(K+2)`。 |
| [`hdl/gemm_core_4pe.v`](hdl/gemm_core_4pe.v) | 4-PE (1×4) 输出并行核 | 包含 4 路 MAC 并支持 4-Bank 并行写回，任务周期为 `4T(K+2)`。 |
| [`hdl/gemm_core_16pe.v`](hdl/gemm_core_16pe.v) | 16-PE (4×4) 脉动阵列核 | 作为 45nm 后端实现顶层，由 4×4 `pe_mac` 网格、三角错拍缓冲（Skew Buffer）、5 状态零气泡切块 FSM 与无乘法器增量 AGU 组成，任务周期为 `T(K+11)`。 |

## 三、周期级验证与多架构性能对比

### 3.1 自动化仿真回归

前端验证由自检测试台 [`tb/gemm_tb.v`](tb/gemm_tb.v)、纯 Verilog-2001 定长 `$fgetc` 向量装载器 [`tb/hex_loader_inc.vh`](tb/hex_loader_inc.vh) 及回归脚本 [`scripts/run_week12.sh`](scripts/run_week12.sh) 构成，整个仿真流程不依赖 Python 环境，53 项测试用例全部通过（PASS=53，FAIL=0），完整日志归档于 [`sim/run/week12_regression.log`](sim/run/week12_regression.log)。

其中，G0 冒烟测试与四档配置（`NUM_PE ∈ {1, 4, 16, 8}`）的编译检查共 6 项，均通过 `iverilog -g2001 -Wall` 编译且无警告。三档合法架构的全功能正例共 33 项，涵盖全输出毒化回读（`basic_poison`）、三轨迹末写沿仲裁（`arb_c`、`arb_status`、`arb_cycle`）、非法 `START` 拦截、舍入与溢出边界（`post_corner`，含 `-3, s=1` 得到 `0xFFFFFFFF` 的情形）、18 点规模测试、`K=5`、稀疏脉冲、`8×8×8` 跨 4 Tile 零气泡计算（76 拍）以及 `64×64×64` 最大规模测试（最大访问地址为 `1023`，无越界）。其余 14 项为故障注入与损坏向量负例，覆盖非法参数 `NUM_PE=8`、缺失文件、缺行、超行、超长、短宽、非法字符、缺尾换行、空行以及三档架构下的错误期望值注入，上述负例均正常触发报错并以退出码 `1` 终止。

### 3.2 多架构性能对比（`M = N = 4, T = 1`）

| 规约维 `K` | `MAC_OPS` | `1-PE` 周期 (`U_task`) / 读字 | `4-PE` 周期 (`U_task`) / 读字 | `16-PE` 周期 (`U_task`) / 读字 | `C1/C16` | `C4/C16` |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 16 | 48 (33.3%) / 32 | 12 (33.3%) / 8 | 12 (8.3%) / 2 | 4.00× | 1.00× |
| 4 | 64 | 96 (66.7%) / 128 | 24 (66.7%) / 32 | 15 (26.7%) / 8 | 6.40× | 1.60× |
| 8 | 128 | 160 (80.0%) / 256 | 40 (80.0%) / 64 | 19 (42.1%) / 16 | 8.42× | 2.11× |
| 16 | 256 | 288 (88.9%) / 512 | 72 (88.9%) / 128 | 27 (59.3%) / 32 | 10.67× | 2.67× |
| 32 | 512 | 544 (94.1%) / 1024 | 136 (94.1%) / 256 | 43 (74.4%) / 64 | 12.65× | 3.16× |
| 64 | 1024 | 1056 (97.0%) / 2048 | 264 (97.0%) / 512 | 75 (85.3%) / 128 | 14.08× | 3.52× |

在 `K=64` 条件下，16-PE 相对 1-PE 与 4-PE 分别取得 14.08× 和 3.52× 的周期加速，算力利用率为 85.3%，片上 A/B 读流量降至 1-PE 的 1/16。多 Tile 扩展测试中，`8×8×8`（跨 4 Tile）场景下 1-PE、4-PE 和 16-PE 的周期数分别为 640 拍、160 拍和 76 拍，其中 16-PE 以零气泡方式连续执行，各 Tile 末写沿分别位于第 19、38、57 和 76 拍；在 `64×64×64` 最大规模场景下，三档架构耗时分别为 270,336 拍、67,584 拍和 19,200 拍，16-PE 的片上读字数由 1-PE 的 524,288 降至 32,768。

### 3.3 仿真波形

K=8 脉动波前波形

![K=8 脉动波前波形](docs/images/wave1_systolic_k8.svg)

末写沿 MMIO 仲裁波形

![末写沿 MMIO 仲裁波形](docs/images/wave2_arb_t19_20.svg)

8×8×8 多 Tile 连续计算波形

![8×8×8 多 Tile 连续计算波形](docs/images/wave3_multitile_8x8.png)

## 四、45nm 逻辑综合

逻辑综合以 16-PE 计算核 `gemm_core_16pe` 为顶层，在 Cadence Genus 21.10-p002_1 环境下采用 45nm `gsclib045` 工艺库（`slow_vdd1v0_basicCells.lib`，`PVT_0P9V_125C`）及 100 MHz（10.0 ns）时钟约束完成 `syn_generic`、`syn_map` 与 `syn_opt` 流程。综合脚本、时序约束与原始报告分别位于 [`rtl2gds/synthesis/genus_script.tcl`](rtl2gds/synthesis/genus_script.tcl)、[`rtl2gds/constraints/constraints_top.sdc`](rtl2gds/constraints/constraints_top.sdc) 和 [`rtl2gds/synthesis/reports/`](rtl2gds/synthesis/reports/)。

综合后电路满足时序约束，Setup WNS 为 `+1,622.8 ps`（`+1.623 ns`），TNS 为 `0.0 ps`，无违例路径。关键路径由 `feed_valid` 经 `PE(0,0)` 的 CSA 与 32 位 `ADDFX1` 进位链到达 `acc_out_reg[31]/D`，数据路径延迟为 `7,172 ps`。门级网表共包含 5,640 个标准单元，总面积为 `17,213.886 μm²`，其中时序单元 886 个（面积占比 33.0%），组合单元 4,754 个（面积占比 67.0%）；单个 `pe_mac` 约含 261–306 个单元（`827–962 μm²`），主要标准单元为 `ADDFX1`（1,101 个，面积占比 32.8%）、`AOI22X1`（929 个）、`DFFRHQX1`（573 个）和 `DFFRX1`（308 个）。在无矢量（Vectorless）估算条件下，总功耗为 `0.5539 mW`，其中内部功耗占 83.12%，翻转功耗占 16.82%，静态漏功耗占 0.06%。

pe_mac 门级原理图

![pe_mac 门级原理图](docs/images/10_genus_pe_schematic.png)

## 五、45nm 物理设计与签核

后端物理实现由 Cadence Innovus 21.38-s099_1（Stylus 4 核模式）执行，流程脚本与双工艺角 MMMC 配置分别位于 [`rtl2gds/physical_design/run_pnr.tcl`](rtl2gds/physical_design/run_pnr.tcl) 和 [`rtl2gds/physical_design/gemm.view`](rtl2gds/physical_design/gemm.view)。设计在 OCV 与 CPPR 分析条件下覆盖 `wc`（Slow，0.9V，125°C）和 `bc`（Fast，1.1V，0°C）两个工艺角，并配合 45nm QRC 寄生参数文件 `gpdk045.tch` 完成布局规划、电源网络构建、单元布局、时钟树综合、布线优化与物理签核。

### 5.1 各阶段 QoR 演进与主要问题处理

| 设计阶段 | 逻辑单元数（含 Filler） | 有效逻辑面积（`μm²`） | Core 净利用率 | Setup WNS（`wc`，ns） | Hold WNS（`bc`，ns） | 总功耗（mW） | DRC / 连通性 |
|---|---:|---:|---:|---:|---:|---:|:---:|
| Genus 逻辑综合 | 5,640 | 17,213.886 | — | +1.623 | — | 0.5539 | — |
| Pre-CTS Placement | 5,860 | 17,682.100 | 66.70% | +0.032 | — | — | — |
| Post-CTS（56 Buf） | 5,916 | 17,815.000 | 67.20% | +0.029 | -0.032 | — | — |
| Post-Route Signoff | 7,030 (13,444) | 20,457.756 | 77.17% | +0.077 | +0.025 | 0.7560 | 0 / 0 (PASS) |

物理实现过程中主要解决了电源间距、端口分配与保持时间违例三方面问题。初版电源环与电源条采用 0.8 μm 间距，在 Metal10 与 Metal11 上产生 11 条 `ParallelRunLength Spacing` 违例；核对 `gsclib045_tech.lef` 规则表后确认，线宽不小于 0.75 μm 且并行长度超过 3.5 μm 时的最小间距须达到 1.25 μm，将间距调整为 1.5 μm 后违例全部消除。针对顶层端口问题，通过 `assign_io_pins` 将 259 个 IO 引脚分配至 Metal2–Metal11 四边边界，消除了时钟树连通性及未摆放引脚告警。Post-CTS 阶段还在快角（`bc`）下出现了由错拍移位链短路径引起的 `-32 ps` 保持时间违例；在启用 45nm OCV、CPPR 与 `post_route` RC 提取，并将 `opt_hold_target_slack` 设为 `0.03 ns` 后，工具插入 400 个 `DLY` 延时单元，双工艺角随之收敛，最终 Setup WNS 为 `+0.077 ns`，Hold WNS 为 `+0.025 ns`，无时序违例。

最终版图的 Die 尺寸为 `183.20 × 182.59 μm²`（面积 `33,450.49 μm²`），Core 区域为 `163.20 × 162.45 μm²`（面积 `26,511.84 μm²`，共 142 行），填入 6,414 个 Filler 单元后填充率为 100.0%。时钟树由 56 个时钟缓冲器驱动 886 个触发器。互连方面，全芯片共有 8,616 条线网，总信号线长 `111,093.24 μm`（Metal2、Metal3、Metal4 合计占 84.8%），包含信号过孔 50,288 个和电源过孔 6,944 个。签核阶段 DRC 与连通性检查（LVS）违例均为 0，并导出物理网表与 GDSII 版图文件（8.98 MB）。

### 5.2 物理版图

| Floorplan 与 IO 引脚布局 | Powerplan 电源网络 |
|:---:|:---:|
| ![Floorplan 与 IO 引脚布局](docs/images/01_floorplan_io_pins.png) | ![Powerplan 电源网络](docs/images/02_powerplan.png) |

| Amoeba 模块视图 | CTS 时钟树 |
|:---:|:---:|
| ![Amoeba 模块视图](docs/images/03_amoeba_modules.png) | ![CTS 时钟树](docs/images/04_cts_clean_tree.png) |

| 最终芯片版图 | 建立时间关键路径 |
|:---:|:---:|
| ![最终芯片版图](docs/images/05_final_layout_full.png) | ![建立时间关键路径](docs/images/06_critical_timing_path.png) |

| Hold DLY 与 CTS 单元分布 | 局部标准单元视图 |
|:---:|:---:|
| ![Hold DLY 与 CTS 单元分布](docs/images/07_hold_dly_and_cts_map.png) | ![局部标准单元视图](docs/images/08_stdcell_macro_zoom.png) |

Innovus 签核界面

![Innovus 签核界面](docs/images/09_innovus_gui_window.png)

## 六、仓库目录与复现方法

```text
.
├── hdl/                             # 9 个纯 Verilog-2001 可综合 RTL 模块
├── tb/                              # 自检测试台与定长 $fgetc 向量装载器
├── sim/
│   ├── vectors/                     # 63 份正例与 8 份损坏格式/错误期望负例 .hex 向量
│   └── run/week12_regression.log    # 53/53 仿真回归日志
├── scripts/run_week12.sh            # 前端自动化回归脚本
├── dev_tools/gen_vectors.py         # 静态测试向量与参考结果离线生成脚本
├── rtl2gds/
│   ├── constraints/                 # 100 MHz SDC 时序约束
│   ├── synthesis/                   # Cadence Genus 综合脚本、报告与约束文件
│   └── physical_design/             # Cadence Innovus MMMC/PnR 脚本、签核报告、GDSII 与物理网表
└── docs/images/                     # 仿真波形、Genus 原理图与 Innovus 版图
```

### 前端仿真回归

前端 53 项回归测试仅需 `iverilog` 与 `vvp` 环境，在仓库根目录执行以下命令即可运行，终端末尾预期输出 `SUMMARY: PASS=53 FAIL=0`：

```bash
bash scripts/run_week12.sh
```

### 后端逻辑综合与物理实现

后端综合与物理实现依赖 Cadence Genus、Innovus 及 45nm `gsclib045` PDK 环境，执行命令如下：

```csh
# 1. Cadence Genus 逻辑综合
cd rtl2gds/synthesis && genus -f genus_script.tcl

# 2. Cadence Innovus 布局布线、签核与 GDSII 导出
cd ../physical_design && innovus -stylus -no_gui -files run_pnr.tcl
```
