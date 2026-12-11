# 交付结果（实测记录）

所有数字来自本仓库当前源码在本环境的实际运行，可按命令复现。

- 环境：Linux，Icarus Verilog 11.0（`iverilog`/`vvp`），Yosys 0.23（git sha 7ce5011c24b），
  Python 3.11.2；20 核机器。
- 复现：`sh run.sh test`（仿真+核对）、`sh run.sh product`（通用综合）、`sh run.sh ice40`（iCE40 映射）。

## 1. 仿真结果

`sh run.sh test` 末尾输出 `ALL_TESTS_PASS`，`build/test_summary.txt`：

```
tb_fifo:      FIFO_PASS
tb_scenario:  SCENARIO_PASS
tb_order:     ORDER_PASS
tb_recovery:  RECOVERY_PASS
frame_check:  FRAME_CHECK PASS
capacity:     CAPACITY_CHECK PASS
```

旗舰相遇场景（`build/scenario_result.txt`）：

```
ERRORS=0
FRAMES=1024
PAD_FAIL=0
BEATS_DRIVEN=256
C0_SILENCE=3
C0_LAST_FN=68
C2_FIRST_FN=70
DEADLINE_DELTA=2        # 要求 <= 96 个音频帧
TAG_B0=128 TAG_C0=64 TAG_C1=0 TAG_C2=32
PST_N=5 NST_N=1
```

独立帧检查（`build/frame_check.txt`）：

```
FRAME_CHECK PASS
frames=1024 valid_pairs=224 c0_silence=3 deadline_delta=2
```

容量核对（`build/capacity_report.txt`）：

```
CAPACITY_CHECK PASS
BG_DEPTH=128  PR_DEPTH=64  DEADLINE_F=96  NP_SLOTS=4
crunch resident=224 (128 bg + 32 active + 32 ordinary + 32 priority)
active FIFO free at trigger=33 >= refill 32
total driven budget=256 (== 256)
measured: frames=1024 deadline_delta=2 pad_fail=0
```

顺序/流控（`build/order_result.txt`）：`ERRORS=0 FRAMES=400 ORDER=4,2,3`
（P1 优先 → O1 先于 O2 同优先级）；64 对满时 `p_dat_ready=0`。

恢复边界（`build/recovery_result.txt` 与日志）：

```
R1 boundary: play_pos=8 bg_fill=11 (expect 8 / 11)
R2 retransmit classification: buf_delta=4 stale_delta=5 (expect 4 / 5)
R3 FRST report event=2 heard=7 taken=8 lo=9 hi=19
R4 NEWOPEN report inv=[9..19] valid=[9..19]
R5 query BR: found=1 heard=7 code=1
R5 query B1: found=1 heard=16 code=2
R6 PR after p feed reset: found=1 code=2 heard=3
RECOVERY_PASS  frames=512
```

波形：`build/scenario.vcd`、`build/order.vcd`、`build/recovery.vcd`（`build/` 已被 git 忽略）。

## 2. 综合结果

### 2.1 通用 Yosys 综合（`sh run.sh product`，脚本 `synth/product.ys`）

- 流程：`read_verilog`（6 个 RTL 文件）→ `hierarchy -check -top museum_audio_ctrl`
  → `proc` → `select -assert-none t:$dlatch t:$adlatch` → `synth -top` → `check -assert`
  → `stat` → 写出 `build/product_netlist.v`（约 4.4 MB）与 `build/product_netlist.json`（约 21 MB）。
- 组合锁存器断言通过（无 `$dlatch/$adlatch`，脚本以退出码 0 完成；`check` 0 problems）。
- Yosys CPU 时间约 20.8 s，峰值内存约 129 MB。
- 顶层 `museum_audio_ctrl` 综合后自身 4974 个单元（含调度/CDC 控制；子模块另行统计），
  主要原语包括 `$_DFFE_PP_`、`$_SDFFE_PP0P_`、`$_MUX_`、`$_XOR_` 等；
  所有存储器在通用 `synth` 中映射为触发器（`Number of memories: 0`）。
- README 记载的通用入口同样验证通过：
  `sh run.sh synth museum_audio_ctrl rtl/afifo.v rtl/i2s_tx.v rtl/progress_ledger.v rtl/bg_ingress.v rtl/prompt_ingress.v rtl/audio_ctrl_top.v`
  生成 `build/netlist.json` 且锁存断言通过。

### 2.2 iCE40 FPGA 映射（`sh run.sh ice40`，脚本 `synth/ice40.ys`）

`yosys synth_ice40 -top museum_audio_ctrl -device hx` 成功，`check` 报告
`Found and reported 0 problems`。展平后的顶层资源（`build/ice40-synth.log` 9.47 统计）：

| 资源 | 数量 |
|---|---:|
|  wires / wire bits | 13,353 / 76,746 |
|  cells | 49,265 |
| `SB_LUT4` | 22,791 |
| `SB_DFFE` | 23,092 |
| `SB_DFFESR` | 1,289 |
| `SB_DFFSR` | 543 |
| `SB_DFFESS` | 73 |
| `SB_DFF` | 11 |
| `SB_DFFSS` | 4 |
| `SB_CARRY` | 1,462 |
| `SB_RAM40_4K` | 0 |

说明：样本 FIFO 采用“同步写、组合读”的异步 FIFO 风格以保证三时钟域正确性，
Yosys/iCE40 未将其推断为块 RAM，而是映射为触发器阵列，因此 FF/LUT 规模偏大
（约 2.5 万 FF、2.3 万 LUT4）。这是**综合映射结果而非布局布线结果**：本环境没有
nextpnr/arachne-pnr 与器件封装约束，未做 P&R、时序收敛或比特流；若目标器件资源有限，
可把样本存储改为同步读的双口 RAM 并由 `memory_libmap` 映射到 `SB_RAM40_4K`/BRAM，
控制逻辑与协议不变。该优化不影响已验证的行为。

### 2.3 既有脚手架综合

`sh run.sh synth-fixture` 仍通过：`trace_rom` 层级检查 0 problems，生成 `build/fixture.json`。

## 3. 交付物清单

```
rtl/afifo.v              Gray 指针异步 FIFO（含清指针相干处理、填充级）
rtl/i2s_tx.v             I²S 发送器（64 槽/帧、MSB 先送、零填充）
rtl/progress_ledger.v    按编号的位置/办结台账（bclk，仅上电复位）
rtl/bg_ingress.v         nclk 背景供数域（128 对 FIFO、重传分类、查询/状态 CDC）
rtl/prompt_ingress.v     pclk 提示供数域（4×64 对槽、id 交错路由、撤销/接纳握手）
rtl/audio_ctrl_top.v     顶层 + bclk 调度器、96 拍看门狗、恢复边界锁存、调试口
tb/i2s_monitor.v         引脚级 I²S 监视器/帧解码/填充检查
tb/tb_fifo.v             FIFO 单元自检
tb/tb_scenario.v         256 对预算相遇场景 + 1024 帧记分板
tb/tb_order.v            优先级/同序/流控/64 窗长块测试
tb/tb_recovery.v         三相遇恢复边界与台账保留测试
tools/check_frames.py    独立帧 schedule 检查器
tools/capacity_check.py  RTL 参数与容量/预算核对
sim/run_tests.sh         一键全量仿真+核对
synth/product.ys          Yosys 通用综合脚本
synth/ice40.ys           Yosys iCE40 映射脚本
tools/synth_product.sh   通用综合封装与摘要
run.sh                   新增 test/cap/product/ice40 入口，保留全部旧入口
docs/ARCHITECTURE.md     架构与策略说明
docs/INTERFACE.md        端口/时序/使用说明
docs/VERIFICATION.md     验证细节与需求追溯矩阵
docs/RESULTS.md          本文件
```
