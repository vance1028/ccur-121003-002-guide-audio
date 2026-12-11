# 接口说明与工程使用

顶层模块：`museum_audio_ctrl`（`rtl/audio_ctrl_top.v`），IEEE 1364-2005 可综合。
完整端口以源码端口列表为准；下表按功能分组。

## 1. 时钟与复位

| 端口 | 方向 | 说明 |
|---|---|---|
| `nclk` | in | 普通讲解（背景）供数时钟域 |
| `pclk` | in | 提示供数时钟域（普通/优先共用，块头 `p_hdr_prio` 区分） |
| `bclk` | in | I²S 比特时钟/音频帧时基（64 bclk/帧，48 kHz 时典型 3.072 MHz） |
| `n_rst/p_rst/b_rst` | in | 各域同步高有效复位（上电复位） |
| `n_feed_rst/p_feed_rst` | in | 供数侧单侧复位事件，在各自时钟域为高 1~2 拍脉冲；不清台账/播放位置 |

三路时钟相互异步，所有跨域信号经 Gray 异步 FIFO。

## 2. 背景（普通讲解）主机通道，nclk 域

块头（valid/ready 握手，单拍）：

| 端口 | 位宽 | 含义 |
|---|---|---|
| `n_hdr_valid / n_hdr_ready` | 1 | 块头握手；ready 受命令 FIFO 与命令待发状态流控 |
| `n_hdr_id` | 16 | 流编号；**重新开放的新流必须换号**，同号重发视为复送/再锚定 |
| `n_hdr_start` | 16 | 本块首对的绝对样本序号（16 bit 模 65536） |
| `n_hdr_len` | 9 | 预计总对数（≤128；填 0 表示以 `n_end` 实际交付计数为准） |

样本（每拍一对左右，有符号 16 bit）：

| 端口 | 位宽 | 含义 |
|---|---|---|
| `n_dat_valid / n_dat_ready` | 1 | 样本握手；FIFO 满时 ready=0（流控） |
| `n_dat_idx` | 16 | 本对在流内的序号（首拍通常等于 `n_hdr_start`，回绕合法） |
| `n_dat_l / n_dat_r` | signed 16 | 左、右声道样本；同一拍交付同一连续位置的一对 |
| `n_end` | in | 块结束脉冲（nclk 单拍高）；硬件以实际新入队对数作为结束计数 |

状态与查询（nclk 域）：

| 端口 | 说明 |
|---|---|
| `n_st_valid/n_st_ready/n_st_id[15:0]/n_st_code[3:0]` | 背景事件队列（`2=办结`），valid/ready 弹出 |
| `nq_req/nq_ack/nq_id[15:0]` | 按编号独立查询请求/应答脉冲与查询 id |
| `nq_heard[15:0]/nq_taken[15:0]/nq_found/nq_code[3:0]` | 最后听完位置、已入串行寄存器位置、台账命中、办结码（1 在播/见，2 办结，3 撤销） |

## 3. 提示主机通道，pclk 域

块头与背景同构，额外：

| 端口 | 说明 |
|---|---|
| `p_hdr_prio` | 1=优先提示，0=普通提示；同优先级按开放顺序 |
| `p_dat_id[15:0]` | 每个样本 beat 携带的提示编号，因此多个块可逐拍交错交入 |
| `p_end_valid/p_end_ready/p_end_id` | 块结束握手（按 id） |
| `p_cxl_valid/p_cxl_ready/p_cxl_id` | 撤回**尚未获准起播（RX）**的提示；已接纳不可撤 |
| `p_st_*` | 提示状态队列：`1=已接纳(ACCEPT)`、`2=办结(DONE)`、`3=已撤销(CANCELED)`、`4=拒绝` |
| `pq_*` | 提示编号进度/办结查询，语义同 `nq_*` |

接纳时序要点：硬件在调度器选中提示并完成 p↔b 授予握手后，才在 `p_st` 上给出
`code=1`；从该授予时刻起算，首对样本进入 I²S 的延迟由 96 帧看门狗约束。

## 4. I²S 引脚（bclk 域）与调试口

| 端口 | 说明 |
|---|---|
| `i2s_lrck` | 帧声道选择：槽 0..31 左=0，32..63 右=1 |
| `i2s_sdata` | 串行数据，MSB 先送；16 bit 样本在每声道前 16 槽，后 16 槽填零 |
| `dbg_bitcnt[6:0]` | 0..63 槽计数 |
| `dbg_frame_end` | `bitcnt==63` 单拍脉冲 |
| `dbg_src[2:0]` | 当前帧源：0 静音、1 背景、2 提示 |
| `dbg_play_id[15:0] / dbg_play_pos[15:0]` | 串行寄存器中当前对的流编号与位置 |
| `dbg_bg_fill[7:0]` | 背景 FIFO 填充对数（b 域） |
| `dbg_slot_sel[1:0] / dbg_slot_fill[7:0]` | 选择并读取 4 个提示槽之一的 FIFO 填充 |
| `dbg_deadline_fault` | 96 拍启动违约 sticky |
| `dbg_rc_count[7:0]/dbg_rc_event[7:0]` | 恢复边界事件计数与最新事件码（1 新流打开，2 n 侧复位，3 p 侧复位，4 同号再锚定） |
| `dbg_rc_heard/taken/lo/hi/invlo/invhi[15:0]` | 恢复边界三类位置（已听/在串行寄存器/有效前缀/刚失效区间） |
| `dbg_n_retx_buf/stale`、`dbg_p_retx_buf/stale[15:0]` | 重传分类计数（缓冲窗内幂等吸收 / 陈旧丢弃） |

## 5. 仿真与综合命令

```sh
sh run.sh test          # 编译并运行全部自检 TB + 独立帧检查 + 容量核对（推荐入口）
sh run.sh cap           # 仅容量/预算核对（读取 build/scenario_result.txt）
sh run.sh product       # Yosys 通用综合：层级/锁存检查 + 网表 build/product_netlist.{v,json}
sh run.sh ice40         # Yosys synth_ice40 映射，输出 build/ice40-synth.log 资源表
# 既有的刺激/回放入口（不依赖产品 RTL，保持不变）：
sh run.sh replay normal|boundary
sh run.sh pins normal|boundary
sh run.sh environment normal|boundary
sh run.sh synth-fixture
# README 记载的通用综合入口：
sh run.sh synth museum_audio_ctrl rtl/afifo.v rtl/i2s_tx.v rtl/progress_ledger.v \
    rtl/bg_ingress.v rtl/prompt_ingress.v rtl/audio_ctrl_top.v
```

测试产物（`build/` 已被 .gitignore 忽略）：

- `tb_scenario.log` / `build/scenario_result.txt` / `build/frame_schedule.log` /
  `build/scenario.vcd`：256 对预算的相遇场景与 1024 帧引脚记录；
- `tb_order.log` / `build/order_result.txt` / `build/order_schedule.log` / `order.vcd`；
- `tb_recovery.log` / `build/recovery_result.txt` / `build/recovery_schedule.log` / `recovery.vcd`；
- `tb_fifo.log`；
- `build/frame_check.txt`、`build/capacity_report.txt`、`build/test_summary.txt`；
- `build/product-synth.log`、`build/ice40-synth.log`、网表与 JSON。

## 6. 替换块数据/偏移/时钟

- 换音频数据：在 TB/激励侧把 `enc_l/enc_r` 图案换成任意 `signed [15:0]`（可由
  `samples/payload.csv` 或自建 hex `$readmemh` 载入）；RTL 不假设具体波形。
- 换起点：改块头 `*_hdr_start` 与对应样本 `idx`（模 16 bit 连续即可）。
- 换时钟：改 TB 顶部三个 `always #...`；或在板级把 `nclk/pclk/bclk` 接到实际时钟源。
  96 拍时限按 I²S 帧计数，bclk 为 48 kHz×64=3.072 MHz 时对应 2 ms。
