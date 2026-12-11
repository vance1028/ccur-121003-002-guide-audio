# 验证报告：仿真、容量核对与需求追溯

所有结果均由 `sh run.sh test` 一键复现（Icarus Verilog 11.0，`-g2005`；Python 3.11 以 `-I` 运行）。
最近一次全量运行（UTC 2026-12-11）：四个自检 TB 全部 `*_PASS`，独立帧检查与容量检查 PASS。

## 1. 测试台清单

| 测试台 | 文件 | 覆盖 | 结果 |
|---|---|---|---|
| `tb_fifo` | `tb/tb_fifo.v` | 异步 FIFO：128/64 同类参数的容量边界、满标志、溢出写被门控、有序读出、独立快慢时钟下 64 词并发读写与反压 | `FIFO_PASS` |
| `tb_scenario` | `tb/tb_scenario.v` + `tb/i2s_monitor.v` | 题述容量相遇全场景 + 1024 帧引脚完整性 + 256 对预算 | `SCENARIO_PASS`（`ERRORS=0`） |
| `tb_order` | `tb/tb_order.v` | 64 对槽满 `ready=0` 流控、排空后第 65 对入队（64 窗流长块）、优先抢占顺序、同优先级获准顺序、活动提示缺样等待不切换 | `ORDER_PASS`（`ORDER=4,2,3`） |
| `tb_recovery` | `tb/tb_recovery.v` | 回执延迟 + 同号重传 + 供数侧单侧复位三相遇；三类位置划分；新号近位重播；按 id 查询；办结状态跨复位保留 | `RECOVERY_PASS`（`ERRORS=0`） |
| `tools/check_frames.py` | 独立解析 `frame_schedule.log` | 不依赖 Verilog 记分板，校验 1024 帧编号、L/R 同对、tag 内连续、静音区间位置、96 拍差、预算 | `FRAME_CHECK PASS` |
| `tools/capacity_check.py` | 读 RTL 参数与 `scenario_result.txt` | 128/64/96/1024/256 常量与相遇算术、实测指标 | `CAPACITY_CHECK PASS` |

监视器 `tb/i2s_monitor.v` 在 **negedge bclk 中点采样真实引脚** `i2s_lrck/i2s_sdata`，
按 LRCK 电平分组 32 槽、解码 16 bit 样本并检查 16 bit 填充为零；bclk 停摆由各 TB 看门狗判失败。

## 2. 旗舰相遇场景的实测时间线（`build/frame_schedule.log`）

测试图案编码 `L=0x8000|{tag[3:0],pos[10:0]}`、`R=~L`，静音为 `0/0`；
tag：0=背景 B0(0x0100)，1=活动短片 C0(0x0200)，2=已撤销普通 C1(0x0301)，3=优先 C2(0x0402)。

| 帧号 fn | 现象 | 核对点 |
|---|---|---|
| 0 | 上电静音（src=BG,id=0100） | 对齐 |
| 1 | B0 pos0 | 背景先听 1 对 |
| 2–33 | C0 pos0..31（首批 32 对） | C0 被授予并起播 |
| 约 CRUNCH 时刻 | `dbg_bg_fill=127`；C0 槽 `wlevel=31` + 串行寄存器 1 对 = **32 对可读** | 与题述起点一致 |
| — | C1/C2 各 32 对前缀**逐拍交错**交入，槽填充均=32，全部握手完成 | 外部可持续交件 |
| — | C1 撤销：收到 `p_st code=3 id=0301`，p 槽归 FREE，后续无 tag2 帧 | 未起播普通提示可撤销 |
| 34–36 | **3 帧静音，`src=2 id=0200`（仍是 C0）** | 缺样输出静音且不改播 |
| 37–68 | C0 补送 pos32..63 连续播出 | 活动补送接纳通路未被后来前缀占用（独立槽 FIFO） |
| 68 | C0 最后一对 pos63（`c0_last_fn=68`） | — |
| 69 | 调度握手期间的 1 个背景过渡对 B0 pos1（数据 tag0，日志归因到切换后状态，数据校验以编码为准） | 背景暂停点精确 |
| 70–101 | **C2 pos0..31**，`c2_first_fn=70` | 优先提示在 C0 完成后 **2 帧**开始（≤96） |
| 102–227 | B0 pos2..127 续播，与 fn1 的 pos0、fn69 的 pos1 严格连续 | 背景从实际收听位置续播，无重复/交错 |
| 228–1023 | 背景 128 对耗尽后的静音 | 凑满 1024 帧窗口 |

汇总（`build/scenario_result.txt`）：

```
ERRORS=0  FRAMES=1024  PAD_FAIL=0  BEATS_DRIVEN=256
C0_SILENCE=3  C0_LAST_FN=68  C2_FIRST_FN=70  DEADLINE_DELTA=2
TAG_B0=128 TAG_C0=64 TAG_C1=0 TAG_C2=32   (VAL=224, SIL=800)
PST_N=5 NST_N=1
```

`BEATS_DRIVEN=256` 精确等于测试预算：128（背景）+32（C0 首窗）+32（C1 前缀，撤销）
+32（C2 前缀）+32（C0 补送）；串行寄存器中的样本已包含在 C0 的 32/64 对计数内。
C1 的 32 对虽被驱动但按撤销策略丢弃，不上引脚（`TAG_C1=0`）。

独立 Python 检查结论：帧号恰为 0..1023；每个 VAL 帧 `R==~L` 且解码 tag/pos 与行一致；
每个 tag 位置严格 +1；C0 的 0..31 与 32..63 被静音区间分隔；C2 启动差 2 ≤ 96；
有效解码对 224 ≤ 256。

## 3. 顺序与流控测试（`tb_order`）

- 64 对槽填满后探测第 65 个新 beat：`p_dat_ready=0, pf_full=1, wlev=64`，
  证明硬件向输入返回流控且容量硬顶 64。
- F0 起播排空后，第 65 对（idx=64）被接受，65 对块完整播出（`tag_frames[0]=65`），
  证明“64 对缓冲窗 + 流式补送”支持更长块。
- 阻塞者 C_A（普通，len=64）只送 8 对后缺样等待；随后按序交入 O1（普通，先）、
  O2（普通，后）与 P1（优先）各 4 对并结束。C_A 补满 56 对播完后，
  引脚首次出现新 tag 的顺序为 **`4(P1 优先) → 2(O1) → 3(O2)`**，
  同时验证“高优先级可在未获准普通提示之前办理”和“同优先级按获准顺序”。
- 整个过程 `pad_fail=0`、`dbg_deadline_fault=0`。

## 4. 恢复边界测试（`tb_recovery`）

在背景流 BR（id=0x0120，起点 0，20 对）上构造三相遇，并把同步点对齐到
“pos7 已听完、pos8 在串行寄存器”的帧边界（实测 `play_pos=8, bg_fill=11`）：

1. 主机回执延迟模型：主机侧认为只听到 2；真实 `heard=7`。
2. 同 id 重传 idx 4..12（9 拍，不换流号）。DUT 分类计数精确为
   **stale=5（idx4..8：已听 4..7 + 串行寄存器 8）**、
   **buffered=4（idx9..12：仍在 FIFO 的有效前缀）**；重传全部幂等吸收，
   引脚 tag5 位置连续无重复。
3. `n_feed_rst` 单侧复位后，恢复锁存报告：
   `event=2 heard=7 taken=8 lo=9 hi=19`——仍有效前缀正是 FIFO 中 9..19。
4. 主机以**新流编号 B1=0x0121 从位置 9 重播**（接近旧边界）；新打开事件报告
   `event=1 inv=[9..19] valid=[9..19]`，旧代未取走样本被正确判为刚失效；
   B1 的 9..16 共 8 对以新 tag 连续播出并办结。
5. 按编号查询：旧 id BR 仍 `found=1 heard=7 code=1`（台账不被新流覆盖）；
   新 id B1 `found=1 heard=16 code=2(DONE)`；未知 id `found=0`。
6. 优先提示 PR=0x0500 播完（code=2）后脉冲 `p_feed_rst`，再次查询
   `found=1 code=2 heard=3`——**已亮起提示编号的办结状态跨供数侧复位保留**。
7. 512 帧引脚检查无填充/连续性错误。

联调中发现并修复的两个真实缺陷（均由上述定向测试捕获）：

- **槽位复用清指针竞态**：复用 64 对提示槽时，只清写指针而写域内同步的旧读指针
  仍指向旧代，导致新代第 2 拍误判 full（`tb_order` 中 O1 只播出 1 帧）。
  修复：`afifo` 的 `wclr/rclr` 同时复位本域对端指针同步器；顶层对
  `CMD_END/CMD_CANCEL` 增加 `gen` 代际校验，迟到的旧代命令不得清新一代状态。
- **新流边界上界的 CDC 竞态**：新流打开时 n 侧清写指针会使 b 侧同步填充瞬时归零，
  报告区间上界算成 8。修复：n 侧在 `OPEN` 字 aux 字段携带旧写前沿，b 侧直接据此
  给出失效区间 `[head, old_wnext-1]`。

## 5. 原有脚手架回归

未改动既有入口语义，均已复跑通过：`sh run.sh replay normal|boundary`
（10/12 条记录）、`pins normal|boundary`、`environment normal|boundary`、
`synth-fixture`（0 problems）。注意 `samples/normal.csv` 与 `samples/boundary.hex`
内容交叉对应（文件名与可读表互换），这是仓库既有数据组织，产品测试使用自有定向激励。

## 6. 需求追溯矩阵

| 任务要求 | 实现位置 | 验证证据 |
|---|---|---|
| 普通讲解与提示各自时钟域，三路时钟 | `bg_ingress`(nclk)、`prompt_ingress`(pclk)、`i2s_tx`(bclk)、`afifo` CDC | 四个 TB 三时钟异步运行；`run.sh test` |
| 块头含流编号/起点/预计长度，顺序交付有符号左右对 | 顶层端口 `n/p_hdr_*`、样本 `*_idx/*_l/*_r`，48 bit 样本字 | scenario/order/recovery 全部按序解码 |
| 主机可撤回尚未获准起播的提示 | `p_cxl_*`、p 槽 RX 撤销、`CMD_CANCEL`、`HST_CANCELED` | scenario C1 撤销+状态+无音频帧 |
| 接纳后最迟 96 音频节拍开始 | b 调度 `DEADLINE_F=96` 帧看门狗 + `dbg_deadline_fault` | scenario 实测 Δ=2；order 全程 fault=0 |
| 同优先级按获准顺序 | `ps_seq` + `cand_best` 组合选择 | order `ORDER=4,2,3` 中 O1 先于 O2 |
| 高优先级可先于未获准普通提示办理 | `ps_prio` 优先选择 + 延迟授予 | order P1(tag4) 先于 O1/O2；scenario C2 |
| 已听到第一对的提示播到结束 | PLAY 态非抢占，完成条件=len/END 计数 | C0 64 对、C_A 64 对完整播出 |
| 缺样输出静音、继续等同一流、不改播 | FIFO 空时 `tx=0` 且保持 `src/cur_slot` | scenario fn34–36 静音且 id=0200；order C_A sil=2 |
| 背景从最后实际听过位置续播，电路样本≠听见 | `heard_pos`（帧末）/`tx_pos`（串行寄存器）/FIFO 队头三级 | scenario B0 序列 0,1 后 2..127 连续；recovery R1/R3 |
| 新编号从接近旧位置重播 | `n_hdr_id` 变化即新代，`n_hdr_start=9` | recovery B1(0x0121) 从 9 播 9..16 |
| 回执延迟+重传+单侧复位相遇时区分有效前缀/刚失效/未取走位置 | 重传分类计数、`dbg_rc_*` 边界锁存、aux 旧前沿 | recovery R2/R3/R4 数值精确断言 |
| 已亮提示编号保留办结状态 | `progress_ledger`（bclk，仅上电复位）+ gen | recovery R6 PR 跨 `p_feed_rst` 仍 code=2；R5 旧 bg id 保留 |
| 硬件向输入返回流控 | ready/valid + FIFO full + 命令 FIFO 反压 | tb_fifo 满/溢出；order 64 满 ready=0；scenario bg 满 128 |
| 背景≤128 对、活动/排队提示各≤64 对 | `BG_DEPTH=128`、`PR_DEPTH=64`、每槽独立 FIFO | capacity_check；scenario 填充观测 |
| 128 背景+32 活动+32+32 前缀相遇，均可继续交件，普通可撤，补送有通路，优先可暂不获准，完成后 96 拍内起 | 独立槽 FIFO + 调度延迟授予 + 补送路由 | tb_scenario 全流程与结果文件 |
| I²S 48 kHz 连续消费、帧格式/复位合规、时钟无缺边、1024 帧不交错/重复 | `i2s_tx` 64 槽/帧、MSB 先送、零填充；`i2s_monitor` 引脚检查 | scenario 1024 帧 `PAD_FAIL=0 ERRORS=0`；check_frames PASS |
| 256 对有效音频预算（含串行寄存器样本），编号控制另计 | 测试预算台账 `BEATS_DRIVEN=256`；控制字独立 80 bit 通道 | scenario_result + capacity_check 算术 |
| 可更换块数据、偏移、三路时钟的工程 | 参数化模块/端口/图案函数/时钟周期 | INTERFACE.md §6；TB 顶部时钟与编码可改 |
| 带恢复边界的仿真、容量核对、实际综合结果 | 4 TB + 2 Python 检查 + Yosys 通用/iCE40 综合 | `sh run.sh test`、`sh run.sh product`、`sh run.sh ice40`；见 RESULTS.md |
