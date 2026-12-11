# 架构设计：博物馆讲解器三时钟音频控制器

对应任务：双时钟来件（普通讲解 `nclk`、提示 `pclk`）+ 功放 I²S 比特时钟 `bclk`，
可综合 Verilog-2005（IEEE 1364-2005），仿真器 Icarus Verilog 11，综合器 Yosys 0.23。

## 1. 三个时钟域与复位

| 时钟 | 域 | 用途 | 仿真周期（可更换） |
|---|---|---|---|
| `nclk` | 背景/普通讲解供数域 | 背景块头、采样、结束、单侧复位、背景查询 | 5 ns（2.5/2.5 占空） |
| `pclk` | 提示供数域 | 普通+优先提示共用，块头带 `prio`，采样/结束/撤销按 16 bit 编号打标、可交错 | 7 ns |
| `bclk` | 音频/I²S 域 | 64 个 bclk 一帧（左右各 32 槽），帧内调度、位置记账、台账、I²S 串行化 | 20 ns（帧 1.28 µs） |

三个复位 `n_rst/p_rst/b_rst` 均为**各域同步高有效**，由测试平台同时保持后分别释放。
另有 `n_feed_rst / p_feed_rst` 是供数侧的**单侧复位事件脉冲**（对应记录 kind=6），
只通知对应供数域“供数端已复位”，**不清空 bclk 域的播放位置与办结台账**。

所有跨域数据/控制都走 Gray 指针异步 FIFO（`rtl/afifo.v`），没有裸多 bit 总线跨时钟。

## 2. 模块划分

```
museum_audio_ctrl            rtl/audio_ctrl_top.v   顶层 + bclk 调度器/恢复边界/调试口
├── bg_ingress               rtl/bg_ingress.v      nclk 域：背景协议、128 对 FIFO、
│                            │                      重传分类、n↔b 命令/状态 FIFO、查询桥、状态队列
│   └── afifo (48×128)       样本字 {idx[15:0],L[15:0],R[15:0]}
├── prompt_ingress #(NP=4)   rtl/prompt_ingress.v  pclk 域：4 个提示上下文、按 id 路由、
│                            │                      每槽 64 对 FIFO、撤销/接纳握手、p↔b 控制
│   └── afifo ×4 (48×64)
├── i2s_tx                   rtl/i2s_tx.v           bclk 域 I²S 主发送器（LRCK/SDATA/bitcnt）
└── progress_ledger #(16)    rtl/progress_ledger.v  bclk 域按 (tag,id) 的办结/位置台账，仅上电复位
```

控制字/状态字统一 80 bit，字段映射见 `rtl/audio_ctrl_top.v` 头部注释：

```
[79:76] code   [75:60] id      [59:44] start/heard/done_id
[43:28] taken / 旧写前沿(aux)   [27] found
[26:24] slot   [23:20] gen      [19:12] 获准顺序 seq   [11] prio
[10:2]  len / 实际交付对数 / 台账 code([10:7])   [1:0] 保留
```

命令码：`OPEN/END/CANCEL/QUERY/ACK/NACK/FRST`（p→b、n→b）；
状态码：`ST_ADMIT/ST_DONE/ST_QRESP`（b→p、b→n）。
主机状态码（`p_st_code/n_st_code`）：`1=已接纳起播 ACCEPT，2=办结 DONE，3=已撤销 CANCELED，4=拒绝`。

## 3. 容量与缓冲策略（硬约束）

- 背景样本 FIFO：**128 对**，深度 128，写侧 nclk、读侧 bclk；满时 `n_dat_ready=0` 返回流控。
- 每个提示上下文样本 FIFO：**64 对**，共 4 个槽（1 个活动 + 至多 3 个排队/接收）。
  每槽独立 FIFO 意味着后来提示的前缀**在物理上不可能占掉活动短片的补送空间**；
  活动槽在 32 对可读时（31 在 FIFO + 1 在串行寄存器）尚有 33 个空位，足够一次 32 对补送。
- 控制 FIFO：n→b / p→b 深度 16；b→n / b→p 深度 8；主机状态队列深度 16。
- 台账 16 条 `(域tag,id)` 记录，写策略为同 id 更新、空槽分配、表满淘汰 0 号；
  编号与控制位不占用音频样本预算。

样本字携带 16 bit 流内序号 `idx`，因此重传/续播都能按位置判定，而不是只靠字节计数。

## 4. 提示生命周期与调度规则

p 域每槽状态：`FREE → RX（块头+前缀到达，可撤销）→ ACKED（b 调度器已授予起播）→ FREE（收到 ST_DONE）`。
b 域镜像额外有 `REQ（已发 ST_ADMIT，等待 p 的 ACK/NACK）→ PLAY`。

关键流程：

1. 块头握手（`p_hdr_valid/ready`）分配槽位与 `gen`，登记 `seq_cnt` 作为“获准/开放顺序”，
   向 b 发 `CMD_OPEN`；样本 beat 带 `p_dat_id`，p 域组合查表路由到对应槽 FIFO，
   支持普通/优先提示以及多个块**逐拍交错**交入。
2. 撤销通道只对 `RX` 态生效：p 域立即置空槽、清该槽写指针、向主机队列返回 `CANCELED`，
   并发 `CMD_CANCEL(slot,gen)`；b 域按 **gen 校验**后清镜像与读指针、写台账 `CANCELED`。
   已 `ACKED`（已告知接纳）的提示不可撤销。
3. b 域在每个 I²S 帧末（`bitcnt==63`）运行调度：
   - 先把当前串行寄存器中的那一对计为“已听完”（其最后一位就在本帧末尾），更新
     `heard_pos / ps_heard` 与台账；
   - 若活动提示达到声明长度或 `END` 实际计数，则该提示**播到结束**，发 `ST_DONE`；
   - 候选必须是 b 镜像 `RX` 且 FIFO 非空（至少有一对起播前缀）；
     选择规则：**`prio=1` 优先；同优先级取 `seq` 最小（按获准/开放顺序）**；
   - 选中后进入 `REQ`，经 b→p 的 `ST_ADMIT`（可同时捎带上一个办结 id，使 p 先排 DONE 再排 ACCEPT）
     与 p→b 的 `CMD_ACK/NACK` 完成跨域授予；p 在收到 `ST_ADMIT` 时才向主机发
     `HST_ACCEPT`（即“告知已接纳”），并在槽仍为 RX 且 gen 匹配时回 ACK，否则回 NACK；
   - ACK 到达后，在下一个帧边界把该槽首对装入 I²S 发送寄存器。
4. **96 音频节拍看门狗**：b 从发出 `ST_ADMIT` 的帧边界开始对 `dl_cnt[slot]` 计帧，
   到首对实际装入时若 `> DEADLINE_F(=96)`，置 sticky `dbg_deadline_fault`。
   实测相遇场景为 2 帧（见 `docs/RESULTS.md`）。
5. **不可抢占/缺样静音**：提示一旦开始，即使 FIFO 空了，帧源选择仍锁定同一槽，
   发送 `0/0` 静音并继续等待该流的下一样本；不会改播其他流。补送到达后从下一位置续播。
6. 背景是默认源；提示授予的 CDC 握手期间可继续播背景（至多几帧），ACK 后在帧边界切换，
   保证每帧左右同属一个连续位置、不在帧中途换源。

## 5. 背景续播、真实收听位置与恢复边界

- 背景只有在收到**新的流编号 `CMD_OPEN`（id 变化）**时才作废旧一代未听样本；
  同 id 的块头重发只做再锚定，不清缓冲。
- 三级位置量（bclk 域，调试口与查询口可见）：
  - `heard_pos`：最后一个完整播完（最后一位已移出）的位置——进展回执/查询的权威值；
  - `sr_pos / tx_pos`：当前已装入 I²S 串行发送寄存器、尚未播完的一对（“已被功放取走但未听完”）；
  - FIFO 队头 `bg_rdata[47:32]` 与 `rlevel`：仍在电路中、尚未被功放取走的位置。
- 主机可经 `nq_*/pq_*` 请求按编号独立查询（请求经命令 FIFO 到 b 查台账，
  应答经状态 FIFO 返回 `heard/taken/found/code`），查询本身走完整 CDC，不依赖主机会话状态。
- **重传分类**（供数域，按 16 bit 模运算与 FIFO 填充窗）：
  来样序号等于 `wnext` → 新样本入 FIFO；否则按 `behind=(wnext-idx)` 与同步后的填充量比较：
  落在缓冲窗内 → “仍有效前缀的重传”，幂等吸收、不重复入队；
  早于队头（已取走/已听）→ 陈旧重传，吸收丢弃。两类各有计数
  `dbg_n_retx_buf/stale`、`dbg_p_retx_buf/stale`。
- **恢复边界锁存器** `dbg_rc_*`：
  - `n_feed_rst`（event=2）：锁存 `heard/taken` 与当时 FIFO 有效前缀 `[lo,hi]`，不清缓冲；
  - 新流编号打开（event=1）：把旧代 FIFO 前缀 `[invlo,invhi]` 标记为“刚失效样本”，
    范围上界由 n 侧在 `OPEN` 字 `[43:28]` 携带的旧写前沿给出，避免清指针 CDC 竞态；
  - `p_feed_rst`（event=3）：记录提示域单侧复位事件，台账保持。
- 台账位于 bclk 域且只受 `b_rst`（上电/总复位）清除；供数侧单侧复位与新流打开都不删除
  已亮起提示编号的 `DONE/CANCELED` 办结状态（`tb_recovery` R6 实测）。

## 6. I²S 接口契约（`rtl/i2s_tx.v` + `tb/i2s_monitor.v`）

- `bclk` 为外部输入的比特时基（三路时钟之一，工程中可更换频率/来源）；
  每帧 64 个 bclk，`bitcnt=0..63`；`frame_end` 在 `bitcnt==63` 那一拍为高，
  顶层据此退役本帧并弹出下一帧样本。
- `lrck` 在发射 `bitcnt` 对应槽位的同一沿更新：槽 0..31 为左（0），32..63 为右（1）。
- 槽位 k 的数据在第 k 个 posedge 更新、在随后 negedge 稳定；监视器在 negedge 中点采样。
- 每个 32 bit 槽的高 16 bit 为有符号二补码样本（MSB 先送），低 16 bit 填零；
  左声道先于右声道，同一对样本的 L/R 在同一帧交付。
- DUT 不产生也不停 `bclk`；监视器按 LRCK 电平自行分组 32 bit，并校验填充位；
  若 bclk 停摆，测试看门狗超时失败。1024 帧完整性由 `tb_scenario` 与
  `tools/check_frames.py` 双重核对。

## 7. 流控

- 块头通道：`hdr_ready = 命令FIFO未满 && 命令待发寄存器空闲 &&（存在同 id 槽或空闲槽）`。
- 样本通道：目标槽为新样本且 FIFO 满时 `dat_ready=0`；重传类 beat 始终可接收（幂等吸收）；
  未知 id 的 beat 直接吸收并计数，不会卡死总线。
- 主机状态通道为 valid/ready 队列；查询与事件应答不阻塞音频通路。
- 所有 FIFO 满/空标志在各自时钟域内使用 Gray 指针同步；`wclr/rclr` 同时清本域指针与
  对端指针同步器，保证槽位复用/撤销后不会出现虚假满（该竞态在联调中由 `tb_order`
  复现并修复，见 VERIFICATION 的缺陷记录）。

## 8. 可更换性

- 容量/槽数/96 拍阈值均为模块参数：`BG_DEPTH/BG_AW、PR_DEPTH/PR_AW、NP_SLOTS、DEADLINE_F、LEDGER_N`。
- 块数据由主机接口逐拍提供（`*_dat_l/r`），块起点由块头 `*_hdr_start` 给定；
  测试中的图案编码 `L=0x8000|{tag[3:0],pos[10:0]}, R=~L` 只是本地可改写的刺激图案，
  可替换为 `samples/payload.csv` 那样的真实音频数值（任意有符号 16 bit）。
- 三路时钟周期在各 TB 顶部以 `always #...` 给出，可按板级时钟（如 bclk=3.072 MHz）更换；
  96 拍按帧计数，与具体频率无关。
