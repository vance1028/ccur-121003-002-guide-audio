# 双时钟讲解器语音插播与播放位置确认

用于民用服务终端的数字硬件工程。`protocol.md` 记录板侧接口及合成输入记录。`samples` 下的数据为本地构造的设备刺激片段，可改写以组成其他时序。

工具环境为 Linux，Icarus Verilog 11.0、Yosys 0.23 和 POSIX shell。Verilog 采用 IEEE 1364-2005。

从项目根目录运行 `sh run.sh replay normal` 或 `sh run.sh replay boundary`，可查看输入记录及 `build/input.vcd`。`sh run.sh synth-fixture` 合成只读刺激 ROM，并运行锁存器及结构检查。两个入口仅覆盖现有合成刺激数据与回放，不涉及产品控制功能。

`sh run.sh pins normal` 和 `sh run.sh pins boundary` 单独驱动模拟外部引脚，输出时序日志和 `build/pins.vcd`。这个入口没有连接产品 RTL，可独立观察外设时钟、信号及边界刺激。

`sh run.sh environment normal` 或 `sh run.sh environment boundary` 可单独观察设备运行约定中的外部刺激。该入口输出 `build/environment.vcd`。

硬件源文件准备好后，使用 `sh run.sh synth <顶层模块名> <Verilog 源文件列表>` 检查层级、组合锁存器及实际综合网表，构建输出位于 build 目录。RTL 逻辑与测试平台可以独立组织。

## 产品 RTL：三时钟音频控制（本任务交付）

`rtl/` 下为可综合 Verilog-2005 产品工程，顶层 `museum_audio_ctrl`：
`nclk`（普通讲解供数）、`pclk`（普通+优先提示供数，块头带优先级、样本按编号打标可交错）、
`bclk`（I²S 比特时基，64 bclk/帧）三域经 Gray 异步 FIFO 互联；
背景缓冲 128 对、4 个提示上下文各 64 对；调度实现优先级+获准顺序、起播 96 帧时限、
已起播提示非抢占与缺样静音等待、按实际收听位置续播、同号重传幂等分类、
单侧复位/新流重播的恢复边界区分，以及跨复位保留的编号办结台账；
I²S 为左先右后、16 bit MSB 先送、余位填零。设计说明见 `docs/ARCHITECTURE.md`，
端口与时序见 `docs/INTERFACE.md`，需求追溯见 `docs/VERIFICATION.md`，实测结果见 `docs/RESULTS.md`。

```sh
sh run.sh test       # 编译运行 tb_fifo/tb_scenario/tb_order/tb_recovery，
                     # 并执行 tools/check_frames.py 与 tools/capacity_check.py
sh run.sh cap        # 仅容量与 256 对预算核对
sh run.sh product    # Yosys 通用综合（锁存断言 + 网表 build/product_netlist.v/json）
sh run.sh ice40      # Yosys synth_ice40 资源映射（build/ice40-synth.log）
```

四个自检台覆盖：FIFO CDC 单元；题述“128 背景已满 + 活动提示剩 32 对将缺样 +
普通/优先各 32 对前缀 + 撤销 + 补送 + 优先 96 拍内起播”的完整相遇（256 对预算、
1024 帧引脚无交错/重复，实测优先启动差 2 帧）；优先级跨越与同优先级顺序、64 对满流控；
回执延迟+重传+供数侧复位三相遇的恢复边界与办结状态保留。波形与日志在 `build/*.vcd`、
`build/tb_*.log`、`build/*result.txt`、`build/frame_schedule.log`。

