# Phase 2 加固版现场验收

版本标记为 turntable-phase2。此包包含 Phase 1 全部功能与第二阶段改变。实机状态为 BLOCKED，开发机没有接入设备。先读同目录的 Phase1-验收.md，执行其中的安全检查与 A01 至 A10。若已有第一阶段现场结果，请用相同接线、负载、供电和测试工况重测并保存对照。

## 交付和回退

从 ZIP 根目录读取 MANIFEST.json 中的 controller 和 gui Git 提交。Controller/firmware 中三个 HEX 必须与同包 GUI 搭配使用。两个仓库分支均为 codex/turntable-reliability。回退到 Phase 1 可直接取上一阶段整包，或在两个仓库分别使用 git archive 按 turntable-phase1 导出到新目录。旧工程基线请见第一阶段文档。现场保留上次确认可用的固件、参数及硬件接线记录，禁止把“已编译”当作“可直接带载”。

## 新增行为和限制

- USART3 RX 为 256 字节循环 DMA。HT、TC、IDLE 读取实时 DMA 写指针，转入容量为 511 字节的带时间戳队列。TX 有空闲、等待换向、发送中三个状态。一次只允许一个未完成应答。普通事务使用 30 ms 窗口，ADC 零点重采仍包含 20 ms 等待和同步采样，窗口为 180 ms。重采仅在停机、功率隔离且两轴空闲时验证。
- 从机需要先收到轮询并完成停机握手才接受运动写入。主控队头运动任务超过 250 ms 会丢弃并请求停机。从机不执行在接收队列滞留至少 30 ms 的运动命令。迟到的有效停机仍执行。两轴顺序下发，无法保证同时生效。禁止依赖此方案实现逐点同步插补。
- 角度、原始帧、DWT 时间戳、样本号和有效标志成组发布。速度用实际采样时间差。仍沿用 19 位 SSI 提取规则，未假设厂商告警位格式。没有编码器手册时无法保证识别近零处的全零故障、连续恒值或所有格式错误。传统 12 字节位置帧没有校验和，不能证明任意损坏都可被发现。
- 主从启动后开启 IWDG，分频 64、重载 499，按 32 kHz 估算约 1 s，实测取决于 LSI。主循环和毫秒时基均要推进。从控运行时还要有控制进度和有效 SSI。独立的 SysTick 监测到控制未更新超过 3 ms 会先关停并锁存故障 7，此时系统可能继续正常喂狗。链路中断使用停机流程，无须强制 MCU 复位。调试器停核可能触发复位。寄存器参考 [ST G4 IWDG](https://github.com/STMicroelectronics/stm32g4xx-hal-driver/blob/master/Inc/stm32g4xx_ll_iwdg.h) 和 [ST F4 IWDG](https://github.com/STMicroelectronics/stm32f4xx-hal-driver/blob/master/Inc/stm32f4xx_ll_iwdg.h)。
- last_trip 在 RAM 保留最近一次锁存的控制故障，下一次新故障可覆盖，MCU 复位后会丢失。reset_flags 为启动时的 RCC 状态。没有新增引脚、Break 接线或非易失存储。硬件急停及制动能力仍需独立验证。
- GUI 约每 250 ms 检查一次健康帧，超过 750 ms 无有效健康帧时暂停续约，尝试两轴停机并限制其他下发。通信恢复不自动重放使能。离线和待停机回读时禁止该轴使能。状态回读只表明控制器报告的功率状态，不能证明机构已静止。

## 现场采证

只在受控环境使用。以下命令在 GUI 目录执行。原始日志包含串口命令和设备数据，请现场保管。串口由 GUI 独占，无需另开 monitor。

~~~powershell
$env:TURNTABLE_LOG_DIR = Join-Path $PWD 'evidence'
python -B turntable_control.py
~~~

每次连接生成独立的 turntable-*.jsonl。关闭界面后离线分析指定文件，命令不会打开串口。

~~~powershell
$log = Get-ChildItem -LiteralPath ./evidence -Filter '*.jsonl' | Sort-Object LastWriteTime -Descending | Select-Object -First 1
python -B serial_evidence.py $log.FullName | Set-Content -Encoding utf8 ./evidence/summary.json
~~~

- 每行包含单调时钟 ns、方向 dir 和十六进制原始字节 hex。时间是电脑端读写批次，不能替代 MCU 采样时刻。日志按批次写到本地磁盘，避免慢速网络盘。
- positions、telemetry、health 为各类帧数。discarded_bytes 为跳过的字节数，partial_bytes 为结尾残留。max_position_gap_ms 是电脑端最长位置更新间隔。zero_transitions 仅统计由非零变成精确零，包含合法跨零。examples 保存前 20 次原始帧和上一角度。fault_frames 键为轴号/故障码。
- counter_first、counter_last 的顺序为两轴 SSI 启动错误、两轴拒绝数、两轴 SPI 错误、主控有效帧、无效帧、丢弃及发送错误合计、主控上位机端 UART 错误。按无符号 32 位计算差值。先排除板卡复位。板间 CRC 和 DMA 统计需另外读取调试器。
- 按 Phase 1 离线命令复验，加跑 python -B test_link.py。开发机 4 组 C 测试和 5 个 Python 脚本通过。control_test 使用合成传感器和模拟定时器运行实际俯仰控制逻辑，未测到实际电流、声压、PWM 物理输出或硬件复位。

## 第二阶段增量验收

|编号|测试方法|预期与必须保留的证据|
|---|---|---|
|B01|模拟总线反复跨越 DMA 半满和回绕，重复触发 IDLE，混合短轮询、PID、ESO、LFF 回报|无重复请求、无帧错位。正常交通下 slave_uart_errors、slave_uart_tx_errors、rs_invalid_crc、rs_invalid_length 和 rs_partial_timeouts 不增加。记录 slave_rx_peak|
|B02|隔离测试台注入过期运动、忙时停机、发送不完成、接收异常|旧运动不执行，停机仍生效，无窗口外应答。记录 slave_stale_requests、slave_rx_restarts、bus_tx_recoveries、host_tx_recoveries 与下一次通信恢复时间|
|B03|逻辑条件下分别重启一块从控和主控|重新轮询和停机确认后才能重新使能。无自动回放。记录 link_state、故障 4 和实际 PWM 状态|
|B04|模拟板卡与 GUI 连接后仅中断健康回报，保持主机写入可用|750 ms 后下一轮检查触发暂停续约与两轴停机，界面显示未知。恢复后无自动使能。比对 JSONL 中最后心跳、停机发送和状态回读时刻|
|B05|功率级隔离，用测试构建模拟主循环停滞。单独在离线控制测试中模拟 ADC 停更|前者复位后保持停机，记录 reset_flags、watchdog_refreshes 和实际复位延迟。后者应锁存故障 7。不要以带电停核代替|
|B06|相同低风险工况下比较两版本，每个轴和双轴分别记录 10 分钟，随后做至少 30 分钟稳定性观察|正常区间无意外复位、失联、假零或异常声响。状态帧标称约 20 Hz，建议对超过 150 ms 的空洞逐条排查。记录控制最坏周期、采样间隔和栈高水位|
|B07|重放 0°、359° 跨界以及上位机冲突角度 136.093826° 和 142.070389°|对照 JSONL 原始位置、界面、published 和 ssi_raw_frame，合法跨零不报异常，异常跳变有来源证据。保留故障前后至少 2 s 原始数据|

## 验收 AI 返回模板

~~~json
{
  "stage": "turntable-phase2",
  "controller_commit": "",
  "gui_commit": "",
  "firmware_hashes_checked": false,
  "setup": {"board_ids": [], "load": "", "supply_v": null, "encoder": "", "brake": ""},
  "cases": [{"id": "B01", "status": "BLOCKED", "measurements": {}, "evidence": [], "notes": ""}],
  "first_failure": null,
  "remaining_risks": [],
  "release_decision": "BLOCKED"
}
~~~

逐项填完 A01 至 A10、B01 至 B07。仅采用 PASS、FAIL、BLOCKED。未做、条件不明、证据不足都标 BLOCKED。异常时先保留证据，停止后续带电测试并报告，不自行调整保护阈值、PID 或引脚。
