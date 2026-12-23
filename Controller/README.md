# 转台 RS‑485 主从工程

当前版本是 Phase 2。见 [Phase 1 基础验收](docs/Phase1-验收.md) 和 [Phase 2 增量验收及原始日志](docs/Phase2-验收.md)。首次测试先隔离功率级。

这套工程由一块正点原子 ATK-DMF407 和两块 ATK-DMG474 组成。F407 处理上位机和跟踪输入，G474 各自控制一台电机。

## 在 CLion 中打开

打开本目录。使用 CMake 的 `MinSizeRel` 配置编译，建议调试时切换到 `Debug`。构建需要 Ninja 和可从 PATH 找到的 STM32 Arm GNU 工具链（`arm-none-eabi-gcc`、`objcopy`、`size`）。

| CMake 目标 | 板卡 | 固件 |
|---|---|---|
| `DMF407_Master` | ATK-DMF407 主控 | `DMF407_Master.hex` |
| `DMG474_SP` | ATK-DMG474 水平轴 | `DMG474_SP.hex` |
| `DMG474_FY` | ATK-DMG474 俯仰轴 | `DMG474_FY.hex` |

常规预设的构建产物在 `build/MinSizeRel/firmware`。本次实测的主控镜像存放在 [firmware/uart4](firmware/uart4)，使用 MinSizeRel 编译。原始交付包中的 `firmware/DMF407_Master.hex` 和本次修改前的旧构建仍使用 USART2，重新烧录时请核对路径。

[主控 CubeMX 配置](master_f407/DMF407_Master.ioc) · [从控 CubeMX 配置](slave_g474/DMG474_Slave.ioc)

两份外设初始化代码由 CubeMX 生成。G474 以原工程的水平轴外设配置为基础。F407 使用本机已有 F4 驱动、启动文件和系统源文件。重新用 CubeMX 生成时需要 STM32CubeF4 V1.28.3 和 STM32CubeG4 V1.6.2。应用入口和 ADC1 用户逻辑在 `USER CODE` 区块内，根目录的 CMake 项目负责将一个从控工程编译为两种轴角色。

## 接线

| 链路 | 板端 |
|---|---|
| 电脑 ↔ 主控 | DMF407 的 `USB_TTL`，通过 JP7 连到 USART1（PB6/PB7），115200 8N1。原上位机选择 F407 对应的 COM 口。 |
| 主控 485 ↔ 两块从控 485 | DMF407 的 CN3 上 RS‑485 A/B，USART3（PB10/PB11），板载自动收发。DMG474 工程当前配置 USART3（PB10/PB11），以对应板卡的原理图或实物验证收发器连线、是否自动收发和端子标记。 |
| 跟踪源 → 主控 | ATK 模块接口 CN24，UART4 只接收，115200 8N1。485 转 TTL 模块的 3.3 V 兼容输出 RO 接 PC11（RX），逻辑侧 GND 接主控 GND。PC10 留空。相机 A/B 接转换模块。 |
| 两台电机和 SSI 编码器 | 两块 DMG474 都使用原水平轴对应的 PWM、ADC1 电流/母线采样和 SPI1 SSI 接线。电机方向、相序和电角度先各自确认。 |

485 采用线形总线。两段线的 A 对 A、B 对 B，中间节点短接到主干。两个物理末端各有一只跨接 A/B 的 120 Ω 终端，已有板载终端可用。接线前单板断电测量，三板接好并断电后跨 A/B 合计约 60 Ω。非隔离接口应按各板要求接信号参考地。

## 相机接收诊断

USART2 已停用。相机帧为 `A5 5A 03 XL XH YL YH SUM 0D 0A`，X、Y 分别为水平和俯仰有符号 16 位小端数。SUM 是从 03 到 YH 五个字节之和的低 8 位。

使用与板上镜像配套的 ELF，通过 SWD 在运行中观察 `tracking_diag`。计数从本次启动开始，比较两次读数的增量。无需使能电机。

- `bytes` 统计主循环读到的字节，`valid_frames` 统计有效帧，`invalid_frames` 统计已识别帧头且收满 10 字节后未通过检查的帧。无帧头的杂字节和未收满的片段不计入坏帧。
- `rx_errors` 统计 UART 接收错误和软件缓冲区溢出。上位机常规状态帧未增加这些字段。
- `last_byte_ms` 和 `last_valid_ms` 是最近处理字节和有效帧时的系统毫秒计数。`x` 和 `y` 保留最后一次有效值。仅在已收到有效帧且帧龄小于 150 ms 时数据新鲜。

## 运行行为

- 总线地址 0 对应水平轴，地址 1 对应俯仰轴。F407 串行轮询，一次只等待一个被寻址的从机应答。板间帧带 CRC 和序号，F407 对上位机继续使用原报文格式和约 50 ms 的状态周期。
- F407 支持独立开关机、单轴及双轴位置、速度、目标状态、PID、跟踪、电角度标定和三相电流诊断，水平轴继续提供扫频、ESO 和 LFF 命令与回报。双轴位置指令转成两条单轴事务，在总线上依次执行。
- 两块 G474 的电机上电保持关闭。G474 连续 500 ms 未收到有效的主控报文时断能，恢复后需要再次使能。配套上位机把故障 4 标为链路异常，需要现场确认功率状态。失联时角度字段保留最近一次读数，速度、电流和使能状态清零。
- 当前失联策略适用于不带负载的台架验证。俯仰机构带负载前，确认断能时的机械保持能力和所需的失联动作。

## 验证

`tests/master_protocol_test.c` 用模拟两从机验证帧校验、位置与速度路由、PID 多回复、标定、LFF 长回复、跟踪数据转发和掉线恢复。测试工程使用本机 C 编译器，可以单独打开 `tests` 构建，或执行下列命令。

```powershell
cmake -S tests -B build/host-tests -G Ninja
cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure
```

实物联调先只接 F407 和一块 G474，电机功率级暂不接负载，检查总线应答、原上位机角度回传、使能和停机。然后接入第二块，分别核对轴号、电角度偏置、俯仰限位，再验证双轴给定、跟踪和掉线策略。
