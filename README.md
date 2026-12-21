# STM32F407 + LAN9252 EtherCAT 从站（SOES）— 电机桥接固件

EtherCAT 开发板 V3.1（STM32F407ZET6 + LAN9252，SPI 连接），SOES 3.2.1 中断模式。
本板把 EtherCAT 主站的命令转发到 CAN 上的电机控制板，再把电机反馈送回主站：

```
EtherCAT 主站 ──EtherCAT── LAN9252 ──SPI1── STM32F407 ──CAN1 (TJA1050)── 电机控制板
```

> 当前是框架版本：数据通路完整、可编译，但 **CAN 帧格式是占位协议**，需要和电机板对齐后再联调。

## 1. 工作流程与代码对应

| 流程图步骤 | 代码位置 |
|---|---|
| STM32 上电，初始化 SPI / GPIO / CAN | `Core/Src/main.c` 中 CubeMX 生成的 `MX_*_Init()` |
| LAN9252 初始化 | `lan9252_hw_init()`（`App/ecat/esc_hw_lan9252.c`）：RST# 复位 → BYTE_TEST → HW_CFG.READY → 屏蔽全部 AL 事件 → IRQ 推挽低有效 |
| SOES 初始化 | `ecat_app_init()`（`App/ecat/ecat_app.c`）：先带超时等 EEPROM 加载完成，再 `ecat_slv_init()` |
| EtherCAT 状态机 → OP | 主循环每 1 ms 调用 `ecat_slv_poll()`（AL 控制、SM 变化、邮箱/SDO） |
| SM2 数据事件 → SPI 读 RxPDO | EXTI0（PC0）→ `ecat_app_pdi_isr()` → `DIG_process(OUTPUTS)` |
| 解析目标位置/速度 → 控制命令缓冲 | `cb_set_outputs()` → `motor_cmd_latch()` |
| SYNC0 同步中断 | EXTI3（PC3）→ `ecat_app_sync0_isr()` |
| 检查命令合法性 | `app_hook()` → `motor_cmd_dispatch()`：OP 状态、NaN/Inf、按 0x8000 限幅 |
| CAN 发送控制命令 | `motor_proto_encode_cmd()` + `motor_can_send()` |
| CAN 接收反馈 → 更新反馈缓冲 | CAN1_RX0 中断 → `on_can_frame()`（`App/motor/motor_cmd.c`） |
| TxPDO 打包 → SPI 写 LAN9252 | `cb_get_inputs()` → SOES `TXPDO_update()` 写 SM3 |

两种同步方式（由主站决定，`ESC_checkDC()` 自动识别）：

- **SM 同步（不用 DC）**：整条链在 SM2 中断里一次做完：读 RxPDO → 检查并发 CAN → 写 TxPDO。
- **DC 同步（SYNC0）**：SM2 中断只读 RxPDO 存入命令缓冲；SYNC0 中断做检查、发 CAN、写 TxPDO。
  SM2/SYNC0 计数相差超过 0x10F1:02（默认 4）时报同步错误，从站进入 SAFEOP+ERR。

第 N 个周期写回的 TxPDO 是当时最新收到的反馈（通常是对第 N-1 个周期命令的响应），即一个周期的固有延迟。

## 2. 需要先决定：FDCAN 在这块板上用不了

流程图里写的是 FDCAN，但：

- STM32F407 只有 bxCAN（经典 CAN 2.0B，每帧最多 8 字节，单一波特率）；
- 板上收发器 TJA1050 也只支持经典 CAN；
- `G474_MotorFirmware` 的 FDCAN 配置为 FD + BRS（仲裁段 1 Mbit/s，数据段 5 Mbit/s，最长 64 字节）。
  如果电机控制板沿用这种帧，F407 既收不到也发不出。

可选方案：

1. **电机板在这条链路上改发经典 CAN 帧**（`FDFormat = FDCAN_CLASSIC_CAN`，BRS 关，DLC ≤ 8）。
   G4 的 FDCAN 可以和 FD 帧混用。本框架按这个方案实现，硬件不用改。
2. 换带 FDCAN 的主控（STM32G4/H7）并换 CAN FD 收发器（如 TCAN1042、MCP2562FD）。
3. 外挂 SPI CAN FD 控制器（MCP2518FD）和 CAN FD 收发器。

经典 CAN 1 Mbit/s 的带宽估算：一帧 8 字节约 110–135 µs。每周期 2 帧命令 + 2 帧反馈约 0.5 ms，
1 kHz 周期下单电机约占 50 % 总线负载，两个电机放不下（要么降频、要么压缩帧、要么用 CAN FD）。

## 3. 过程数据（PDO）

单位沿用电机固件（减速箱输出端）：位置 rad，速度 rad/s，力矩 mNm。

**RxPDO 0x1600 → SM2（主站 → 从站，14 字节）**

| 对象 | 名称 | 类型 | 说明 |
|---|---|---|---|
| 0x7000:01 | ControlWord | UINT16 | bit0 使能，bit1 故障复位（上升沿），其余保留，原样转发给电机板 |
| 0x7000:02 | TargetPosition | REAL32 | rad |
| 0x7000:03 | TargetVelocity | REAL32 | rad/s |
| 0x7000:04 | TargetTorque | REAL32 | mNm，前馈，不用可填 0 |

**TxPDO 0x1A00 → SM3（从站 → 主站，20 字节）**

| 对象 | 名称 | 类型 | 说明 |
|---|---|---|---|
| 0x6000:01 | StatusWord | UINT16 | 见下表 |
| 0x6000:02 | MotorState | UINT8 | 电机状态机码（信息字 bit31..24） |
| 0x6000:03 | FeedbackCounter | UINT8 | 每收到一组完整反馈 +1，用来判断反馈是否刷新 |
| 0x6000:04 | MotorError | UINT32 | 电机错误位（信息字 bit23..0） |
| 0x6000:05 | ActualPosition | REAL32 | rad |
| 0x6000:06 | ActualVelocity | REAL32 | rad/s |
| 0x6000:07 | ActualTorque | REAL32 | mNm |

**StatusWord（本桥接板生成）**

| bit | 含义 |
|---|---|
| 0 | 从站在 OP，命令正在转发 |
| 1 | 最近一次命令通过合法性检查 |
| 2 | 正在向电机板发送使能 |
| 3 | 设定值被 0x8000 的限幅截断 |
| 4 | 命令含 NaN/Inf 被拒绝，改发上一次合法命令（没有则发失能） |
| 5 | 反馈新鲜（距上次完整反馈 ≤ 0x8000:05 ms） |
| 6 | 电机板报告了错误位 |
| 7 | CAN 错误被动 / 离线，或发送被丢弃 |

**其他对象**

- 0x8000 Settings（SDO 可写，写入时做合理性检查）：PositionMin/Max（Min ≥ Max 表示不限位置）、
  VelocityMax、TorqueMax（总是生效，0 表示不允许运动）、FeedbackTimeout（ms）、CanNodeId（1–127，仅 PREOP 可写）。
  默认值在 `App/app_config.h`，**目前是占位值**。
- 0x2000 Diagnostics（只读）：CAN 收发计数、CAN 错误、LAN9252 SPI 超时次数、被拒命令数、反馈超时次数。
- 0x10F1 Error Settings、0x1C32/0x1C33 SyncManager 参数（ETG.1020）、0x1018 Identity（序列号由 MCU UID 生成）。

## 4. CAN 协议（占位，待与电机板确定）

经典 CAN，11 位 ID，小端，IEEE-754 float，node 默认 1（0x8000:06）。只有 `App/motor/motor_protocol.c` 知道帧格式，改协议只动这一个文件。

| ID | 方向 | 内容 |
|---|---|---|
| 0x200 + node | 本板 → 电机板 | [0..3] 目标位置，[4..7] 目标速度 |
| 0x300 + node | 本板 → 电机板 | [0..3] 力矩，[4..5] 控制字，[6] 序号，[7] 0；作为"生效"帧，在 0x200 之后发送 |
| 0x180 + node | 电机板 → 本板 | [0..3] 实际位置，[4..7] 实际速度 |
| 0x280 + node | 电机板 → 本板 | [0..3] 信息字（bit31..24 状态，bit23..0 错误，与 G474 固件一致），[4..7] 力矩 |

邮箱满时（电机板不在线或总线过载）会丢掉旧的待发帧，保证最新命令优先。离开 OP、看门狗或同步错误时立即发送一帧失能。

## 5. 引脚（原理图 V3.1）

原理图：[Documents/EtherCAT开发板原理图V3.1.pdf](Documents/EtherCAT开发板原理图V3.1.pdf)

| 信号 | LAN9252 | STM32 | 配置 |
|---|---|---|---|
| SPI SCK / MISO / MOSI | 19 / 13 / 17 | PA5 / PA6 / PA7 | SPI1，模式 0，10.5 MHz |
| SPI CS | 50 | PA8 | 软件片选，空闲高 |
| IRQ | 44 | PC0 | EXTI0 下降沿，上拉（LAN9252 配成推挽低有效） |
| SYNC0 | 34 | PC3 | EXTI3 上升沿，下拉 |
| SYNC1 | 18 | PC1 | 输入下拉（暂未使用） |
| RST# | 11 | PF8 | 开漏，板上 10k 上拉 + 100 nF |
| CAN RX / TX | — | PB8 / PB9 | CAN1，1 Mbit/s，采样点 85.7 % |
| LED_1..LED_5 | — | PB12..PB15, PB11 | 低电平点亮 |

注意：PE12 / PD15 / PD14 / PE8 在板上与 SPI 信号并联（FSMC 复用），必须保持输入（复位状态），不要在 CubeMX 里分配。

## 6. 中断优先级与并发

| 优先级 | 中断 | 内容 |
|---|---|---|
| 1 | CAN1_RX0 | 收反馈帧，写反馈缓冲 |
| 2 | EXTI0 / EXTI3 | LAN9252 IRQ / SYNC0，跑 SOES 过程数据 |
| 3 | CAN1_SCE | CAN 错误状态变化 |
| 5 | OTG_FS | USB（原为 0，已调低） |
| 15 | SysTick | HAL 时基 |

- SPI 被主循环和 EXTI 中断共用：每次 `ESC_read()` / `ESC_write()` 都用 BASEPRI 屏蔽优先级 ≥ 2 的中断，
  保证 SPI 事务原子；CAN 接收（优先级 1）不受影响。
- 反馈缓冲由 CAN 中断写，读取时短暂屏蔽优先级 1。
- LAN9252 的 IRQ 是电平信号，EXTI 只认边沿：中断里循环处理直到 IRQ 释放；主循环发现 IRQ 长时间为低会软件触发 EXTI0 补救。
- 中断里的超时用 DWT 周期计数器，不依赖 SysTick。

SPI 10.5 MHz 下一个 SM 同步周期约有 150–200 µs 的 SPI 通信，所以最小 DC 周期设为 500 µs（`APP_DC_MIN_CYCLE_NS`），建议 1 ms。
LAN9252 的 READ 指令支持到 30 MHz，确认信号质量后可把 SPI 分频改为 4（21 MHz）。

## 7. 上板调试步骤

1. 烧录后看 LED：

   | LED | 含义 |
   |---|---|
   | LED_2（ERR）常亮 | LAN9252 SPI 不通（BYTE_TEST / READY 超时），每秒重试 |
   | LED_2 快闪（10 Hz） | LAN9252 正常但 EEPROM 未加载（空片或内容无效） |
   | LED_2 慢闪（2.5 Hz） | AL 状态带错误标志（看门狗、同步错误、配置被拒） |
   | LED_1（RUN） | 灭 INIT，闪烁 PREOP，单闪 SAFEOP，常亮 OP |
   | LED_3 | 常亮反馈正常，快闪 CAN 错误 |
   | LED_4 | 正在向电机板发使能 |
   | LED_5 | 心跳 1 Hz |

2. **写 EEPROM**：用 TwinCAT（或其他支持写 SII 的主站工具）把 `App/ecat/esi/STM32F407_LAN9252_MotorBridge.xml`
   写进 24FC512，然后让主站重载 EEPROM 或重新上电。如果 EEPROM 里是 SOES 例程的 ConfigData（`8002000000000000`），
   SYNC0 引脚处于 LATCH 输入模式，DC 模式下收不到 SYNC0，必须重写。
3. 主站扫描 → PREOP → SAFEOP → OP，先用 SM-Synchron，再试 DC（SYNC0）。
4. 用 SDO 读 0x2000 看计数：SPI 超时应为 0；没有电机板时 CAN 发送会因无应答堆积，表现为丢帧计数增长和 LED_3 快闪。

## 8. 待确认 / TODO

- [ ] CAN FD 方案（第 2 节）。
- [ ] 电机板 CAN 协议：ID、字节布局、单位、控制字语义 → `App/motor/motor_protocol.c`。
- [ ] 限幅和超时的默认值 → `App/app_config.h`。
- [ ] Vendor ID：0x1337 是 SOES 例程的占位值，量产前需要向 ETG 申请自己的 ID（`app_config.h` 和 ESI 两处）。
- [ ] 轴数：G474 固件里每个下位机带 2 个电机，目前框架是 1 个轴。
- [ ] 反馈超时目前只置状态位，是否需要让从站进入 SAFEOP+ERR 由需求决定。

## 9. 目录

```
App/
  app_config.h          所有可调参数（优先级、超时、限幅、身份）
  app_main.c/.h         启动顺序、1 ms 调度、LED
  bsp/                  DWT 时基、BASEPRI 临界区、LED、RST#
  ecat/
    esc_hw_lan9252.c    SOES 硬件层：SPI、CSR 间接访问、PRAM FIFO、中断屏蔽
    ecat_app.c/.h       SOES 配置、回调、SM2/SYNC0 中断、DC 检查、主循环服务
    objectlist.c        对象字典    utypes.h  对象存储    ecat_options.h  SOES 选项
    esi/                ESI 文件（写 EEPROM 用）
  motor/
    motor_cmd.c/.h      命令/反馈缓冲、合法性检查、状态字、反馈超时
    motor_can.c/.h      bxCAN 收发（只管传输）
    motor_protocol.c/.h 帧格式（占位）
Core/, Drivers/, USB_DEVICE/, cmake/   CubeMX 生成；Core/Src/main.c 只在 USER CODE 段调用 App_Init() / App_Run()
Middlewares/SOES-3.2.1/                SOES 源码（未修改）
Documents/                             板子原理图 V3.1（PDF）
```

CubeMX 配置以 `Ethercat_SPI.ioc` 为准，重新生成代码不会覆盖 `App/` 和 USER CODE 段。

## 10. 构建

CMake + Ninja（`CMakePresets.json`），VS Code STM32Cube 扩展可直接构建。也可以手动：

```
cmake --preset Debug
cmake --build --preset Debug
```

## 许可

SOES 为 GPLv2 + 链接例外（见 `Middlewares/SOES-3.2.1/LICENSE`）。`App/ecat/esc_hw_lan9252.c` 和 `esc_hw.h` 由 SOES 的 LAN9252 移植层改写而来，沿用同一许可。
