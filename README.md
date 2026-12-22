# STM32F407 + LAN9252 EtherCAT 从站（SOES）

EtherCAT 开发板 V3.1（STM32F407ZET6 + LAN9252，SPI 连接），SOES 3.2.1，DC 同步，控制一个电机：

```
EtherCAT 主站 ──EtherCAT── LAN9252 ──SPI1 / IRQ / SYNC0── STM32F407 ──电机驱动接口── 电机
```

> 电机驱动现在是**占位实现**（`App/motor/motor_service.c`）：收到的指令直接当反馈返回，只用来联调 EtherCAT。接真实电机见第 2 节末尾。

## 1. 工作流程与代码对应

三个执行者各管一件事，代码都在 `App/ecat/ecat_app.c`：

| 执行者 | 触发 | 内容 | 函数 |
|---|---|---|---|
| Freq1kHzTask | 每 1 ms | 维护协议栈：AL 状态机、SDO、看门狗和同步监视、LAN9252 掉线恢复 | `EcatApp_Frequency1kHzCallBack()` |
| SM2 事件 | IRQ 引脚 → EXTI0 | 读 RxPDO，把指令锁存下来，不执行 | `EcatApp_Sm2CallBack()` → `cb_set_outputs()` |
| SYNC0 事件 | SYNC0 引脚 → EXTI3 | 执行锁存的指令，同时采样电机反馈 | `EcatApp_Sync0CallBack()` → `EcatApp_MotorExecute()` |

一个周期：

```
主站帧到达                 SYNC0                     下一帧到达
   │                        │                            │
   ├─ SM2 事件：锁存指令     ├─ 执行指令，采样反馈          ├─ 带走 TxPDO
   │                        ├─ EXTI0：写 TxPDO            │
   │◄────── ≥ 200 µs ──────►│◄──────── ≥ 150 µs ────────►│
```

- SYNC0 事件不访问 SPI。它采样完反馈后软件触发 EXTI0，由 EXTI0 写 TxPDO。
- **SYNC0 的相位在主站上设置**，要满足图里的两个间隔。左边不够，指令要晚一个周期执行；右边不够，主站读到的是上一周期的反馈。
- 某个 SYNC0 到来时没有新指令，算丢一帧：电机保持上一帧的设定值，0x1C32:0B 加 1。默认连续丢 2 帧就退到 SAFEOP 并报错；门限是 0x10F1:02，每丢一帧计数 +3，每收一帧 -1，超过门限报错。
- 离开 OP 时电机失能。重新进 OP 后按主站当时的 TargetState 执行，**主站如果还给着运行状态，电机会立即重新使能**。

启动过程：

| 步骤 | 代码位置 |
|---|---|
| 初始化 SPI / GPIO | `Core/Src/main.c` 中 CubeMX 生成的 `MX_*_Init()` |
| 创建任务 | `main.c` 的 USER CODE RTOS_THREADS 段调用 `RtosApp_Init()`（`App/rtos/rtos_app_service.c`） |
| 复位、检查 LAN9252 | `EcatApp_Init()` → `EscHw_Init()`（`App/ecat/esc_hw_lan9252.c`）：RST# 复位 → BYTE_TEST → READY → 打开 IRQ 引脚 |
| 启动 SOES | 1 kHz 任务等 EEPROM 加载完成后调用 `ecat_slv_init()` |
| 进 SAFEOP | `EcatApp_CheckDcHook()` 检查 DC 配置；`EcatApp_PostStateChangeHook()` 先写好一帧 TxPDO 再报 SAFEOP |

## 2. 过程数据（PDO）

物理量都是减速箱出端，小端。

**RxPDO 0x1600 → SM2（主站 → 从站，24 字节）**

| 字节 | 对象 | 名称 | 类型 | 说明 |
|---|---|---|---|---|
| 0..1 | 0x7000:01 | TargetState | UINT16 | 见下表 |
| 2..3 | 0x7000:02 | ControlWord | UINT16 | bit0 上升沿清除电机错误 |
| 4..7 | 0x7000:03 | TargetPosition | REAL32 | rad |
| 8..11 | 0x7000:04 | TargetVelocity | REAL32 | rad/s |
| 12..15 | 0x7000:05 | TargetTorque | REAL32 | mNm，MIT 时是扭矩前馈 |
| 16..19 | 0x7000:06 | MitSpring | REAL32 | mNm/rad |
| 20..23 | 0x7000:07 | MitDamper | REAL32 | mNm·s/rad |

| TargetState | 含义 | 使用的设定值 |
|---|---|---|
| 83 | 扭矩环 | TargetTorque |
| 84 | MIT | 全部 5 个 |
| 85 | 速度环 | TargetVelocity |
| 86 | 位置环 | TargetPosition |
| 其余值（包括 0） | 失能 | — |

**TxPDO 0x1A00 → SM3（从站 → 主站，20 字节）**，同一个 SYNC0 时刻采样：

| 字节 | 对象 | 名称 | 类型 | 说明 |
|---|---|---|---|---|
| 0..1 | 0x6000:01 | MotorState | UINT16 | 83~86 同上，100 失能，164 / 165 错误 |
| 2..3 | 0x6000:02 | Sync0Counter | UINT16 | 每个 SYNC0 +1，用来判断反馈是否在刷新 |
| 4..7 | 0x6000:03 | MotorError | UINT32 | bit0~3 内环，bit4~7 外环 |
| 8..11 | 0x6000:04 | ActualPosition | REAL32 | rad |
| 12..15 | 0x6000:05 | ActualVelocity | REAL32 | rad/s |
| 16..19 | 0x6000:06 | ActualTorque | REAL32 | mNm |

- 清错后电机停在失能，主站改变一次 TargetState（比如先给 0 再给 84）才会重新使能。
- 设定值里有 NaN 或 Inf 时整帧丢弃，按丢帧处理，0x2000:02 加 1。

**其他对象**

- 0x2000 Diagnostics（只读）：:01 LAN9252 访问超时或无应答的次数，:02 含非法浮点数的指令帧数。
- 0x10F1:02 同步错误门限，默认 4，可写。
- 0x1C32 / 0x1C33 SyncManager 参数（ETG.1020）：SyncMode 固定为 2（DC SYNC0）；:06 就是上图的 200 µs 和 150 µs。
- 0x1018 Identity，序列号由 MCU UID 生成。

**修改 PDO** 时以下几处要一起改：

- `App/ecat/utypes.h`：存储结构体；
- `App/ecat/objectlist.c`：0x7000 / 0x6000 对象、0x1600 / 0x1A00 映射、文件开头的布局表；
- `App/ecat/ecat_app.c`：`EcatApp_MotorExecute()`、`EcatApp_Sync0CallBack()`，新增浮点设定值要在 `cb_set_outputs()` 里检查；
- `App/ecat/esi/STM32F407_LAN9252.xml`：RxPdo / TxPdo，版本号 +1（`app_config.h` 的 `APP_ECAT_REVISION` 同步改），改完重写 EEPROM；
- RxPDO 超过 42 字节时，还要在 `ecat_options.h` 和 ESI 里把 SM3 的起始地址往后挪。

**接真实电机**（接口与 G491_SingleMotor 的 `Motor_Driver` 同名，调用处不用改）：

1. 加入原驱动的源文件，删掉 `App/motor/motor_service.c/.h`；
2. `App/ecat/ecat_app.h` 里的 `motor_service.h` 换成 `motor_common.h`、`motor_set_service.h`、`motor_get_service.h`、`motor_error_handle.h`；
3. 电流环中断的抢占优先级设为 0~3，否则会被 SYNC0 事件推迟；
4. 确认这些接口可以在中断里调用，它们都在 SYNC0 事件（优先级 4）里执行；
5. `bsp.c` 的 `__assert_func()` 和 `main.c` 的 `Error_Handler()` 会关总中断并停住，PWM 会停在最后的占空比上，要在里面先关 PWM。

## 3. 引脚（原理图 V3.1）

原理图：[Documents/EtherCAT开发板原理图V3.1.pdf](Documents/EtherCAT开发板原理图V3.1.pdf)

| 信号 | LAN9252 | STM32 | 配置 |
|---|---|---|---|
| SPI SCK / MISO / MOSI | 19 / 13 / 17 | PA5 / PA6 / PA7 | SPI1，模式 0，10.5 MHz |
| SPI CS | 50 | PA8 | 软件片选，空闲高 |
| IRQ | 44 | PC0 | EXTI0 下降沿，上拉。只输出 SM2 事件 |
| SYNC0 | 34 | PC3 | EXTI3 上升沿，下拉。脉宽 10 µs |
| SYNC1 | 18 | PC1 | 输入下拉（未使用） |
| RST# | 11 | PF8 | 开漏，板上 10k 上拉 + 100 nF |
| LED_1..LED_5 | — | PB12..PB15, PB11 | 低电平点亮 |

注意：PE12 / PD15 / PD14 / PE8 在板上与 SPI 信号并联（FSMC 复用），必须保持输入（复位状态），不要在 CubeMX 里分配。

## 4. 任务、中断与并发

| 任务 | 优先级 | 内容 |
|---|---|---|
| Freq1kHzTask | osPriorityRealtime，栈 2 KB | 协议栈维护和 LED |
| defaultTask | osPriorityNormal | CubeMX 生成，USB 设备初始化 |

| NVIC 优先级 | 中断 | 内容 |
|---|---|---|
| 4 | EXTI3（SYNC0） | 执行指令、采样反馈 |
| 5 | EXTI0（IRQ） | 收指令、写 TxPDO，唯一访问 SPI 的中断 |
| 5 | OTG_FS | USB |
| 15 | SysTick / PendSV | FreeRTOS 节拍，HAL 时基共用 SysTick |

- SYNC0 的优先级高于 `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`（5），RTOS 临界区不会推迟它；代价是里面**不能调用 RTOS 接口，也不能访问 SPI**。
- 任务和 EXTI0 共用 SPI1。每次 ESC 寄存器访问、每块 PRAM 访问（最多 32 字节）各自放在一个临界区里，互不插入。
- 指令和反馈在两个中断之间传递，复制时短暂关总中断，避免读到半新半旧的数据。
- LAN9252 掉线、SPI 断线或被复位后，约 3 ms 内发现并让电机失能，之后每秒重新初始化一次，恢复后由主站重新带到 OP。

以下时间由指令级模拟器估算（Release，SPI 10.5 MHz），上板后要实测：

| 项目 | 典型 | 最长 |
|---|---|---|
| 帧到达 → 指令锁存完 | 75 µs | 140 µs |
| SYNC0 → 设定值交给电机接口 | 1 µs | 2 µs |
| SYNC0 → TxPDO 写完 | 40 µs | 100 µs |
| 单个临界区 | — | 60 µs |

LAN9252 的 READ 指令支持到 30 MHz，确认信号质量后可把 SPI 分频改为 4（21 MHz），以上时间会明显缩短。

## 5. 上板调试步骤

1. 烧录后看 LED：

   | LED | 含义 |
   |---|---|
   | LED_2（ERR）常亮 | LAN9252 SPI 不通，每秒重试 |
   | LED_2 快闪（10 Hz） | LAN9252 正常但 EEPROM 未加载（空片或内容无效） |
   | LED_2 慢闪（2.5 Hz） | AL 状态带错误标志，查第 5 步的表 |
   | LED_1（RUN） | 灭 INIT，闪烁 PREOP，单闪 SAFEOP，常亮 OP |
   | LED_3 / LED_4 | 未使用，常灭 |
   | LED_5 | 心跳 1 Hz（Freq1kHzTask 在运行） |

2. **重写 EEPROM**：PDO 和同步方式都变了，ESI 版本号已改为 2。用 TwinCAT（或其他能写 SII 的工具）把
   `App/ecat/esi/STM32F407_LAN9252.xml` 写进 24FC512，然后重新上电；TwinCAT 要先重新加载 ESI 再扫描。
3. **主站必须启用 DC**：AssignActivate 0x0300，SYNC0 周期 0.5~10 ms，每个 SYNC0 周期发一帧过程数据，相位按第 1 节的要求设置。
   IgH 主站对应 `ecrt_slave_config_dc(sc, 0x0300, 周期, SYNC0偏移, 0, 0)`。
4. 进 OP 后用示波器看 PC3（SYNC0）和 PC0（IRQ），每个周期各一次，IRQ 在前。
   TargetState 写 86、TargetPosition 写 1.0，应读回 MotorState = 86、ActualPosition = 1.0，Sync0Counter 每周期 +1。
   用 SDO 读 0x2000:01、0x2000:02、0x1C32:0B，都应为 0。
5. 状态切换被拒绝或从 OP 掉下来时，按 AL 状态码查：

   | AL 状态码 | 原因 | 先查什么 |
   |---|---|---|
   | 0x001D / 0x001E | SM2 / SM3 配置与固件不符 | 主站或 EEPROM 还在用旧 ESI |
   | 0x0028 | 主站没有启用 DC | 第 3 步 |
   | 0x0030 | 开了 SYNC 但没有开 SYNC0 | AssignActivate |
   | 0x0036 | SYNC0 周期不在 0.5~10 ms | 主站周期 |
   | 0x001A | SYNC0 到来时连续没有新指令 | 主站丢帧；SYNC0 离帧太近 |
   | 0x001B | 主站停发过程数据，SM2 看门狗超时 | 主站是否停止；默认门限下会先报 0x001A |
   | 0x002D | OP 下没有 SYNC0：中途断掉 30 ms，或进 OP 后 200 ms 一直没有 | PC3 有没有脉冲；EEPROM 里 0x0151 是否为 0x66 |

## 6. 待确认 / TODO

- [ ] 上板验证。这一版只编译过，并在指令级模拟器里对接按手册写的 LAN9252 模型跑过。
- [ ] 接真实电机驱动，替换占位实现（第 2 节）。
- [ ] 实测第 4 节的时间，修正 `app_config.h` 的 `APP_DC_OUT_COPY_NS` / `APP_DC_IN_COPY_NS`。
- [ ] Vendor ID：0x1337 是 SOES 例程的占位值，量产前需要向 ETG 申请自己的 ID（`app_config.h` 和 ESI 两处）。

## 7. 目录

```
App/
  app_config.h          可调参数（启动时序、DC 周期和同步监视门限、身份）
  app_main.c/.h         LED，由 Freq1kHzTask 每 1 ms 调用
  rtos/
    rtos_app_service.c  FreeRTOS 任务：Freq1kHzTask
  bsp/                  LAN9252 的 SPI 读写、EXTI 分发、断言停机
  ecat/
    ecat_app.c/.h       EtherCAT 应用层：1 kHz 维护、SM2 事件、SYNC0 事件
    esc_hw_lan9252.c    SOES 硬件层：CSR 间接访问、PRAM FIFO、复位和中断开关
    objectlist.c        对象字典    utypes.h  对象存储    ecat_options.h  SOES 选项
    esi/                ESI 文件（写 EEPROM 用）
  motor/                电机驱动接口，占位实现
  utils/                错误码，与 G491_SingleMotor 相同
Core/, Drivers/, USB_DEVICE/, cmake/   CubeMX 生成；Core/Src/main.c 只在 USER CODE 段调用 RtosApp_Init()
Middlewares/SOES-3.2.1/                SOES 源码（未修改）
Documents/                             板子原理图 V3.1（PDF）
```

CubeMX 配置以 `Ethercat_SPI.ioc` 为准，重新生成代码不会覆盖 `App/` 和 USER CODE 段。
重新生成后要核对 `main.c` 里 EXTI0 = 5、EXTI3 = 4，这两个优先级不能改。

## 8. 构建

CMake + Ninja（`CMakePresets.json`），VS Code STM32Cube 扩展可直接构建。也可以手动：

```
cmake --preset Debug
cmake --build --preset Debug
```

## 许可

SOES 为 GPLv2 + 链接例外（见 `Middlewares/SOES-3.2.1/LICENSE`）。`App/ecat/esc_hw_lan9252.c` 和 `esc_hw.h` 由 SOES 的 LAN9252 移植层改写而来，沿用同一许可。
