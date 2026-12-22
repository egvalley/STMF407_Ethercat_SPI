# STM32F407 + LAN9252 EtherCAT 从站（SOES）

EtherCAT 开发板 V3.1（STM32F407ZET6 + LAN9252，SPI 连接），SOES 3.2.1，自由运行（轮询）方式：

```
EtherCAT 主站 ──EtherCAT── LAN9252 ──SPI1── STM32F407
```

> 电机驱动还没有接：`cb_get_inputs()` 把收到的指令直接当反馈返回，只用来联调 EtherCAT。

## 1. 工作流程与代码对应

`App/ecat` 的结构仿照 SOES：`applications/` 对应 `applications/raspberry_lan9252demo`，`hal/` 对应 `soes/hal/*-lan9252`。

| raspberry_lan9252demo | 本工程 `App/ecat/applications/` |
|---|---|
| `main.c` | `ecat_app.c/.h`：`main_run()` 的初始化 → `EcatApp_Init()`，`while(1)` 循环体 → `EcatApp_Frequency1kHzCallBack()` |
| `slave_objectlist.c` | `objectlist.c` |
| `utypes.h`、`ecat_options.h` | 同名 |
| `slave.xml` | `esi/STM32F407_LAN9252.xml` |

全部工作在 Freq1kHzTask（`App/rtos/rtos_app_service.c`）里完成：

1. `EcatApp_Init()`：关掉 EXTI0 / EXTI3 → `EscHw_Init()` 复位并检查 LAN9252，无应答时每秒重试 → 等 EEPROM 加载 → `ecat_slv_init()`。
2. 之后每 1 ms 调用一次 `ecat_slv()`：状态机、邮箱（SDO）、看门狗，有新 RxPDO 时解包并调用 `cb_set_outputs()`，再调用 `cb_get_inputs()` 并写 TxPDO。

- 与例程不同：例程全速循环，这里每 1 ms 一次，所以过程数据的刷新周期是 1 ms，与主站周期不同步。
- OP 态下连续约 150 ms 没有新的 RxPDO，退到 SAFEOP 并报 0x001B（`esc_cfg.watchdog_cnt`）。
- 不支持 DC：主站激活 DC 时拒绝进 SAFEOP，报 0x0030。

## 2. 过程数据（PDO）

物理量都是减速箱出端，小端。

**RxPDO 0x1600 → SM2（主站 → 从站，24 字节）**

| 字节 | 对象 | 名称 | 类型 | 说明 |
|---|---|---|---|---|
| 0..1 | 0x7000:01 | TargetState | UINT16 | 见下表 |
| 2..3 | 0x7000:02 | ControlWord | UINT16 | bit0 上升沿清除电机错误，接电机后才有作用 |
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

**TxPDO 0x1A00 → SM3（从站 → 主站，20 字节）**：

| 字节 | 对象 | 名称 | 类型 | 说明 |
|---|---|---|---|---|
| 0..1 | 0x6000:01 | MotorState | UINT16 | 83~86 同上，100 失能 |
| 2..3 | 0x6000:02 | Sync0Counter | UINT16 | 每次写 TxPDO 前 +1，用来判断反馈是否在刷新（名字沿用原来的 DC 方式） |
| 4..7 | 0x6000:03 | MotorError | UINT32 | bit0~3 内环，bit4~7 外环，现在固定为 0 |
| 8..11 | 0x6000:04 | ActualPosition | REAL32 | rad |
| 12..15 | 0x6000:05 | ActualVelocity | REAL32 | rad/s |
| 16..19 | 0x6000:06 | ActualTorque | REAL32 | mNm |

**其他对象**

- 0x1C32 / 0x1C33 SyncManager 参数（ETG.1020）：SyncMode 固定为 0（自由运行）。
- 0x10F1、0x2000 Diagnostics：对象保留，现在没有代码使用或刷新。
- 0x1018 Identity，序列号由 MCU UID 生成。

**修改 PDO** 时以下几处要一起改（都在 `App/ecat/applications/`）：

- `utypes.h`：存储结构体；
- `objectlist.c`：0x7000 / 0x6000 对象、0x1600 / 0x1A00 映射、文件开头的布局表；
- `ecat_app.c`：`cb_set_outputs()`、`cb_get_inputs()`；
- `esi/STM32F407_LAN9252.xml`：RxPdo / TxPdo，版本号 +1（`App/app_config.h` 的 `APP_ECAT_REVISION` 同步改），改完重写 EEPROM；
- RxPDO 超过 42 字节时，还要在 `ecat_options.h` 和 ESI 里把 SM3 的起始地址往后挪。

**接真实电机**：

1. 在 `cb_set_outputs()` 里把 `Obj.MotorCmd` 交给驱动，先检查浮点数是否为 NaN / Inf；
2. 在 `cb_get_inputs()` 里换成驱动的真实反馈；
3. **必须填 `esc_cfg.safeoutput_override`**，在里面让电机失能，否则掉出 OP 后电机会保持最后的设定值；
4. `main.c` 的 `Error_Handler()` 会关总中断并停住，要在里面先关 PWM；SOES 的 `assert` 失败时走 newlib 默认处理（`abort`），同样不会关 PWM，接电机前要处理。

## 3. 引脚（原理图 V3.1）

原理图：[Documents/EtherCAT开发板原理图V3.1.pdf](Documents/EtherCAT开发板原理图V3.1.pdf)

| 信号 | LAN9252 | STM32 | 配置 |
|---|---|---|---|
| SPI SCK / MISO / MOSI | 19 / 13 / 17 | PA5 / PA6 / PA7 | SPI1，模式 0，10.5 MHz |
| SPI CS | 50 | PA8 | 软件片选，空闲高 |
| IRQ | 44 | PC0 | EXTI0 下降沿，上拉（轮询方式未使用，启动时关中断） |
| SYNC0 | 34 | PC3 | EXTI3 上升沿，下拉（轮询方式未使用，启动时关中断） |
| SYNC1 | 18 | PC1 | 输入下拉（未使用） |
| RST# | 11 | PF8 | 开漏，板上 10k 上拉 + 100 nF |
| LED_1..LED_5 | — | PB12..PB15, PB11 | 低电平点亮，`App_Frequency1kHzCallBack()` 现在是空的，全部不亮 |

注意：PE12 / PD15 / PD14 / PE8 在板上与 SPI 信号并联（FSMC 复用），必须保持输入（复位状态），不要在 CubeMX 里分配。

## 4. 任务与中断

| 任务 | 优先级 | 内容 |
|---|---|---|
| Freq1kHzTask | osPriorityRealtime，栈 2 KB | EtherCAT 全部处理，唯一访问 SPI1 |
| defaultTask | osPriorityNormal | CubeMX 生成，USB 设备初始化 |

- EXTI0、EXTI3 由 CubeMX 打开，`EcatApp_Init()` 里关掉。`bsp.c` 和 `hal/esc_hw.c` 里与它们有关的函数保留，以后改回中断方式时用。
- `hal/esc_hw.c` 等 LAN9252 的 BUSY 位没有超时，运行中 SPI 断线可能卡死在临界区里。

## 5. 上板调试步骤

1. **重写 EEPROM**：ESI 去掉了 DC，版本号已改为 3。用 TwinCAT（或其他能写 SII 的工具）把
   `App/ecat/applications/esi/STM32F407_LAN9252.xml` 写进 24FC512，然后重新上电；TwinCAT 要先重新加载 ESI 再扫描。
2. 主站**不要启用 DC**，用 Free Run 或 SM 同步，进 OP。
3. TargetState 写 86、TargetPosition 写 1.0，应读回 MotorState = 86、ActualPosition = 1.0，Sync0Counter 一直在增加。
4. 状态切换被拒绝或从 OP 掉下来时，按 AL 状态码查：

   | AL 状态码 | 原因 | 先查什么 |
   |---|---|---|
   | 0x001D / 0x001E | SM2 / SM3 配置与固件不符 | 主站或 EEPROM 还在用旧 ESI |
   | 0x0030 | 主站启用了 DC | 第 2 步 |
   | 0x001B | 约 150 ms 没有收到新的过程数据 | 主站是否停止 |

## 6. 待确认 / TODO

- [ ] 上板验证。这一版只编译过，没有在板子上跑过。
- [ ] 实测 `ecat_slv()` 一次的时间，确认小于 1 ms。
- [ ] 接真实电机驱动（第 2 节）。
- [ ] Vendor ID：0x1337 是 SOES 例程的占位值，量产前需要向 ETG 申请自己的 ID（`app_config.h` 和 ESI 两处）。

## 7. 目录

```
App/
  app_config.h          可调参数（启动时序、身份）
  app_main.c/.h         LED（现在是空函数），由 Freq1kHzTask 每 1 ms 调用
  rtos/
    rtos_app_service.c  FreeRTOS 任务：Freq1kHzTask
  bsp/                  EXTI 分发
  ecat/
    hal/                esc_hw.c/.h：SOES 硬件层，LAN9252 的 SPI 访问、复位
    applications/       应用层，仿照 raspberry_lan9252demo
      ecat_app.c/.h     协议栈配置、启动、轮询、PDO 回调
      objectlist.c      对象字典
      utypes.h          对象存储
      ecat_options.h    SOES 选项
      esi/              ESI 文件（写 EEPROM 用）
  utils/                错误码，与 G491_SingleMotor 相同
Core/, Drivers/, USB_DEVICE/, cmake/   CubeMX 生成；Core/Src/main.c 只在 USER CODE 段调用 RtosApp_Init()
Middlewares/SOES-3.2.1/                SOES 源码（未修改）
Documents/                             板子原理图 V3.1（PDF）
```

CubeMX 配置以 `Ethercat_SPI.ioc` 为准，重新生成代码不会覆盖 `App/` 和 USER CODE 段。

## 8. 构建

CMake + Ninja（`CMakePresets.json`），VS Code STM32Cube 扩展可直接构建。也可以手动：

```
cmake --preset Debug
cmake --build --preset Debug
```

## 许可

SOES 为 GPLv2 + 链接例外（见 `Middlewares/SOES-3.2.1/LICENSE`）。`App/ecat/hal/esc_hw.c` 和 `esc_hw.h` 由 SOES 的 LAN9252 移植层改写而来，沿用同一许可。
