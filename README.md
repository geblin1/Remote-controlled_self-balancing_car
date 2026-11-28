# 平衡车程序（STM32F103 + FreeRTOS）

> 基于 STM32F103C8T6 的两轮自平衡车固件：MPU6050 姿态解算 + 串级 PID（角度/速度/转向）+ FreeRTOS 多任务调度，支持按键、蓝牙串口与 NRF24L01 无线遥控。

本仓库是可编译、可烧录的完整固件工程，控制目标是一台两轮同轴自平衡小车。代码按「板级驱动 → 应用驱动 → 算法 → 任务调度」分层，便于单独调试某一环（如先调直立、再加定速、最后加转向）。

> **最快上手**：`cmake --preset Debug && cmake --build --preset Debug` → 用 ST-Link 烧录 `build/Debug/Proj01.elf` → 车体直立后按 K1 启动。

---

## 项目简介

固件运行在 STM32F103C8T6（Cortex-M3，64 KB Flash / 20 KB RAM）上，主频 72 MHz。系统用 MPU6050 的加速度计与陀螺仪数据做互补滤波，得到车体俯仰角；再以 **角度环为内环、速度环与转向环为外环** 的串级结构输出两路 PWM，驱动两个带编码器的直流减速电机，使车体保持直立并按指令前进、转向。

所有周期任务由 FreeRTOS 内核调度（内核为手动移植的 V11.1.0，非 CubeMX 中间件），控制周期与优先级在 `Core/Src/freertos_demo.c` 中集中定义。

## 主要功能

- **姿态解算**：MPU6050 六轴数据，`atan2` 求加速度俯仰角 + 陀螺仪积分，互补滤波融合，10 ms 周期。
- **串级 PID 控制**
  - 角度环（10 ms）：维持直立，输出平均 PWM；
  - 速度环（50 ms）：以轮速为反馈，输出角度环目标，实现定速行驶；
  - 转向环（50 ms）：以左右轮速差为反馈，输出差速 PWM，抑制跑偏。
- **PID 算法**：位置式 PID，带积分分离与输出限幅（`User/Algorithm`）。
- **两种遥控方式**
  - 蓝牙串口（USART2）：解析 `[joystick,LV,RH]` 文本报文，设定速度与转向目标；
  - NRF24L01 无线（软件 SPI）：接收摇杆量与按键，可回传 PWM、角度、轮速。
- **本地操作**：K1 按键一键启停（启停时重置三环 PID 状态），PC13 LED 指示运行状态。
- **状态显示**：128×64 OLED 实时显示三环的 P/I/D、目标值、实际值与输出值，方便现场调参。
- **安全保护**：俯仰角超过 ±50° 自动停机；FreeRTOS 栈溢出钩子会封锁中断并闪烁 LED；无线发送带超时保护，模块失联不会卡死任务。
- **调试输出**：`printf` 经 `_write` 重定向到 USART1（9600 8N1）。

## 适用场景

- 自动化、电子信息类课程的嵌入式 / 控制类实验与课程设计；
- 学习「传感器 → 姿态解算 → 串级 PID → 电机执行」完整闭环的理想平台；
- 需要在 STM32 上练习 FreeRTOS 任务划分、优先级设计与周期调度的场景；
- 作为两轮平衡车、倒立摆类项目的控制骨架，替换底盘或传感器后可复用。

> 本项目面向教学与原型验证，未做量产级的安全冗余、参数自整定或故障诊断。

## 系统架构

### 控制链路

1. `IMU_task` 读取 MPU6050，用互补滤波解算出俯仰角 `Angle`；
2. `SpeedPID_task` 以左右轮速均值为反馈，输出车身目标倾角 `AnglePID.Target`；
3. `AnglePID_task` 以 `Angle` 为反馈跟踪该目标，输出平均 PWM `AvePWM`；
4. `TurnPID_task` 以左右轮速差为反馈，输出差速量 `DifPWM`；
5. `AnglePID_task` 合成最终输出并限幅到 ±100，再交给 `Motor_SetPWM`：

   ```
   LeftPWM  = AvePWM + DifPWM / 2
   RightPWM = AvePWM - DifPWM / 2
   ```

其中 **角度环是内环**（10 ms，保证直立响应），**速度环与转向环是外环**（50 ms，决定跑多快、跑多直）。

### 任务划分

| 任务 | 周期 | 优先级 | 职责 |
| --- | --- | --- | --- |
| `IMU_task` | 10 ms | 5 | 读取 MPU6050，互补滤波解算俯仰角 |
| `AnglePID_task` | 10 ms | 4 | 角度环，输出平均 PWM 并驱动电机 |
| `SpeedPID_task` | 50 ms | 3 | 速度环，输出角度环目标 |
| `TurnPID_task` | 50 ms | 3 | 转向环，输出差速 PWM |
| `NRF24L01_task` | 10 ms | 2 | 无线遥控收包与状态回传 |
| `BlueTooth_task` | 10 ms | 2 | 蓝牙串口报文解析 |
| `Key_task` | 20 ms | 2 | 按键扫描，控制启停 |
| `OLED_task` | 100 ms | 1 | 三环参数与实时量显示 |
| `LED_task` | 100 ms | 1 | 运行指示灯 |
| `start_task` | 一次性 | 1 | 创建上述任务后自删除 |

## 技术栈与依赖

| 类别 | 选型 | 说明 |
| --- | --- | --- |
| MCU | STM32F103C8T6（LQFP48） | Cortex-M3，64 KB Flash / 20 KB RAM |
| HAL | STM32F1xx HAL Driver | CubeMX 生成，BSD-3-Clause |
| RTOS | FreeRTOS Kernel V11.1.0 | GCC/ARM_CM3 移植层 + `heap_4` 内存管理，MIT |
| 构建 | CMake ≥ 3.22 + Ninja | 由 `CMakePresets.json` 提供 `Debug` / `Release` 预设 |
| 工具链 | `arm-none-eabi-gcc` 14.3.1 | C11，`-mcpu=cortex-m3 -mthumb` |
| 配置工具 | STM32CubeMX | 仅在修改外设/引脚时需要 |
| 烧录调试 | ST-Link（SWD）+ STM32CubeProgrammer | 对应 `PA13/PA14` |

第三方组件均位于仓库内，无需联网拉取：

- `Drivers/` —— ST HAL 与 CMSIS（BSD-3-Clause）
- `ThirdParty/FreeRTOS/` —— 手动移植的内核（MIT），移植说明见 `ThirdParty/FreeRTOS/README.md`

## 硬件连接

引脚分配来自 `01_动态创建任务和删除_FreeRTOS_v10.5.ioc` 与各驱动源码，可对照原理图核对。

| 功能 | 引脚 | 说明 |
| --- | --- | --- |
| 电机 PWM | `PA0`(TIM2_CH1)、`PA1`(TIM2_CH2) | 20 kHz（72 MHz / 36 / 100） |
| 电机方向 1（左） | `PB12`、`PB13` | 正反转控制 |
| 电机方向 2（右） | `PB14`、`PB15` | 正反转控制 |
| 编码器 1 | `PA6`/`PA7`（TIM3_CH1/CH2） | 正交编码器接口 |
| 编码器 2 | `PB6`/`PB7`（TIM4_CH1/CH2） | 正交编码器接口 |
| MPU6050 | `PB10`=SCL、`PB11`=SDA | 软件 I2C，器件地址 `0xD0` |
| OLED | `PB8`=SCL、`PB9`=SDA | 软件 I2C，128×64 |
| 调试串口 | `PA9`=TX、`PA10`=RX（USART1） | 9600 8N1，`printf` 输出 |
| 蓝牙串口 | `PA2`=TX、`PA3`=RX（USART2） | 9600 8N1，接收摇杆报文 |
| NRF24L01 | `PA8`=CE、`PA15`=CSN、`PB3`=SCK、`PB5`=MOSI、`PB4`=MISO | 软件 SPI（`PB3/PB4` 为 JTAG 引脚，已释放为 GPIO） |
| 按键 | `PB1`(K1)、`PB0`(K2)、`PA5`(K3)、`PA4`(K4) | 低电平有效，上拉输入 |
| 运行指示 | `PC13` | 低电平点亮 |
| 下载调试 | `PA13`=SWDIO、`PA14`=SWCLK | SWD |

## 目录结构

```
平衡车程序/
├── Core/                     # CubeMX 生成的工程骨架
│   ├── Inc/                  # main.h、外设头文件、FreeRTOSConfig.h
│   └── Src/                  # main.c、gpio/tim/usart 初始化、中断、时基
│       └── freertos_demo.c   # ★ 任务划分与三环控制实现
├── User/                     # 用户代码（CubeMX 不会覆盖）
│   ├── BSP/                  # 板级驱动：LED、Key、OLED、MyI2C、PWM、Encoder、Serial、NRF24L01
│   ├── App/                  # 应用驱动：Motor（电机）、MPU6050（六轴传感器）
│   └── Algorithm/            # PID 算法封装
├── ThirdParty/FreeRTOS/      # 手动移植的 FreeRTOS V11.1.0 内核
├── Drivers/                  # ST HAL + CMSIS（CubeMX 生成）
├── cmake/
│   ├── gcc-arm-none-eabi.cmake   # 工具链与编译/链接选项
│   └── stm32cubemx/              # CubeMX 生成的源文件清单
├── build/                    # 构建产物（已 gitignore）
├── CMakeLists.txt            # 顶层构建脚本，含 FreeRTOS 与 User 源码收集
├── CMakePresets.json         # Debug / Release 配置预设
├── 01_动态创建任务和删除_FreeRTOS_v10.5.ioc  # CubeMX 工程文件
└── STM32F103xx_FLASH.ld      # 链接脚本
```

## 构建与运行

### 1. 环境准备

- CMake ≥ 3.22、Ninja
- `arm-none-eabi-gcc` 14.3.1（随 STM32CubeCLT / STM32CubeIDE 一起安装）
- 可选：STM32CubeMX（改 `.ioc` 时用）、STM32CubeProgrammer（烧录用）

> ⚠️ `CMakePresets.json` 与 `cmake/gcc-arm-none-eabi.cmake` 中的 `CMAKE_MAKE_PROGRAM`、`CMAKE_C_COMPILER` 等写的是作者本机的 STM32Cube 安装路径（`C:/Users/hasee/AppData/Local/stm32cube/bundles/...`）。换机器编译前，请把这几处改成自己的路径，或确保该目录下存在对应版本的 cmake/ninja/gcc。

### 2. 编译

```bash
# 在仓库根目录执行
cmake --preset Debug
cmake --build --preset Debug
```

产物：`build/Debug/Proj01.elf`（同时生成 `Proj01.map`）。

Release 构建（`-Os` 优化）：

```bash
cmake --preset Release
cmake --build --preset Release
```

构建结束会打印内存占用。当前 Debug 构建的参考值：

```
RAM:   16304 B / 20 KB   (79.61%)
FLASH: 55384 B / 64 KB   (84.51%)
```

Flash 余量已不足 16%，继续加功能前建议先切到 Release 或裁剪代码。

### 3. 烧录

用 ST-Link 通过 SWD 连接 `PA13/PA14`，在 STM32CubeIDE / STM32CubeProgrammer 中选择 `build/Debug/Proj01.elf` 下载即可。

如已安装 STM32CubeProgrammer CLI，也可直接用命令行（该命令不随仓库提供，需自行确认工具在 PATH 中）：

```bash
STM32_Programmer_CLI -c port=SWD -w build/Debug/Proj01.elf -rst
```

## 基本使用方法

1. **上电**：OLED 点亮，显示 `Angle` / `Speed` / `Turn` 三列参数；此时 `RunFlag = 0`，电机不输出。
2. **确认姿态**：车体静止直立时，OLED 的 `A:`（滤波后角度）应接近 `0`。若偏差较大，检查 MPU6050 安装方向与陀螺仪零漂值（见「配置说明」）。
3. **启动**：按 **K1**（`PB1`），三环 PID 状态清零并置 `RunFlag = 1`，PC13 LED 常亮，电机开始闭环输出。再次按 K1 停机。
4. **遥控**（二选一）
   - **蓝牙**：手机/上位机通过 USART2（9600 8N1）发送文本报文 ``[joystick,LV,RH]``。`LV` 为前后量、`RH` 为转向量，按 `int8` 解析；固件按 `LV/25`、`RH/25` 折算为速度环与转向环目标。
   - **NRF24L01**：接收 32 字节定长包，字段含义见下表；发 `ID=0x01` 时固件回传一帧 `ID=0x02` 的状态包。
5. **观察**：OLED 每 100 ms 刷新，可边跑边看三环的 `P/I/D`、`T:`（目标）、实际值与 `O:`（输出），用于现场微调。

### 无线数据包格式（32 字节）

接收（遥控器 → 小车）：

| 偏移 | 字段 | 说明 |
| --- | --- | --- |
| `[0]` | ID | 报文标识 |
| `[2]` | LV | 前后摇杆量，折算为 `SpeedPID.Target` |
| `[3]` | RH | 转向摇杆量，折算为 `TurnPID.Target` |
| `[5]` | KEY | `1` 时切换启停 |

发送（小车 → 遥控器，`ID=0x02`）：

| 偏移 | 字段 | 类型 |
| --- | --- | --- |
| `[1]` / `[2]` | 左 / 右 PWM | `int8_t` |
| `[4]` | 俯仰角 `Angle` | `float` |
| `[8]` | 左轮速 | `float` |
| `[12]` | 右轮速 | `float` |

## 配置说明

固件没有运行期配置文件，主要参数以宏和结构体初值的形式写在源码里，改完需重新编译。

| 参数 | 位置 | 当前值 |
| --- | --- | --- |
| 角度环 PID | `Core/Src/main.c` `AnglePID` | `Kp=4, Ki=0.2, Kd=6`，输出 ±100 |
| 速度环 PID | `Core/Src/main.c` `SpeedPID` | `Kp=2.5, Ki=0, Kd=0`，输出 ±20 |
| 转向环 PID | `Core/Src/main.c` `TurnPID` | `Kp=2, Ki=4, Kd=0`，输出 ±50 |
| 积分分离阈值 | 同上 `ErrorMax` | 100 |
| 互补滤波系数 | `Core/Src/freertos_demo.c` `IMU_task` | `Alpha = 0.01`（与 10 ms 周期对应） |
| 陀螺仪零漂补偿 | `Core/Src/freertos_demo.c` `IMU_task` | `GY - 70` |
| 倾角保护阈值 | `Core/Src/freertos_demo.c` `AnglePID_task` | ±50° 触发停机 |
| 轮速换算系数 | `Core/Src/freertos_demo.c` `SpeedPID_task` | `脉冲 / 44 / 0.05 / 9.27666` |
| 遥控量折算比例 | `Core/Src/freertos_demo.c` | 摇杆量 `/ 25.0` |
| 无线地址与信道 | `User/BSP/Src/NRF24L01.c` | 地址 `11 22 33 44 55`，`RF_CH = 0x02` |
| 串口波特率 | `Core/Src/usart.c` | USART1 / USART2 均为 9600 8N1 |
| PWM 频率 | `Core/Src/tim.c` | `PSC=35, ARR=99` → 20 kHz |
| RTOS 配置 | `Core/Inc/FreeRTOSConfig.h` | 100 Hz tick、8 级优先级、堆 10240 B、栈溢出检查等级 2 |

调参建议顺序：先只开角度环让车「站住」，再加速度环抑制漂移，最后加转向环修直线。改动 PID 后务必确认 `Motor_SetPWM` 的限幅（±100）与 `AnglePID.OutMax` 匹配，避免饱和后积分继续累积。

## 常用命令

```bash
# 配置 + 编译（Debug）
cmake --preset Debug && cmake --build --preset Debug

# 编译（Release）
cmake --preset Release && cmake --build --preset Release

# 清理构建产物
cmake --build build/Debug --target clean

# 查看固件各段大小
arm-none-eabi-size build/Debug/Proj01.elf

# 反汇编 / 符号表（排查问题时）
arm-none-eabi-objdump -d build/Debug/Proj01.elf | less
arm-none-eabi-nm --size-sort build/Debug/Proj01.elf | tail -20
```

## 测试与验证

仓库**没有**单元测试、集成测试或 CI 配置，验证依赖「编译通过 + 实车观察」，因此没有可直接执行的测试命令。可参考的检查项：

1. **编译验证**：`cmake --build --preset Debug` 应无 error；关注末尾 RAM/FLASH 占比是否仍在预算内。
2. **静态检查**：工程自带 `compile_commands.json`（`CMAKE_EXPORT_COMPILE_COMMANDS`），`.clangd` 已指向 `build/Debug`，VS Code + clangd 可直接报错提示。
3. **传感器验证**：上电后转动车体，OLED 的 `A:` 应连续跟随；静止直立时应稳定在 0° 附近，抖动过大说明零漂或滤波系数需调整。
4. **执行器验证**：K1 启动后轻推车体，轮子应朝「追赶倾倒方向」转动；方向相反则调换电机线或取反 `Motor_SetPWM` 内的电平。
5. **通信验证**：USART1 接 USB-TTL 可看 `printf` 输出；蓝牙发 `[joystick,0,0]` 后 `SpeedPID.Target` 应归零。
6. **保护验证**：把车体倾倒超过 50°，电机应立即停转（`RunFlag` 被清零）。

## 部署

本项目是裸机固件，部署即「烧录到目标板」：

1. 编译出 `build/Debug/Proj01.elf`；
2. ST-Link 连接 SWD（`PA13`/`PA14`）与 GND、3.3V；
3. 用 STM32CubeProgrammer 下载并复位，或直接在 STM32CubeIDE 中点击下载；
4. 首次上电先架空车轮测试转向与启停，确认无误再落地闭环。

没有 Docker、服务端或云端部署环节。

## 注意事项与已知限制

- **不要用 CubeMX 重新生成 FreeRTOS**：内核是手动移植到 `ThirdParty/` 的，若在 `.ioc` 中勾选 FreeRTOS 中间件，会再引入一套内核导致符号冲突（详见 `ThirdParty/FreeRTOS/README.md`）。
- **CubeMX 会覆盖 `Middlewares/`**：因此内核刻意放在 `ThirdParty/`；顶层 `CMakeLists.txt` 也加了「跳过不存在源文件」的保护，防止重新生成后 `Core/Src/freertos.c` 缺失导致配置失败。
- **文件名大小写敏感**：Windows 下不要创建与内核头文件仅大小写不同的文件（如 `Core/Inc/freertos.h`），否则 `FreeRTOS.h` 会被抢占。
- **无线 ID 判断存在冗余**：`NRF24L01_task` 中 `if (ID == 0x00 || 0x01)` 恒为真，实际对所有 ID 生效，接入多设备时需改为 `ID == 0x00 || ID == 0x01`。
- **参数与车体强相关**：PID、轮速换算系数、陀螺仪零漂均按当前样车标定，换电机、换轮径或换电池后需重新整定。
- **无自动化测试与 CI**，回归依赖人工实车验证。

## 贡献

- 提交前请保证 `cmake --build --preset Debug` 通过，且不引入新的编译警告；
- 保持分层：板级驱动放 `User/BSP`，应用驱动放 `User/App`，算法放 `User/Algorithm`，任务逻辑放 `Core/Src/freertos_demo.c`；
- 修改 `.ioc` 或外设初始化后，请在提交说明中注明，便于他人同步硬件接线；
- 一个 PR 只做一件事，控制参数调整请附上实车现象说明。

## 许可证

本仓库根目录**未附带 LICENSE 文件**，项目自身代码的授权方式尚未声明，使用或再分发前请先与作者确认。

仓库内第三方组件遵循各自许可：

- FreeRTOS Kernel —— MIT（`ThirdParty/FreeRTOS/Source/LICENSE.md`）
- STM32F1xx HAL Driver / CMSIS —— BSD-3-Clause（`Drivers/.../LICENSE.txt`）
- OLED 驱动部分代码版权归江协科技（见 `User/BSP/Inc/OLED.h` 文末声明）

---

维护者：geblin1 ｜ 最后更新：2026-11
