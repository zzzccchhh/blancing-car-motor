# CH32V307 直流电机速度控制

基于 CH32V307VCT6 微控制器的双直流电机闭环速度控制系统，使用位置式 PID 算法实现精确转速控制。

## 硬件配置

| 项目 | 参数 |
|------|------|
| MCU | CH32V307VCT6 (RISC-V, 144MHz) |
| 驱动芯片 | 电机驱动（双H桥） |
| 编码器 | 13 PPR 正交编码器，模式2（2倍频） |
| 减速比 | 28:1 |
| PWM 频率 | 20 kHz |
| 控制周期 | 10 ms |

## 引脚配置

### 电机1

| 功能 | 引脚 | 说明 |
|------|------|------|
| AIN1 | E12 | 电机方向控制 (HIGH=正转) |
| AIN2 | E14 | 电机方向控制 (LOW=正转) |
| STBY | E10 | 电机使能 (共享) |
| PWM | D5 (TIM10_CH3) | 20kHz PWM 输出 |
| 编码器A | A0 (TIM2_CH1) | 正交编码器 A 相 |
| 编码器B | A1 (TIM2_CH2) | 正交编码器 B 相 |

### 电机2

| 功能 | 引脚 | 说明 |
|------|------|------|
| BIN1 | B0 | 电机方向控制 (HIGH=正转) |
| BIN2 | B2 | 电机方向控制 (LOW=正转) |
| STBY | E10 | 电机使能 (共享) |
| PWM | D7 (TIM10_CH4) | 20kHz PWM 输出 |
| 编码器A | D12 (TIM4_CH1) | 正交编码器 A 相 |
| 编码器B | D13 (TIM4_CH2) | 正交编码器 B 相 |

### 调试接口

| 功能 | 引脚 | 说明 |
|------|------|------|
| 波形输出 | UART3 | 调试波形发送 (115200) |

## 目录结构

```
car_motor/
├── src/
│   ├── main.c              # 入口：初始化，双电机波形发送
│   ├── isr.c               # 中断服务程序 (TIM7→Motor_Control_ISR)
│   ├── isr.h               # 中断头文件
│   └── motor/
│       ├── motor.c         # 双电机控制：PID、编码器、PWM
│       └── motor.h         # Motor_t 结构体、宏定义、API 声明
├── sdk/                    # 官方 SDK
├── zf_common/              # 逐飞公共层
├── zf_driver/              # 逐飞驱动层
├── zf_device/              # 逐飞设备层
├── zf_components/          # 逐飞组件
└── download.cmd            # 下载脚本
```

## 系统架构

```
目标转速 ──► 斜率控制 ──► PID控制器 ──► PWM斜率控制 ──► 电机驱动 ──► 编码器 ──► 测量转速
                 │                                                         ▲
                 │                                                         │
                 └────────────────── 反馈 ◄────────────────────────────────┘
```

两个电机各自独立运行以上控制环路，由 `Motor_Control_ISR()` 每 10ms（TIM7）统一调度。

## 核心算法

### PID 参数（位置式）

| 参数 | 值 | 说明 |
|------|-----|------|
| Kp | 10.0 | 比例系数 |
| Ki | 200.0 | 积分系数 |
| Kd | 0.5 | 微分系数 |
| 积分限幅 | out_max / ki | 防止积分饱和 |

### 斜率控制

| 参数 | 值 | 说明 |
|------|-----|------|
| 目标转速斜率 | 30 RPM / 10ms | 平滑过渡到新目标 |
| PWM 斜率 | 4000 / 10ms | 缓启动，减少冲击 |

### 速度滤波

- 启用 4 次移动平均滤波
- 异常值阈值：±10000 RPM

### 关键公式

```c
// 电机轴转速 (RPM) = 脉冲增量 × 6000 / (PPR × 2)
// 输出轴转速 (RPM) = 电机转速 / 减速比
// PPR = 13，编码器模式2 = 2倍频 → 每转硬件脉冲数 = 26
```

## 调试波形协议

通过 UART3 发送双电机转速，波特率 115200，数据格式：

| 字节 | 值 | 说明 |
|------|-----|------|
| 0 | 0x03 | 帧头 |
| 1 | 0xFC | 协议标识 |
| 2 | 电机1 data[7:0] | 数据低字节 |
| 3 | 电机1 data[15:8] | 数据高字节 |
| 4 | 电机2 data[7:0] | 数据低字节 |
| 5 | 电机2 data[15:8] | 数据高字节 |
| 6 | 0xFC | 协议标识 |
| 7 | 0x03 | 帧尾 |

## API 参考

### Motor_t 结构体

每个电机独立拥有 PID 参数、滤波器状态和硬件配置。

### Motor_Init()

初始化电机1：GPIO、TIM2 编码器、TIM10_CH3 PWM (D5)、TIM7 10ms 定时中断。

### Motor2_Init()

初始化电机2：GPIO、TIM3 编码器、TIM10_CH4 PWM (D7)。

### Motor_SetTargetRPM(float rpm)

设置电机1目标输出轴转速 (RPM)。

### Motor2_SetTargetRPM(float rpm)

设置电机2目标输出轴转速 (RPM)。

### Motor_GetMeasuredRPM()

获取电机1当前测量转速 (RPM)。

### Motor2_GetMeasuredRPM()

获取电机2当前测量转速 (RPM)。

### Motor_Control_ISR()

双电机控制中断回调，由 TIM7_IRQHandler 每 10ms 调用一次。

## 编译与下载

使用 VS Code + EIDE 扩展编译：

```
Build:           VS Code task "build"
Flash:           VS Code task "flash"
Build + Flash:   VS Code task "build and flash"
Clean:           VS Code task "clean"
```

手动下载（需连接 WCH-Link）：
```bash
./download.cmd <path/to/firmware.hex>
```

## 许可证

本项目基于逐飞科技 CH32V307VCT6 开源库，遵循 GPLv3 许可证。

- 逐飞科技: https://seekfree.taobao.com/
- WCH: https://www.wch.cn/