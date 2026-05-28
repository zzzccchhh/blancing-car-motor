# CH32V307 平衡小车

基于 CH32V307VCT6 微控制器的平衡小车控制系统，采用双闭环 PID（直立环 + 速度环）实现车体平衡。

## 硬件配置

| 项目 | 参数 |
|------|------|
| MCU | CH32V307VCT6 (RISC-V, 144MHz) |
| 驱动芯片 | 双H桥电机驱动 |
| 编码器 | 13 PPR 正交编码器，模式2（2倍频） |
| 减速比 | 28:1 |
| IMU | IMU660RA (SPI3) |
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

### IMU

| 功能 | 引脚 | 说明 |
|------|------|------|
| SPI SCK | B3 (SPI3_SCK) | SPI 时钟 |
| SPI MOSI | B5 (SPI3_MOSI) | 主出从入 |
| SPI MISO | B4 (SPI3_MISO) | 主入从出 |
| CS | C10 | 片选 (软件控制) |

### 调试接口

| 功能 | 引脚 | 说明 |
|------|------|------|
| 波形输出 | UART3 | 调试波形发送 (115200) |

## 系统架构

```
                          ┌──────────────────────────────────────────┐
                          │            外环 (balance.c)              │
                          │                                          │
  pitch (IMU) ──► 直立环 ──► base_speed ─┐                           │
  pitch_rate ──► (Kp+Kd)                 ├► 左/右轮目标转速 ──► 内环  │
  轮速 ──────► 速度环 ──► speed_correction ┘                           │
  转向输入 ──► 转向环 ──► turn_cmd ──────┘                           │
                          │                                          │
                          └──────────────────────────────────────────┘
                                              │
                          ┌───────────────────▼───────────────────┐
                          │        内环 (motor.c) × 2             │
                          │                                       │
                          │  目标转速 → 斜率控制 → PID → PWM → 电机 │
                          │  编码器 → 测量转速 → 反馈              │
                          └───────────────────────────────────────┘
```

## PID 控制详解

### 一、整体控制链路

平衡小车采用 **双环串级控制** 结构：

```
外环（balance.c, 10ms）
  pitch → 直立环 → base_speed
  轮速   → 速度环 → speed_correction
  转向   → 转向环 → turn_cmd

内环（motor.c, 10ms）
  目标转速 → 目标斜率限制 → PID → PWM斜率限制 → PWM输出
  编码器   → 测量转速 → 滤波 → 反馈
```

**外环不直接输出 PWM**，而是计算左右轮目标转速，交给内环 PID 执行。

---

### 二、外环 — 直立环（角度环）

**目标**：让车保持竖直（pitch ≈ 0°）

**输入**：`pitch`（俯仰角，deg）、`pitch_rate`（俯仰变化率，deg/s）

**输出**：`base_speed`（基础目标转速，RPM）

```
error = pitch_ref - pitch            // pitch_ref 通常 = 0
base_speed = Kp × error + Ki × ∫error + Kd × (-pitch_rate)
```

| 参数 | 默认值 | 作用 |
|------|--------|------|
| Kp | 8.0 | 倾角越大，电机转越快 |
| Ki | 0.0 | 消除稳态误差（调试初期关掉） |
| Kd | 0.5 | 抑制震荡，使用 pitch_rate 作为微分反馈 |

**注意**：D 项使用 `-pitch_rate` 而非对 error 做差分，因为 pitch_rate 已经是角度变化率，符号相反。

---

### 三、外环 — 速度环

**目标**：抑制车体缓慢前冲/后漂

**输入**：左轮实测转速 + 右轮实测转速

**输出**：`speed_correction`（速度修正量，RPM），叠加到 base_speed

```
avg_speed = (speed_l + speed_r) / 2
speed_error = avg_speed - 0           // 目标速度 = 0（原地站稳）
speed_correction = Kp × speed_error + Ki × ∫speed_error + Kd × d(speed_error)
```

| 参数 | 默认值 | 作用 |
|------|--------|------|
| Kp | 0.0 | 调试初期关掉 |
| Ki | 0.0 | 调试初期关掉 |
| Kd | 0.0 | 调试初期关掉 |

**调试顺序**：先站稳（只开直立环）→ 再加速度环防漂移

---

### 四、外环 — 转向环

**目标**：左右轮差速控制（预留接口）

```
left_target  = base_speed + speed_correction - turn_cmd
right_target = base_speed + speed_correction + turn_cmd
```

`turn_cmd` 由外部输入（遥控/路径规划），默认为 0。

---

### 五、内环 — 电机速度 PID

**目标**：让电机快速跟踪目标转速

**输入**：外环输出的目标转速（RPM）

**输出**：PWM 占空比

每个控制周期（10ms）执行以下步骤：

```
1. 编码器读取 → 脉冲增量 delta
2. delta × 6000 / PULSE_PER_REV / GEAR_RATIO → 实测转速 (RPM)
3. 滑动平均滤波（4次）+ 异常值剔除
4. 目标转速斜率限制（±30 RPM/周期）
5. PID 计算 → PWM 输出
6. PWM 斜率限制（±4000/周期）→ 写入硬件
```

| 参数 | 默认值 | 说明 |
|------|--------|------|
| Kp | 10.0 | 比例系数 |
| Ki | 200.0 | 积分系数 |
| Kd | 0.5 | 微分系数 |
| PWM 上限 | 7199 | 对应 100% 占空比 |
| 目标斜率 | 30 RPM/10ms | 防止突变 |
| PWM 斜率 | 4000/10ms | 缓启动，减少冲击 |

**抗积分饱和**：当输出饱和且误差同向时，停止积分累加；积分项限幅 = `out_max / ki`。

---

### 六、pitch_rate 计算

外环内部自行计算俯仰变化率，不依赖外部输入：

```c
pitch_rate_raw = (pitch_now - pitch_prev) / dt     // dt = 0.01s (10ms)
pitch_rate_filt = α × pitch_rate_filt + (1-α) × pitch_rate_raw
```

| 参数 | 默认值 | 说明 |
|------|--------|------|
| α | 0.7 | 滤波系数，越大滤波越强 |
| 单位 | deg/s | 与 pitch 单位一致 (度) |
| 异常限幅 | ±2000 deg/s | 防止噪声导致控制发散 |

---

### 七、保护机制

| 保护 | 触发条件 | 动作 |
|------|----------|------|
| 跌倒保护 | `|pitch| > 30°` | 立即停机，关闭控制 |
| 输出限幅 | 左/右轮目标转速 > `max_speed` | 钳位到 ±300 RPM |
| 积分限幅 | 积分值 > `out_max / ki` | 停止累加 |
| 死区 | `|pitch| < 0.5°` | 直立环输出 0，避免低速抖动 |
| 启停保护 | `BalanceControl_Enable(0)` | 清零所有历史状态 |
| pitch_rate 限幅 | `|rate| > 2000 deg/s` | 钳位，防发散 |

---

### 八、调参步骤（站稳优先）

```
步骤1: 关掉速度环和积分
  BALANCE_SPEED_KP = 0, KI = 0, KD = 0
  BALANCE_ANGLE_KI = 0

步骤2: 从小到大调直立环 Kp
  Kp=3 → Kp=5 → Kp=8 → Kp=12 ...
  直到车能响应倾斜但不震荡

步骤3: 加 Kd 抑制震荡
  Kd=0.3 → Kd=0.5 → Kd=0.8 ...
  直到震荡消失

步骤4: 站稳后加速度环防漂移
  SPEED_KP=1.0, KI=0.05
```

## 目录结构

```
car_motor/
├── src/
│   ├── main.c              # 入口：IMU初始化 + 外环调用 + 数据上报
│   ├── isr.c               # 中断服务程序 (TIM6→IMU, TIM7→电机)
│   ├── isr.h               # 中断头文件
│   ├── motor/
│   │   ├── motor.c         # 双电机内环：PID、编码器、PWM
│   │   └── motor.h         # Motor_t 结构体、宏定义、API
│   ├── balance/
│   │   ├── balance.c       # 外环：直立环 + 速度环 + pitch_rate
│   │   └── balance.h       # BalanceCtrl_t 结构体、调参接口
│   └── IMU/
│       ├── imu_angle.c     # 互补滤波姿态解算
│       ├── imu_angle.h     # pitch/roll 获取接口
│       ├── imu_timer.c     # TIM6 10ms 周期中断
│       └── imu_timer.h     # imu_update_flag
├── sdk/                    # 官方 SDK
├── zf_common/              # 逐飞公共层
├── zf_driver/              # 逐飞驱动层
├── zf_device/              # 逐飞设备层
├── zf_components/          # 逐飞组件
└── download.cmd            # 下载脚本
```

## 定时器分配

| 定时器 | 用途 | 周期 |
|--------|------|------|
| TIM2 | 电机1 编码器 (A0/A1) | — |
| TIM4 | 电机2 编码器 (D12/D13) | — |
| TIM6 | IMU 角度更新中断 | 10ms |
| TIM7 | 电机速度 PID 中断 | 10ms |
| TIM10 | PWM 输出 (CH3=D5, CH4=D7) | 20kHz |

## 调试波形协议

通过 UART3 发送数据，波特率 115200，帧格式：

```
0x03 0xFC d1_lo d1_hi d2_lo d2_hi 0xFC 0x03
```

当前发送内容：

| 通道 | 数据 | 格式 |
|------|------|------|
| 通道1 | pitch × 10 | int16，123 = 12.3° |
| 通道2 | pitch_rate × 10 | int16，单位 deg/s |

## API 参考

### 外环 API (balance.h)

```c
void BalanceControl_Init(void);                          // 初始化外环
void BalanceControl_Enable(uint8_t en);                  // 使能/失能（失能时清零状态）
void BalanceControl_SetPitchRef(float pitch_ref);        // 设置目标俯仰角
void BalanceControl_SetTurnCmd(float turn);              // 设置转向差速
void BalanceControl_SetAnglePID(float kp, float ki, float kd);  // 设置直立环PID
void BalanceControl_SetSpeedPID(float kp, float ki, float kd);  // 设置速度环PID
void BalanceControl_SetDerivFilter(float alpha);         // 设置 pitch_rate 滤波系数
void BalanceControl_SetLimits(float max_speed, float max_pitch, float integral_limit);
void BalanceControl_Update(float pitch, float speed_l, float speed_r);  // 控制主函数
float BalanceControl_GetPitchRate(void);                 // 获取 pitch_rate
float BalanceControl_GetLeftTargetSpeed(void);           // 获取左轮目标转速
float BalanceControl_GetRightTargetSpeed(void);          // 获取右轮目标转速
float BalanceControl_GetBalanceOutput(void);             // 获取直立环输出
```

### 内环 API (motor.h)

```c
void Motor_Init(void);                     // 电机1初始化
void Motor2_Init(void);                    // 电机2初始化
void Motor_SetTargetRPM(float rpm);        // 设置电机1目标转速
void Motor2_SetTargetRPM(float rpm);       // 设置电机2目标转速
float Motor_GetMeasuredRPM(void);          // 获取电机1实测转速
float Motor2_GetMeasuredRPM(void);         // 获取电机2实测转速
```

### IMU API (imu_angle.h)

```c
void imu_angle_init(void);         // IMU初始化（含陀螺仪校准）
void imu_angle_update(float dt);   // 互补滤波更新（TIM6 ISR 中调用）
void imu_angle_reset_zero(void);   // 将当前姿态设为零点
float imu_angle_get_pitch(void);   // 获取俯仰角 (deg)
float imu_angle_get_roll(void);    // 获取横滚角 (deg)
```

## 编译与下载

使用 VS Code + EIDE 扩展：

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
