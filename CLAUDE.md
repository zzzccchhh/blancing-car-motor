# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Toolchain

- **MCU**: CH32V307VCT6 (RISC-V rv32imafcxw, ilp32f ABI)
- **Compiler**: riscv32-wch-elf-gcc (MounRiver Toolchain 15.2.0)
- **IDE**: VS Code + EIDE (Embedded IDE) extension
- **Debugger**: OpenOCD + WCH-Link

## Build & Flash

Build, flash, and clean commands are available as VS Code tasks via the EIDE extension:

```
Build:           VS Code task "build"
Flash:           VS Code task "flash"
Build + Flash:   VS Code task "build and flash"
Clean:           VS Code task "clean"
```

Manual flash via OpenOCD:
```
download.cmd <path/to/firmware.hex>
```

The build outputs go to the `build/` directory (gitignored). No Makefile — EIDE generates build scripts automatically.

## Project Architecture

This is a **balance car** (self-balancing robot) project with a dual-loop PID control structure.

```
src/
  main.c           Entry point: IMU init, outer loop call, UART waveform output
  isr.c            All interrupt handlers (TIM6→IMU, TIM7→motor control)
  motor/
    motor.c        Dual motor inner-loop: speed PID, encoder, PWM, bidirectional
    motor.h        Motor_t struct (per-motor state), macros, API
  balance/
    balance.c      Outer loop: balance + speed + turn → left/right target RPM
    balance.h      BalanceCtrl_t struct, tuning API, default PID parameters
  IMU/
    imu_angle.c    Complementary filter pitch/roll (deg, IMU660RA via SPI3)
    imu_angle.h    Public API: imu_angle_get_pitch/roll, reset_zero
    imu_timer.c    TIM6 10ms PIT for periodic IMU update
    imu_timer.h    imu_update_flag declaration
```

## Control Flow (Dual-Loop)

```
Outer loop (balance.c, 10ms, main loop)
  pitch → balance PID → base_speed
  wheel speed → speed PID → speed_correction
  turn input → turn_cmd
  → left_target = base_speed + speed_correction - turn_cmd
  → right_target = base_speed + speed_correction + turn_cmd
  → Motor_SetTargetRPM(left/right)

Inner loop (motor.c, 10ms, TIM7 ISR)
  target_rpm → slew limit → speed PID → PWM slew → direction GPIO + PWM duty
  encoder → delta → RPM → filter → feedback
```

Key: the outer loop computes **target RPM** (signed, supports reverse), the inner loop tracks it via speed PID and controls direction pins automatically.

## Timer Allocation

| Timer | Purpose |
|-------|---------|
| TIM2 | Motor1 encoder (A0/A1) |
| TIM4 | Motor2 encoder (D12/D13) |
| TIM6 | IMU angle update (10ms PIT) |
| TIM7 | Motor speed PID (10ms PIT) |
| TIM10 CH3 | Motor1 PWM (D5) |
| TIM10 CH4 | Motor2 PWM (D7) |

TIM6 was moved from TIM2 to avoid conflict with motor encoder.

## Motor Pin Map

| Signal | Motor1 | Motor2 |
|--------|--------|--------|
| IN1 (dir) | E12 | B0 |
| IN2 (dir) | E14 | B2 |
| PWM | D5 (TIM10_CH3) | D7 (TIM10_CH4) |
| Encoder CH1 | A0 (TIM2_CH1) | D12 (TIM4_CH1) |
| Encoder CH2 | A1 (TIM2_CH2) | D13 (TIM4_CH2) |
| STBY (shared) | E10 | E10 |

Direction: IN1=HIGH+IN2=LOW = forward; IN1=LOW+IN2=HIGH = reverse. STBY=LOW = emergency stop.

## Key Configuration (src/motor/motor.h)

| Macro | Default | Description |
|-------|---------|-------------|
| PPR | 13 | Encoder pulses per revolution |
| ENCODER_MULTIPLIER | 2 | Mode-2 (2x counting) |
| GEAR_RATIO | 28.0 | Gearbox reduction |
| PWM_PERIOD | 7199 | PWM timer period (20kHz) |
| CONTROL_PERIOD_MS | 10 | PID control interval |
| TARGET_RPM_SLEW_STEP | 30.0 | Max RPM change per cycle |
| PWM_SLEW_STEP | 4000 | Max PWM change per cycle |

## Key Configuration (src/balance/balance.h)

| Macro | Default | Description |
|-------|---------|-------------|
| BALANCE_ANGLE_KP | 8.0 | Balance loop proportional |
| BALANCE_ANGLE_KD | 0.5 | Balance loop derivative (uses pitch_rate) |
| BALANCE_SPEED_KP | 0.0 | Speed loop (disabled for initial tuning) |
| BALANCE_MAX_PITCH | 30.0 | Fall protection threshold (deg) |
| BALANCE_DERIV_ALPHA | 0.7 | pitch_rate low-pass filter coefficient |

## Critical Design Notes

- **Bidirectional motor control**: `Motor_t.last_pwm_cmd` is `int16_t` (signed). Negative = reverse. Direction pins are toggled automatically in `Motor_ControlSingle`.
- **Fall protection** (balance.c): STBY=0 stops motors, does NOT reset IMU. On recovery (pitch < recover_pitch), integrals are zeroed and STBY=1 re-enables.
- **Motor inner-loop PID**: Ki should be 0 for balance cars — the outer loop (speed PID) already provides integral action. High Ki causes windup on direction reversal.
- **pitch_rate** is computed inside balance.c via discrete differentiation + first-order LPF, not from external gyro.
- **UART3 debug frame** (115200 baud): `0x03 0xFC d1_lo d1_hi d2_lo d2_hi 0xFC 0x03` — currently sends pitch×10 and pitch_rate×10.

## Debug Output

- UART3, 115200 baud
- Frame: `0x03 0xFC data1_lo data1_hi data2_lo data2_hi 0xFC 0x03` (2× int16)
