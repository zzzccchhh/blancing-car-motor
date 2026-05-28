# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Toolchain

- **MCU**: CH32V307VCT6 (RISC-V rv32imafcxw, ilp32f ABI)
- **Compiler**: riscv-none-embed-gcc (MounRiver Toolchain)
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

The build outputs go to the `build/` directory (gitignored).

## Project Architecture

```
src/               Application code
  main.c           Entry point: init, then loop pumping debug waveform
  isr.c            All interrupt handlers (TIM3 → Motor_Control_ISR)
  motor/
    motor.c        Motor control: PID, speed measurement, PWM, filtering
    motor.h        PID/Filter types, config macros, API declarations
sdk/               WCH official SDK (Core, Peripheral, Startup, Linker)
zf_common/         SeekFree abstraction layer (clock, interrupt, FIFO, etc.)
zf_driver/         SeekFree peripheral drivers (GPIO, PWM, encoder, UART, etc.)
zf_device/         SeekFree device drivers (camera, IMU, ToF, etc.)
zf_components/     SeekFree components (assistant protocol)
```

## Control Flow

1. `main()` calls `Motor_Init()` to set up GPIO, encoder (TIM2), PWM (TIM10), and control timer (TIM3)
2. `TIM3_IRQHandler` fires every 10ms → calls `Motor_Control_ISR()`
3. Inside `Motor_Control_ISR()`:
   - Read encoder delta → compute RPM → apply outlier rejection + moving average filter
   - Slew-rate limit the target RPM
   - Positional PID compute → clamp → PWM slew-rate limit → set duty cycle
4. Back in `main()` loop, `report_flag` triggers UART3 debug waveform output

## Key Configuration (src/motor/motor.h)

| Macro | Default | Description |
|-------|---------|-------------|
| PPR | 13 | Encoder pulses per revolution |
| GEAR_RATIO | 20.0 | Gearbox reduction ratio |
| PWM_PERIOD | 7199 | PWM timer period (20kHz) |
| CONTROL_PERIOD_MS | 10 | PID control interval |
| SPEED_AVG_N | 4 | Moving average window |
| PWM_SLEW_STEP | 4000 | Max PWM change per cycle |
| TARGET_RPM_SLEW_STEP | 30.0 | Max target RPM change per cycle |

## PID Tuning

- **Kp = 30.0, Ki = 600.0, Kd = 0.5**
- Anti-windup: integral stops accumulating when output is saturated and error has same sign
- Integral clamp: `±out_max / ki`
- Positional PID formula: `out = Kp*e + Ki*∫e dt + Kd*de/dt`

## Debug Output

- UART3, 115200 baud
- Frame: `0x03 0xFC data_lo data_hi 0xFC 0x03` (int16 RPM)
