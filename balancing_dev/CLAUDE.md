# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Bench firmware for a Nucleo-F446RE that talks to **one** Slave_V1.1 LTC6811-2 battery-monitor module over isoSPI (via an LTC6820 adapter). It continuously reads cell voltages and optionally runs passive top-balancing. It is a stripped-down testbed extracted from a full BMS project — the original working code it was adapted from is kept for reference in `Core/docs/` (not compiled; depends on headers that don't exist here).

## Build

IAR EWARM project: open `EWARM/Project.eww` and build there. There is no CLI build, no tests, no linter. New `.c` files must be added to `EWARM/balancing_dev.ewp` (Application/User/Core group) by hand or via the IDE.

For a quick syntax/warning check without IAR, the STM32CubeIDE-bundled GCC works:

```
"/c/ST/STM32CubeIDE_1.14.1/STM32CubeIDE/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1.win32_1.0.100.202509120712/tools/bin/arm-none-eabi-gcc.exe" \
  -c -Wall -Wextra -mcpu=cortex-m4 -mthumb -DSTM32F446xx -DUSE_HAL_DRIVER \
  -ICore/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy \
  -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -o /dev/null <file.c>
```

Peripheral config is CubeMX-generated from `balancing_dev.ioc`; hand-written code in `main.c` lives only inside `USER CODE` blocks so regeneration doesn't destroy it.

## The balancing on/off switch

`#define BALANCING_ENABLED` in `Core/Inc/balancing.h`. Comment it out → voltage reading only; `Balance_Apply()` then writes a single all-clear DCC config on the first pass so a reflash mid-bleed always stops the bleed FETs.

## Architecture

Layering (top to bottom):

- `main.c` — CubeMX init plus a bare-metal **TIM4 update interrupt at 5 Hz** (`MX_TIM4_Init`, no HAL TIM module) that drives `BMS_MeasureTick()` (in `TIM4_IRQHandler`, `stm32f4xx_it.c`): `measureAllVoltages` → `Balance_Apply` every tick (5 Hz), `measureAllTemperatures` every 5th tick (1 Hz). The super-loop itself just prints the once-a-second UART summary and `__WFI`s. Running acquisition in the ISR is safe because every isoSPI wait is a DWT busy-wait, not `HAL_Delay`; SysTick is raised above TIM4 so the HAL tick (and thus the SPI transfer timeouts) keep advancing through the long temperature pass. The 5 Hz cadence is load-bearing: the LTC6811's config watchdog clears DCC after ~2 s of silence, so the periodic `Balance_Apply` re-write is the heartbeat that sustains balancing (and its absence is the fail-safe).
- `measuring.c/.h` — cell-data acquisition ported from the full BMS master: `measureAllVoltages()` (wake → broadcast ADCV → quiet-poll → RDCV) collapses the raw LTC6811 registers into the logical `voltages[][]` array + `g_packVoltage`; `measureAllTemperatures()` steps the two ADG728 I2C muxes through 16 NTC channels into `temperaturesC[][]`. Broadcast reads (strap-agnostic) since there is one slave.
- `balancing.c/.h` — policy layer. Reads `bms_ic[].cells.c_codes[]`, computes a per-cell bleed (DCC) mask, pushes it with `LTC6811_wrcfg`. Exposes `g_bal*` volatile globals meant for debugger Live Expressions.
- `bms_defs.h` — slim stand-in for the full project's `measuring.h`/`CHARGE.h`/`cell_data.h`: `TOTAL_IC=1`, `ONE_IC=1`, `BROADCAST_ALL_SLAVES=17`, `extern cell_asic bms_ic[]` (defined in main.c).
- `LTC6811.c` / `LTC681x.c` — Analog Devices driver, kept as close to the proven original as possible. Command builders take an `ID` parameter: **17 = broadcast**, 0–15 = addressed unicast (`0x80 | ID<<3` in the command word). `LTC681x_pollAdc` is deliberately a fixed 3 ms quiet delay, not a poll loop — polling clocks isoSPI during conversion and was traced as a sense-line noise aggressor in the original project.
- `LT_SPI.c/.h` — HAL shim: `hspi2`, software CS on PB12.

## Hardware facts baked into the code

- **Slave_V1.1 cell mapping**: 10 logical cells; C5 and C6 are shorted in hardware, so logical→register index skips slot 5 (`code_idx = c < 5 ? c : c+1`) and DCC bit 5 is never set. `cells_in_ic()` says even ICs carry 10 cells, odd 9 (full-stack layout; bench ic 0 → 10).
- **External 15 Ω bleed FETs** → no adjacent-cell restriction; all qualifying DCC bits set at once. ~280 mA bleed per cell near full.
- **Parallel-addressed LTC6811-2**, NOT a daisy chain: a broadcast WRCFG sends one register group to every IC. Broadcast works for **writes/commands only** (WRCFG/ADCV/WRCOMM); the chip does **not answer broadcast READ commands** — RDCV/RDAUX/RDCFG must be addressed unicast or the bus idles 0xFF (c_codes read 65535). The bench module is strapped to **address 5** (A0..A3 = 1,0,1,0); `ltc_link_probe()` (main.c) re-discovers the strap address at every boot via an RDCFG sweep and stores it in `g_slaveAddr`, which all reads use. Probe results: `g_probePecOkMask` (bit N = address N answered), `g_probeRx[][]` (raw echo). Driver read functions parse into the **positional** slot (`ic[loop index]`), never `ic[address]` — the full project's `ic[ID]` convention indexes out of bounds when the strap address exceeds the array length.
- **Plausibility band** (2.50–4.50 V): readings outside it are excluded from pack min/max and never bled — a corrupted sample must not drive the policy.
- **SPI**: LTC6820 link runs at ~656 kHz. CubeMX generates SPI2 at 21 MHz; the `USER CODE SPI2_Init 2` block overrides the prescaler and re-inits. Don't "fix" the prescaler in the .ioc without keeping the link ≤ ~1 MHz.
- Wiring: SCK PB10, MOSI PC1, MISO PC2, CS PB12. No UART reporting — all observability is via debugger Live Expressions (`voltages[][]`, `g_packVoltage`, `temperaturesC[][]`, `g_bal*`, `g_probe*`, `g_slaveAddr`). USART2 is still initialized but unused.

## Bench verification

Flash, then watch in Live Expressions: `bms_ic[0].cells.c_codes[]` (plausible = 25000–45000, unit 100 µV), `g_balDccMask[0]`, `g_balCellCount`, `g_balMinV/MaxV/DeltaMv/FloorV/TargetMv`. Halting the debugger >2 s must clear DCC on the chip (watchdog) — that's the expected fail-safe, not a bug.
