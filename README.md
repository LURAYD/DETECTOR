![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# ISCPE-16: In-Situ Self-Configuring Protocol Engine (`1x1` Sky130 ASIC)

**ISCPE-16** (`tt_um_lurayd_iscpe`) is an ultra-compact (`161 x 111.5 um`, `1x1` Tiny Tapeout Sky130 tile), **CPU-less and SRAM-less** hardware serial protocol inference, decoding, mimicry, transponder, and fault-injection ASIC running at 50 MHz.

- **Full Datasheet & Register Map:** [docs/info.md](docs/info.md)
- **RTL Implementation:** [src/project.v](src/project.v)
- **Cocotb Verification Suite:** [test/test.py](test/test.py)

## Key Architectural Highlights

1. **Hardware In-Situ Structural Inference (`LEARN`):**
   - Rejects `< 3`-cycle EMI glitches via symmetric 3-FF hysteresis filters on `WIRE_DATA` (`uio[0]`) and `WIRE_AUX` (`uio[1]`).
   - Auto-ranges a 4-decade prescaler (`/1`, `/4`, `/16`, `/64`) and infers timing without hardware dividers across **Async NRZ**, **Async PWM** (`T0H`/`T1H`/`T_slot`), **Stimulus-Response Latency (`RESP_DELAY`)**, and **Synchronous Clocked (`SCLK + MOSI`)** buses.
   - Separates invariant framing/header/stop bits from variable payload bits in-situ (`STATIC_MASK = ~(ACC_AND ^ ACC_OR)`, `STATIC_VAL = ACC_AND`) with zero mask-copy flip-flops.
2. **Single-Cycle Self-Reconfiguration:**
   - **`RX_MATCH`:** Edge-resynchronized live validation + bit-serial variable payload extraction onto `uo_out[7:0]`.
   - **`TX_MIMIC`:** Double-buffered zero-gap waveform synthesis (NRZ, PWM, Open-Drain, or Master `SCLK+MOSI`).
   - **`AUTO_REPLY`:** Autonomous hardware transponder replying `RESP_DELAY` ticks after a valid incoming frame with zero MCU intervention.
   - **`FUZZ`:** Cycle-accurate bit-flip or `+25%` pulse-stretch fault injection on any bit `0..15`.
