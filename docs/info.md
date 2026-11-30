<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

--->

## How it works

The **In-Situ Self-Configuring Protocol Engine (ISCPE-16)** is a CPU-less, SRAM-less hardware serial protocol inference, decoding, mimicry, and fault-injection ASIC core packed into a single `1x1` Sky130 tile (`~190` flip-flops, zero dividers, 50 MHz single-clock synchronous design).

Conventional protocol bridges and reverse-engineering tools capture raw signal timestamps into RAM and rely on an external CPU to infer framing and bit timing in software. Instead, **ISCPE-16** performs **in-situ structural inference directly in hardware registers** and reconfigures its own spatial transceiver datapath in a single clock cycle:

1. **Hysteresis EMI Deglitching & 4-Decade Auto-Prescaling:**
   - Both protocol wires (`WIRE_DATA` on `uio[0]` and `WIRE_AUX` on `uio[1]`) pass through 2-FF synchronizers followed by symmetric 3-sample hysteresis filters (`000` -> `0`, `111` -> `1`), rejecting 1- and 2-cycle EMI spikes without distorting valid pulse widths.
   - During calibration (`MODE_LEARN_CAL`), an 8-bit timing engine automatically scales a 2-bit prescaler (`/1`, `/4`, `/16`, `/64`), covering bit rates from ~3 kbps up to 12.5 Mbps at 50 MHz.

2. **Four Physical Hardware `LEARN` Modes (`CMD_START_LEARN`):**
   - **Async NRZ (`00`):** Tracks minimum bit pulse period `T_BIT` with shift-add smoothing, detects idle polarity, resynchronizes phase on mid-frame edges, and trims trailing idle bits to infer exact frame length (`1..16` bits).
   - **Async PWM (`01`):** Infers short pulse width (`T_SPLIT0`), long pulse width (`T_SPLIT1`), and slot period (`T_BIT`) for duty-cycle coded buses (such as WS2812 or 1-Wire), computing decision threshold `(T_SPLIT0 + T_SPLIT1) >> 1`.
   - **Stimulus-Response Pair (`10`):** Simultaneously learns primary NRZ framing on `WIRE_DATA` and responder turnaround latency (`RESP_DELAY`) on `WIRE_AUX`.
   - **Synchronous Clocked Bus (`11`):** Captures `CPOL` and `SCLK` period on `WIRE_AUX` while sampling `WIRE_DATA` (`MOSI`) to infer frame width and command masks on unknown SPI-like buses.

3. **In-Situ Bitwise Invariant Separation (Zero Extra Mask Registers):**
   - Across `4`, `8`, `12`, or `16` observed frames, two 16-bit registers accumulate bitwise invariants: `ACC_AND <= ACC_AND & FRAME` and `ACC_OR <= ACC_OR | FRAME`.
   - Fixed framing/header/stop bits vs. variable payload bits are derived combinationally with zero copy overhead:
     - `STATIC_MASK = ~(ACC_AND ^ ACC_OR)` (`1` = invariant header/framing bit, `0` = variable payload bit)
     - `STATIC_VAL  = ACC_AND`

4. **Single-Cycle Self-Reconfiguration (`RX_MATCH`, `TX_MIMIC`, `AUTO_REPLY`, `FUZZ`):**
   - **`RX_MATCH`:** Validates incoming static bits against `STATIC_VAL` (with programmable `0..3` bit error tolerance `ERR_TOL`), resynchronizes on data edges, and compacts variable payload bits on-the-fly onto `uo_out[7:0]`, asserting `RX_VALID` (`uio[5]`) or `ERR_FLAG` (`uio[6]`).
   - **`TX_MIMIC`:** Synthesizes valid NRZ, PWM, Open-Drain, or Master `SCLK+MOSI` frames by merging host payload bytes (`ui_in[7:0]`) into variable bit slots while inserting learned static bits automatically. An 8-bit shadow buffer (`TX_READY` on `uio[7]`) chains back-to-back frames with **zero dead clock cycles**.
   - **`AUTO_REPLY`:** Autonomous hardware transponder—listens in `RX_MATCH`, waits `RESP_DELAY` ticks upon valid frame match, and transmits a mimic response frame with safe bus-turnaround blanking and zero MCU intervention.
   - **`FUZZ`:** Injects deterministic bit-flip (`CMD_FUZZ_BIT`) or `+25%` pulse-stretch (`CMD_FUZZ_TIME`) faults on any selected bit index `0..15` for hardware robustness testing.

### Host Command & Register Interface

A rising edge on `HOST_WR` (`uio[2]`) latches `ui_in[7:0]`. When `HOST_CMD` (`uio[3]`) is `1`, `ui_in[7:4]` selects the command opcode and `ui_in[3:0]` provides the immediate argument:

| `ui_in[7:4]` | Command | `ui_in[3:0]` Argument |
| :--- | :--- | :--- |
| `0x0` | `CMD_SEL_REG` | `reg_sel[3:0]` readout mux on `uo_out[7:0]` |
| `0x1` | `CMD_SET_IDLE` | Enter `MODE_IDLE` and set `reg_sel[3:0]` for manual config |
| `0x2` | `CMD_START_LEARN` | `[3:2]` = `00:4, 01:8, 10:12, 11:16` frames; `[1:0]` = `00:NRZ, 01:PWM, 10:NRZ+RESP, 11:SYNC` |
| `0x3` | `CMD_MODE_RX_MATCH` | `[2]` = `auto_resync`, `[1:0]` = `err_tol` (`0..3`) |
| `0x4` | `CMD_MODE_TX_MIMIC` | `[1]` = `drive_aux_clk`, `[0]` = `open_drain` |
| `0x5` | `CMD_MODE_AUTO_REP` | `[2:1]` = `err_tol`, `[0]` = `open_drain` |
| `0x6` | `CMD_FUZZ_BIT` | `fuzz_bit[3:0]` (`0..15` bit-invert fault) |
| `0x7` | `CMD_FUZZ_TIME` | `fuzz_bit[3:0]` (`0..15` `+25%` timing-stretch fault) |
| `0x8` | `CMD_FUZZ_OFF` | Disable fault injection |

When `HOST_CMD` (`uio[3]`) is `0`, `HOST_WR` pushes a TX payload byte into the streaming shadow buffer (or writes internal register `reg_sel` when in `MODE_IDLE`):

| `reg_sel` | `uo_out[7:0]` Readback / `MODE_IDLE` Write |
| :--- | :--- |
| `0` | Extracted 8-bit `RX_PAYLOAD` |
| `1` | `STATUS`: `{tx_ready, err_flag, rx_valid, learn_done, pwm_mode, sync_mode, idle_lvl, in_frame}` |
| `2` | `T_BIT[7:0]` (bit or slot period in prescaled ticks) |
| `3` | `{presc[1:0], pwm_mode, learned_len[4:0]}` |
| `4` | `T_SPLIT0[7:0]` (NRZ sample point or PWM short pulse width) |
| `5` | `T_SPLIT1[7:0]` (PWM long pulse width) |
| `6` / `7` | `STATIC_MASK[7:0]` / `STATIC_MASK[15:8]` (write `ACC_AND` in `MODE_IDLE`) |
| `8` / `9` | `STATIC_VAL[7:0]` / `STATIC_VAL[15:8]` (write `ACC_OR` in `MODE_IDLE`) |
| `10` | `RESP_DELAY[7:0]` |
| `11` | Active shifter byte (write `{6'b0, sync_mode, idle_lvl}` in `MODE_IDLE`) |

## How to test

1. **Autonomous Learning & Decoding:**
   - Connect an unknown UART, proprietary sensor, PWM line, or SPI-like bus to `WIRE_DATA` (`uio[0]`) (and `SCLK` or responder wire to `WIRE_AUX` `uio[1]` if applicable).
   - Drive `HOST_CMD=1` (`uio[3]=1`), `ui_in=0x20` (Async NRZ, 4 frames), and pulse `HOST_WR` (`uio[2]`).
   - Send 5+ frames on the wire until `LEARN_DONE` (`uio[4]`) asserts high.
   - Optionally inspect learned `T_BIT`, `FRAME_LEN`, and `STATIC_MASK` on `uo_out[7:0]` using `CMD_SEL_REG` (`ui_in = 0x02..0x09`).
   - Issue `CMD_MODE_RX_MATCH` (`ui_in = 0x34`) and `CMD_SEL_REG` `0` (`ui_in = 0x00`): every matching frame asserts `RX_VALID` (`uio[5]`) and presents the stripped 8-bit variable payload directly on `uo_out[7:0]`.

2. **Zero-Gap Mimicry, Transponder & Fuzzing:**
   - Issue `CMD_MODE_TX_MIMIC` (`ui_in = 0x40`); write payload bytes with `HOST_CMD=0` whenever `TX_READY` (`uio[7]`) is high to synthesize framed packets back-to-back with zero inter-frame gap.
   - Issue `CMD_MODE_AUTO_REP` (`ui_in = 0x50`) to operate as a standalone hardware transponder replying after `RESP_DELAY`.
   - Run the cocotb verification suite in `test/` via `make -B`.

## External hardware

No external hardware is strictly required—the onboard RP2040/RP2350 microcontroller on the Tiny Tapeout demo board can drive and observe all pins directly. For live benchtop demonstrations, connect external 3.3 V logic-level serial devices (UART sensors, WS2812 LED chains, 1-Wire tags, SPI peripherals, or a logic analyzer/oscilloscope; add a 4.7 kOhm pull-up resistor on `uio[0]` when using `open_drain=1`).
