![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# ISCPE-10: In-Situ Self-Configuring Protocol Engine (`1x1` Sky130 ASIC)

**ISCPE-10** (`tt_um_lurayd_iscpe`) is an ultra-compact (`~7,520 um^2` cell area, `1x1` Tiny Tapeout Sky130 tile), **CPU-less and SRAM-less** hardware serial protocol inference, decoding, mimicry, transponder, and fault-injection ASIC running at 50 MHz.

- **Full Datasheet & Register Map:** [docs/info.md](docs/info.md)
- **RTL Implementation:** [src/project.v](src/project.v)
- **Cocotb Verification Suite:** [test/test.py](test/test.py)
