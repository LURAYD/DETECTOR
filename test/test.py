# SPDX-FileCopyrightText: © 2026 Luis Gonzalez
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


def pack_uio(wire_d: int, wire_a: int, host_wr: int = 0, host_cmd: int = 0) -> int:
    return ((host_cmd & 1) << 3) | ((host_wr & 1) << 2) | ((wire_a & 1) << 1) | (wire_d & 1)


async def host_cmd_write(dut, op: int, arg: int, wire_d: int = 1, wire_a: int = 1):
    dut.ui_in.value = ((op & 0xF) << 4) | (arg & 0xF)
    dut.uio_in.value = pack_uio(wire_d, wire_a, host_wr=1, host_cmd=1)
    await ClockCycles(dut.clk, 1)
    dut.uio_in.value = pack_uio(wire_d, wire_a, host_wr=0, host_cmd=0)
    await ClockCycles(dut.clk, 2)


async def host_data_write(dut, val: int, wire_d: int = 1, wire_a: int = 1):
    dut.ui_in.value = val & 0xFF
    dut.uio_in.value = pack_uio(wire_d, wire_a, host_wr=1, host_cmd=0)
    await ClockCycles(dut.clk, 1)
    dut.uio_in.value = pack_uio(wire_d, wire_a, host_wr=0, host_cmd=0)
    await ClockCycles(dut.clk, 2)


async def read_reg(dut, reg_idx: int, wire_d: int = 1, wire_a: int = 1) -> int:
    await host_cmd_write(dut, 0x0, reg_idx, wire_d=wire_d, wire_a=wire_a)
    await ClockCycles(dut.clk, 2)
    return int(dut.uo_out.value)


async def send_prop_nrz(dut, pay: int, tbit: int, glitch: bool = False, wire_a: int = 1):
    # 14-bit frame: [0(start), 3'b101(hdr), pay[7:0], 0(ftr), 1(stop)]
    frm = (1 << 13) | (0 << 12) | ((pay & 0xFF) << 4) | (0b101 << 1) | 0
    for b in range(14):
        bit_val = (frm >> b) & 1
        for c in range(tbit):
            if glitch and b == 4 and c in (7, 8):
                drv = bit_val ^ 1  # 2-cycle EMI spike rejected by 3-FF hysteresis!
            else:
                drv = bit_val
            dut.uio_in.value = pack_uio(drv, wire_a)
            await ClockCycles(dut.clk, 1)
    dut.uio_in.value = pack_uio(1, wire_a)


async def send_pwm_12b(dut, pay: int):
    # 12-bit PWM frame (idle=0): 4-bit static header 0b1101 + 8-bit payload
    frm = ((pay & 0xFF) << 4) | 0b1101
    for b in range(12):
        th = 34 if ((frm >> b) & 1) else 16
        dut.uio_in.value = pack_uio(1, 1)
        await ClockCycles(dut.clk, th)
        dut.uio_in.value = pack_uio(0, 1)
        await ClockCycles(dut.clk, 50 - th)
    dut.uio_in.value = pack_uio(0, 1)


async def send_sync_12b(dut, pay: int, half_clk: int = 10):
    # 12-bit SPI-like clocked frame (CPOL=0, CPHA=0): 4-bit static cmd 0b0110 + 8-bit payload
    frm = ((pay & 0xFF) << 4) | 0b0110
    for b in range(12):
        bit_val = (frm >> b) & 1
        dut.uio_in.value = pack_uio(bit_val, 0)
        await ClockCycles(dut.clk, half_clk)
        dut.uio_in.value = pack_uio(bit_val, 1)  # Rising SCLK samples
        await ClockCycles(dut.clk, half_clk)
    dut.uio_in.value = pack_uio(0, 0)


@cocotb.test()
async def test_nrz_learn_match_mimic_autoreply(dut):
    dut._log.info("Start Test 1: Blind 14b NRZ + EMI Glitches + Learn/Match/Mimic/AutoReply")
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = pack_uio(1, 1)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)

    # Start hardware LEARN: 4 frames, LTYPE_NRZ_RESP (0b10)
    await host_cmd_write(dut, 0x2, 0b0010)
    await ClockCycles(dut.clk, 10)

    # Calibration frame with EMI glitch
    await send_prop_nrz(dut, 0x55, 32, glitch=True)
    await ClockCycles(dut.clk, 200)

    # Frame 1 + secondary responder pulse 90 cycles after frame end
    await send_prop_nrz(dut, 0x00, 32, glitch=True)
    await ClockCycles(dut.clk, 90)
    dut.uio_in.value = pack_uio(1, 0)
    await ClockCycles(dut.clk, 32)
    dut.uio_in.value = pack_uio(1, 1)
    await ClockCycles(dut.clk, 120)

    # Remaining 3 frames covering all 8 variable payload bits
    for p in (0xFF, 0xA5, 0x5A):
        await send_prop_nrz(dut, p, 32, glitch=(p == 0xA5))
        await ClockCycles(dut.clk, 200)

    # Verify LEARN_DONE (uio_out[4])
    assert (int(dut.uio_out.value) >> 4) & 1 == 1

    t_bit = await read_reg(dut, 2)
    cfg = await read_reg(dut, 3)
    mask = ((await read_reg(dut, 7)) << 8) | (await read_reg(dut, 6))
    val = ((await read_reg(dut, 9)) << 8) | (await read_reg(dut, 8))
    resp = await read_reg(dut, 10)

    assert 31 <= t_bit <= 33
    assert (cfg & 0x1F) == 14
    assert (mask & 0x3FFF) == 0x300F
    assert (val & 0x3FFF) == 0x200A
    assert 95 <= resp <= 115

    # Switch to RX_MATCH (+3% baud drift + EMI glitch) and read extracted payload on reg 0
    await host_cmd_write(dut, 0x0, 0)
    await host_cmd_write(dut, 0x3, 0b0100)
    await send_prop_nrz(dut, 0xC3, 33, glitch=True)
    await ClockCycles(dut.clk, 40)

    assert (int(dut.uio_out.value) >> 5) & 1 == 1  # RX_VALID
    assert int(dut.uo_out.value) == 0xC3

    # Switch to TX_MIMIC and synthesize payload 0x69
    await host_cmd_write(dut, 0x4, 0b0000)
    await host_data_write(dut, 0x69)

    # Wait for start bit (uio_out[0] == 0 while uio_oe[0] == 1)
    for _ in range(80):
        if (int(dut.uio_oe.value) & 1) == 1 and (int(dut.uio_out.value) & 1) == 0:
            break
        await ClockCycles(dut.clk, 1)

    await ClockCycles(dut.clk, 16)
    captured = 0
    for i in range(14):
        if int(dut.uio_out.value) & 1:
            captured |= 1 << i
        if i < 13:
            await ClockCycles(dut.clk, t_bit)
    await ClockCycles(dut.clk, 40)
    assert captured == ((1 << 13) | (0 << 12) | (0x69 << 4) | (0b101 << 1) | 0)

    # Autonomous hardware transponder (AUTO_REPLY)
    await host_cmd_write(dut, 0x5, 0b0000)
    await host_data_write(dut, 0xE7)
    await send_prop_nrz(dut, 0x12, 32, glitch=False)

    for _ in range(250):
        if (int(dut.uio_oe.value) & 1) == 1 and (int(dut.uio_out.value) & 1) == 0:
            break
        await ClockCycles(dut.clk, 1)

    await ClockCycles(dut.clk, 16)
    reply = 0
    for i in range(14):
        if int(dut.uio_out.value) & 1:
            reply |= 1 << i
        if i < 13:
            await ClockCycles(dut.clk, t_bit)
    await ClockCycles(dut.clk, 60)
    assert reply == ((1 << 13) | (0 << 12) | (0xE7 << 4) | (0b101 << 1) | 0)


@cocotb.test()
async def test_pwm_and_sync_modes(dut):
    dut._log.info("Start Test 2: Blind 12b PWM & 12b Synchronous Clocked Bus Inference")
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = pack_uio(0, 1)  # PWM idle = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)

    # 1. Learn 12-bit PWM protocol
    await host_cmd_write(dut, 0x2, 0b0001, wire_d=0, wire_a=1)
    await ClockCycles(dut.clk, 20)
    for p in (0x55, 0x00, 0xFF, 0xA5, 0x5A):
        await send_pwm_12b(dut, p)
        await ClockCycles(dut.clk, 200)

    sp0 = await read_reg(dut, 4, wire_d=0, wire_a=1)
    sp1 = await read_reg(dut, 5, wire_d=0, wire_a=1)
    cfg = await read_reg(dut, 3, wire_d=0, wire_a=1)
    assert 15 <= sp0 <= 17
    assert 33 <= sp1 <= 35
    assert (cfg & 0x1F) == 12

    await host_cmd_write(dut, 0x0, 0, wire_d=0, wire_a=1)
    await host_cmd_write(dut, 0x3, 0b0000, wire_d=0, wire_a=1)
    await send_pwm_12b(dut, 0xB4)
    await ClockCycles(dut.clk, 40)
    assert int(dut.uo_out.value) == 0xB4

    # 2. Learn 12-bit Synchronous Clocked protocol (CPOL=0)
    dut.uio_in.value = pack_uio(0, 0)
    await ClockCycles(dut.clk, 20)
    await host_cmd_write(dut, 0x2, 0b0011, wire_d=0, wire_a=0)
    await ClockCycles(dut.clk, 20)
    for p in (0x00, 0xFF, 0xAA, 0x55):
        await send_sync_12b(dut, p, half_clk=10)
        await ClockCycles(dut.clk, 150)

    await host_cmd_write(dut, 0x0, 0, wire_d=0, wire_a=0)
    await host_cmd_write(dut, 0x3, 0b0000, wire_d=0, wire_a=0)
    await send_sync_12b(dut, 0xD9, half_clk=10)
    await ClockCycles(dut.clk, 20)
    assert int(dut.uo_out.value) == 0xD9
