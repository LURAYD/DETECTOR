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
    await host_cmd_write(dut, 0x0, reg_idx & 0x3, wire_d=wire_d, wire_a=wire_a)
    await ClockCycles(dut.clk, 2)
    return int(dut.uo_out.value)


async def send_nrz_10b(dut, pay: int, tbit: int, glitch: bool = False, wire_a: int = 1):
    # 10-bit frame: [0(start), pay[7:0], 1(stop)] => static_mask = 0x201
    frm = (1 << 9) | ((pay & 0xFF) << 1) | 0
    for b in range(10):
        bit_val = (frm >> b) & 1
        for c in range(tbit):
            drv = (bit_val ^ 1) if (glitch and b == 3 and c in (5, 6)) else bit_val
            dut.uio_in.value = pack_uio(drv, wire_a)
            await ClockCycles(dut.clk, 1)
    dut.uio_in.value = pack_uio(1, wire_a)


async def send_pwm_10b(dut, pay: int):
    # 10-bit PWM frame (idle=0): [2-bit static hdr 0b10, pay[7:0]]
    frm = ((pay & 0xFF) << 2) | 0b10
    for b in range(10):
        th = 30 if ((frm >> b) & 1) else 12
        dut.uio_in.value = pack_uio(1, 1)
        await ClockCycles(dut.clk, th)
        dut.uio_in.value = pack_uio(0, 1)
        await ClockCycles(dut.clk, 44 - th)
    dut.uio_in.value = pack_uio(0, 1)


async def send_sync_10b(dut, pay: int, half_clk: int = 8):
    # 10-bit Synchronous clocked frame (CPOL=0): [2-bit static cmd 0b01, pay[7:0]]
    frm = ((pay & 0xFF) << 2) | 0b01
    for b in range(10):
        bit_val = (frm >> b) & 1
        dut.uio_in.value = pack_uio(bit_val, 0)
        await ClockCycles(dut.clk, half_clk)
        dut.uio_in.value = pack_uio(bit_val, 1)
        await ClockCycles(dut.clk, half_clk)
    dut.uio_in.value = pack_uio(0, 0)


@cocotb.test()
async def test_nrz_learn_match_mimic_autoreply(dut):
    dut._log.info("Test 1: Blind 10b NRZ + EMI Glitches + Learn/Match/Mimic/Fuzz/AutoReply")
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = pack_uio(1, 1)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)

    # Start hardware LEARN: LTYPE_NRZ_RESP (0b10)
    await host_cmd_write(dut, 0x2, 0b0010)
    await ClockCycles(dut.clk, 10)

    # Calibration frame with 2-cycle EMI glitch
    await send_nrz_10b(dut, 0x55, 24, glitch=True)
    await ClockCycles(dut.clk, 150)

    # Frame 1 + responder pulse 50 cycles after frame end
    await send_nrz_10b(dut, 0x00, 24, glitch=True)
    await ClockCycles(dut.clk, 50)
    dut.uio_in.value = pack_uio(1, 0)
    await ClockCycles(dut.clk, 20)
    dut.uio_in.value = pack_uio(1, 1)
    await ClockCycles(dut.clk, 80)

    for p in (0xFF, 0xA5, 0x5A):
        await send_nrz_10b(dut, p, 24, glitch=(p == 0xA5))
        await ClockCycles(dut.clk, 150)

    assert (int(dut.uio_out.value) >> 4) & 1 == 1  # LEARN_DONE

    cfg = await read_reg(dut, 1)
    t_bit = await read_reg(dut, 2)
    mask_lo = await read_reg(dut, 3)

    assert ((cfg >> 2) & 0xF) == 10
    assert 23 <= t_bit <= 25
    assert mask_lo == 0x01

    # Switch to RX_MATCH (+4% baud drift + EMI glitch) and read payload on reg 0
    await host_cmd_write(dut, 0x0, 0)
    await host_cmd_write(dut, 0x3, 0b0100)
    await send_nrz_10b(dut, 0xC3, 25, glitch=True)
    await ClockCycles(dut.clk, 40)

    assert (int(dut.uio_out.value) >> 5) & 1 == 1  # RX_VALID
    assert int(dut.uo_out.value) == 0xC3

    # Switch to TX_MIMIC and synthesize payload 0x69
    await host_cmd_write(dut, 0x4, 0b0000)
    await host_data_write(dut, 0x69)

    for _ in range(80):
        if (int(dut.uio_oe.value) & 1) == 1 and (int(dut.uio_out.value) & 1) == 0:
            break
        await ClockCycles(dut.clk, 1)

    await ClockCycles(dut.clk, 12)
    captured = 0
    for i in range(10):
        if int(dut.uio_out.value) & 1:
            captured |= 1 << i
        if i < 9:
            await ClockCycles(dut.clk, t_bit)
    await ClockCycles(dut.clk, 40)
    assert captured == ((1 << 9) | (0x69 << 1) | 0)

    # Inject bit-flip FUZZ on bit 2
    await host_cmd_write(dut, 0x6, 2)
    await host_data_write(dut, 0x69)
    for _ in range(80):
        if (int(dut.uio_oe.value) & 1) == 1 and (int(dut.uio_out.value) & 1) == 0:
            break
        await ClockCycles(dut.clk, 1)
    await ClockCycles(dut.clk, 12)
    fuzzed = 0
    for i in range(10):
        if int(dut.uio_out.value) & 1:
            fuzzed |= 1 << i
        if i < 9:
            await ClockCycles(dut.clk, t_bit)
    await ClockCycles(dut.clk, 40)
    await host_cmd_write(dut, 0x8, 0)  # FUZZ OFF
    assert fuzzed == (((1 << 9) | (0x69 << 1) | 0) ^ (1 << 2))

    # Autonomous hardware transponder (AUTO_REPLY)
    await host_cmd_write(dut, 0x5, 0b0000)
    await host_data_write(dut, 0xE7)
    await send_nrz_10b(dut, 0x12, 24, glitch=False)

    for _ in range(220):
        if (int(dut.uio_oe.value) & 1) == 1 and (int(dut.uio_out.value) & 1) == 0:
            break
        await ClockCycles(dut.clk, 1)

    await ClockCycles(dut.clk, 12)
    reply = 0
    for i in range(10):
        if int(dut.uio_out.value) & 1:
            reply |= 1 << i
        if i < 9:
            await ClockCycles(dut.clk, t_bit)
    await ClockCycles(dut.clk, 60)
    assert reply == ((1 << 9) | (0xE7 << 1) | 0)


@cocotb.test()
async def test_pwm_and_sync_modes(dut):
    dut._log.info("Test 2: Blind 10b PWM & 10b Synchronous Clocked Bus Inference")
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = pack_uio(0, 1)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)

    # 1. Learn 10-bit PWM protocol
    await host_cmd_write(dut, 0x2, 0b0001, wire_d=0, wire_a=1)
    await ClockCycles(dut.clk, 20)
    for p in (0x55, 0x00, 0xFF, 0xA5, 0x5A):
        await send_pwm_10b(dut, p)
        await ClockCycles(dut.clk, 150)

    cfg = await read_reg(dut, 1, wire_d=0, wire_a=1)
    assert ((cfg >> 2) & 0xF) == 10

    await host_cmd_write(dut, 0x0, 0, wire_d=0, wire_a=1)
    await host_cmd_write(dut, 0x3, 0b0000, wire_d=0, wire_a=1)
    await send_pwm_10b(dut, 0xB4)
    await ClockCycles(dut.clk, 40)
    assert int(dut.uo_out.value) == 0xB4

    # 2. Learn 10-bit Synchronous Clocked protocol (CPOL=0)
    dut.uio_in.value = pack_uio(0, 0)
    await ClockCycles(dut.clk, 20)
    await host_cmd_write(dut, 0x2, 0b0011, wire_d=0, wire_a=0)
    await ClockCycles(dut.clk, 20)
    for p in (0x00, 0xFF, 0xAA, 0x55):
        await send_sync_10b(dut, p, half_clk=8)
        await ClockCycles(dut.clk, 100)

    await host_cmd_write(dut, 0x0, 0, wire_d=0, wire_a=0)
    await host_cmd_write(dut, 0x3, 0b0000, wire_d=0, wire_a=0)
    await send_sync_10b(dut, 0xD9, half_clk=8)
    await ClockCycles(dut.clk, 20)
    assert int(dut.uo_out.value) == 0xD9
