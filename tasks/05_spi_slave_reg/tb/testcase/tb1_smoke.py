"""tb1_smoke: Reset zeroed regs, Mode 0 N=1 single R/W, multi-word burst R/W, NOP opcode ignored."""

import cocotb
from common.tb_utils import safe_int
from spi_master_bfm import reset_all


@cocotb.test()
async def test_reset_zeroed_regs(dut):
    """Verify MISO idles low and registers read 0 after async reset."""
    masters = await reset_all(dut)
    assert safe_int(dut.m0_n1_miso) == 0
    got = await masters["m0_n1"].read_burst(0x00, 8)
    assert got == [0] * 8, f"Expected all zeros after reset, got {got}"


@cocotb.test()
async def test_mode0_n1_single_rw(dut):
    """Single-byte write and readback on Mode 0, N_BYTES=1."""
    masters = await reset_all(dut)
    m = masters["m0_n1"]
    await m.write_burst(0x10, [0xA5])
    await m.write_burst(0x11, [0x3C])
    assert await m.read_burst(0x10, 1) == [0xA5]
    assert await m.read_burst(0x11, 1) == [0x3C]
    assert await m.read_burst(0x12, 1) == [0x00]


@cocotb.test()
async def test_mode0_n1_auto_inc_burst(dut):
    """Write 8 consecutive bytes with auto-increment, then read them back in one burst."""
    masters = await reset_all(dut)
    m = masters["m0_n1"]
    payload = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88]
    await m.write_burst(0x20, payload)
    got = await m.read_burst(0x20, 8)
    assert got == payload, f"Burst mismatch: got={got}, exp={payload}"


@cocotb.test()
async def test_invalid_nop_opcode_ignored(dut):
    """Verify non-0x00/0x01 opcodes neither corrupt registers nor drive non-zero MISO."""
    masters = await reset_all(dut)
    m = masters["m0_n1"]
    await m.write_burst(0x30, [0x5A, 0xC3])
    # Send bogus opcode 0x55 with overwrite payload
    rx = await m.write_burst(0x30, [0xFF, 0xEE], op=0x55)
    assert all(b == 0 for b in rx), "MISO must remain 0 during invalid opcode"
    assert await m.read_burst(0x30, 2) == [0x5A, 0xC3], "Invalid opcode corrupted register bank"
