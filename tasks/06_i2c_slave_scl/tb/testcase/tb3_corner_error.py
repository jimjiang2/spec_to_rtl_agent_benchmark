"""tb3_corner_error: Address wrap 0xFF->0x00, pointer-only set, wrong-ID isolation, async reset."""

import cocotb
from cocotb.triggers import Timer
from common.tb_utils import safe_int
from i2c_master_bfm import SLAVE_ID, reset_slave


@cocotb.test()
async def test_address_wrap_0xff_to_0x00(dut):
    """Burst write & burst read wrapping across 0xFE -> 0xFF -> 0x00 -> 0x01."""
    m = await reset_slave(dut)
    vals = [0xE1, 0xE2, 0xE3, 0xE4, 0xE5]
    assert await m.write_regs(SLAVE_ID, 0xFE, vals)
    assert await m.read_regs_sr(SLAVE_ID, 0xFE, 5) == vals
    assert await m.read_regs_sr(SLAVE_ID, 0x00, 3) == vals[2:]


@cocotb.test()
async def test_pointer_only_write_does_not_overwrite_mem(dut):
    """Write with 0 data bytes sets reg_ptr without modifying memory contents."""
    m = await reset_slave(dut)
    assert await m.write_regs(SLAVE_ID, 0x30, [0x77, 0x88])
    assert await m.write_regs(SLAVE_ID, 0x30, [])
    assert await m.read_regs_current(SLAVE_ID, 2) == [0x77, 0x88]


@cocotb.test()
async def test_other_slave_traffic_preserves_reg_ptr(dut):
    """Traffic addressed to other 7-bit IDs must not corrupt reg_ptr or register contents."""
    m = await reset_slave(dut)
    assert await m.write_regs(SLAVE_ID, 0x50, [0x1A, 0x2B, 0x3C])
    assert await m.write_regs(SLAVE_ID, 0x50, [])  # reg_ptr = 0x50

    # Send full traffic (address + bytes + Sr) to wrong slave ID 0x33
    await m.start()
    assert not await m.write_byte((0x33 << 1) | 0)
    await m.write_byte(0xAA)
    await m.write_byte(0xBB)
    await m.stop()

    # Current-address read on SLAVE_ID must still start cleanly at 0x50!
    assert await m.read_regs_current(SLAVE_ID, 3) == [0x1A, 0x2B, 0x3C]


@cocotb.test()
async def test_async_reset_mid_transaction_recovery(dut):
    """Assert async rst_n mid-transaction; verify Hi-Z release, cleared regs, and clean recovery."""
    m = await reset_slave(dut)
    assert await m.write_regs(SLAVE_ID, 0x10, [0xCA, 0xFE])

    # Start a transaction and reset mid-byte
    await m.start()
    assert await m.write_byte((SLAVE_ID << 1) | 0)
    dut.rst_n.value = 0
    await Timer(50, units="ns")
    assert safe_int(dut.slave_sda_oen) == 1, "slave_sda_oen must release on async reset"
    m.init_idle()
    await Timer(100, units="ns")
    dut.rst_n.value = 1
    await Timer(100, units="ns")

    assert await m.read_regs_sr(SLAVE_ID, 0x10, 2) == [0x00, 0x00]
    assert await m.write_regs(SLAVE_ID, 0x10, [0x99, 0x88])
    assert await m.read_regs_sr(SLAVE_ID, 0x10, 2) == [0x99, 0x88]
