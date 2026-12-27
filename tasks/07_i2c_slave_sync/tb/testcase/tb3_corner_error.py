"""tb3_corner_error: 3MHz address wrap, async clk/scl phase sweep, wrong-ID isolation, mid-xfer reset."""

import cocotb
from cocotb.triggers import Timer
from common.tb_utils import safe_int
from i2c_sync_bfm import SLAVE_ID, setup_sync_slave


@cocotb.test()
async def test_3mhz_address_wrap_0xff_to_0x00(dut):
    """Burst write & read wrapping across 0xFE -> 0xFF -> 0x00 -> 0x01 at 3 MHz SCL."""
    m = await setup_sync_slave(dut, freq_key="3MHz")
    vals = [0xE1, 0xE2, 0xE3, 0xE4, 0xE5]
    assert await m.write_regs(SLAVE_ID, 0xFE, vals)
    assert await m.read_regs_sr(SLAVE_ID, 0xFE, 5) == vals
    assert await m.read_regs_sr(SLAVE_ID, 0x00, 3) == vals[2:]
    await Timer(5_000, units="ps")


@cocotb.test()
async def test_3mhz_async_phase_offset_sweep(dut):
    """Sweep 10 sub-cycle phase offsets (0..27ns) between 36 MHz clk and 3 MHz SCL."""
    m = await setup_sync_slave(dut, freq_key="3MHz")
    for k in range(10):
        # Shift phase by 3.1 ns per iteration across full 27.78 ns clk period
        await Timer(3_100, units="ps")
        base = (k * 8) & 0xFF
        vals = [(0x50 + k * 7 + i) & 0xFF for i in range(4)]
        assert await m.write_regs(SLAVE_ID, base, vals), f"Phase offset {k} write failed"
        got = await m.read_regs_sr(SLAVE_ID, base, 4)
        assert got == vals, f"Phase offset {k} read mismatch: got={got}, exp={vals}"
    await Timer(5_000, units="ps")


@cocotb.test()
async def test_wrong_id_preserves_reg_ptr(dut):
    """Traffic to non-matching 7-bit ID must not alter reg_ptr or memory."""
    m = await setup_sync_slave(dut, freq_key="3MHz")
    assert await m.write_regs(SLAVE_ID, 0x50, [0x1A, 0x2B, 0x3C])
    assert await m.write_regs(SLAVE_ID, 0x50, [])

    await m.start()
    assert not await m.write_byte((0x33 << 1) | 0)
    await m.write_byte(0xAA)
    await m.write_byte(0xBB)
    await m.stop()

    assert await m.read_regs_current(SLAVE_ID, 3) == [0x1A, 0x2B, 0x3C]
    await Timer(5_000, units="ps")


@cocotb.test()
async def test_async_reset_mid_transaction_recovery(dut):
    """Assert async reset mid-3MHz transfer; verify Hi-Z release, zeroed regs, and clean recovery."""
    m = await setup_sync_slave(dut, freq_key="3MHz")
    assert await m.write_regs(SLAVE_ID, 0x10, [0xCA, 0xFE])

    await m.start()
    assert await m.write_byte((SLAVE_ID << 1) | 0)
    dut.rst_n.value = 0
    await Timer(60_000, units="ps")
    assert safe_int(dut.slave_sda_oen) == 1, "slave_sda_oen must release on async reset"
    m.init_idle()
    await Timer(150_000, units="ps")
    dut.rst_n.value = 1
    await Timer(150_000, units="ps")

    assert await m.read_regs_sr(SLAVE_ID, 0x10, 2) == [0x00, 0x00]
    assert await m.write_regs(SLAVE_ID, 0x10, [0x99, 0x88])
    assert await m.read_regs_sr(SLAVE_ID, 0x10, 2) == [0x99, 0x88]
    await Timer(5_000, units="ps")
