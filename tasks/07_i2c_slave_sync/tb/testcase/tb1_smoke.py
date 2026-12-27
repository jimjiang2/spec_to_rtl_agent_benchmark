"""tb1_smoke: Reset Hi-Z & zeroed regs, 1MHz single W/Sr-R, 3MHz burst W/R, wrong 7-bit ID NACK."""

import cocotb
from cocotb.triggers import Timer
from common.tb_utils import safe_int
from i2c_sync_bfm import SLAVE_ID, setup_sync_slave


@cocotb.test()
async def test_reset_hiz_and_zero_regs(dut):
    """Verify slave releases SDA (Hi-Z) after reset and registers read 0."""
    m = await setup_sync_slave(dut, freq_key="1MHz")
    assert safe_int(dut.slave_sda_oen) == 1, "slave_sda_oen must be 1 (Hi-Z) after reset"
    got = await m.read_regs_sr(SLAVE_ID, 0x00, 8)
    assert got == [0] * 8, f"Expected zeroed regs after reset, got {got}"
    await Timer(5_000, units="ps")


@cocotb.test()
async def test_1mhz_single_write_and_sr_read(dut):
    """Single-byte write and Repeated-START readback at 1 MHz SCL under 36 MHz clk."""
    m = await setup_sync_slave(dut, freq_key="1MHz")
    assert await m.write_regs(SLAVE_ID, 0x10, [0xA5])
    assert await m.write_regs(SLAVE_ID, 0x11, [0x5A])
    assert await m.read_regs_sr(SLAVE_ID, 0x10, 1) == [0xA5]
    assert await m.read_regs_sr(SLAVE_ID, 0x11, 1) == [0x5A]
    await Timer(5_000, units="ps")


@cocotb.test()
async def test_3mhz_burst_auto_inc(dut):
    """8-byte auto-increment burst write & read at maximum 3 MHz SCL under 36 MHz clk."""
    m = await setup_sync_slave(dut, freq_key="3MHz")
    payload = [0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0]
    assert await m.write_regs(SLAVE_ID, 0x20, payload)
    got = await m.read_regs_sr(SLAVE_ID, 0x20, 8)
    assert got == payload, f"3 MHz burst mismatch: got={got}, exp={payload}"
    await Timer(5_000, units="ps")


@cocotb.test()
async def test_wrong_slave_id_nack(dut):
    """Non-matching 7-bit IDs must be NACKed at 3 MHz SCL."""
    m = await setup_sync_slave(dut, freq_key="3MHz")
    for bad_id in (0x00, 0x28, 0x51, 0x7F):
        ack = await m.write_regs(bad_id, 0x00, [0xFF])
        assert not ack, f"Slave unexpectedly ACKed wrong ID 0x{bad_id:02X}"
        assert safe_int(dut.slave_sda_oen) == 1
    await Timer(5_000, units="ps")
