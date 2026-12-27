"""tb1_smoke: Reset Hi-Z bus & CSR defaults, CSR R/W, 7-bit W/R, basic SMBus PEC write & read."""

import cocotb
from common.tb_utils import safe_int
from i2c_bus_bfm import (
    CTRL_ENABLE,
    INT_DONE,
    INT_PEC_ERR,
    I2CSlaveModel,
    I2CTestbench,
    REG_CMD,
    REG_CTRL,
    REG_INT_EN,
    REG_INT_STAT,
    REG_PEC_VAL,
    REG_PRESCALE,
    REG_RX_DATA,
    REG_STATUS,
    REG_STRETCH_TO,
    REG_TX_DATA,
    STAT_RX_EMPTY,
    STAT_TX_EMPTY,
    crc8_smbus,
    make_cmd,
)


@cocotb.test()
async def test_reset_hiz_and_defaults(dut):
    """Verify reset releases SCL/SDA to Hi-Z and sets CSR defaults."""
    tb = I2CTestbench(dut)
    await tb.reset()
    assert safe_int(dut.scl_oen) == 1
    assert safe_int(dut.sda_oen) == 1
    assert safe_int(dut.irq) == 0
    assert await tb.apb_read(REG_CTRL) == 0
    assert await tb.apb_read(REG_PRESCALE) == 3
    assert await tb.apb_read(REG_STRETCH_TO) == 0x400
    st = await tb.apb_read(REG_STATUS)
    assert (st & (STAT_TX_EMPTY | STAT_RX_EMPTY)) == (STAT_TX_EMPTY | STAT_RX_EMPTY)
    assert await tb.apb_read(REG_INT_STAT) == 0


@cocotb.test()
async def test_csr_read_write_and_strobes(dut):
    """Verify RW registers, pstrb partial byte writes, and unmapped reads."""
    tb = I2CTestbench(dut)
    await tb.reset()
    await tb.apb_write(REG_PRESCALE, 0x0007)
    assert await tb.apb_read(REG_PRESCALE) == 0x0007
    await tb.apb_write(REG_STRETCH_TO, 0x0123)
    assert await tb.apb_read(REG_STRETCH_TO) == 0x0123
    await tb.apb_write(REG_STRETCH_TO, 0xFF55, strb=0x1)
    assert await tb.apb_read(REG_STRETCH_TO) == 0x0155
    await tb.apb_write(REG_INT_EN, 0x3F)
    assert await tb.apb_read(REG_INT_EN) == 0x3F
    assert await tb.apb_read(0xE0) == 0


@cocotb.test()
async def test_7bit_single_byte_write_and_read(dut):
    """Basic 7-bit single-byte write and read."""
    tb = I2CTestbench(dut)
    slv = tb.add_slave(I2CSlaveModel(0x50))
    await tb.reset()
    await tb.apb_write(REG_PRESCALE, 2)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)

    await tb.apb_write(REG_TX_DATA, 0xA7)
    await tb.apb_write(REG_CMD, make_cmd(0x50, length=1, rw=0, gen_stop=1))
    ist = await tb.wait_idle()
    assert ist == INT_DONE
    assert slv.rx_log == [0xA7]

    slv.tx_queue = [0x3C]
    await tb.apb_write(REG_INT_STAT, 0x3F)
    await tb.apb_write(REG_CMD, make_cmd(0x50, length=1, rw=1, gen_stop=1))
    ist = await tb.wait_idle()
    assert ist == INT_DONE
    assert await tb.apb_read(REG_RX_DATA) == 0x3C


@cocotb.test()
async def test_basic_smbus_pec_write_and_read(dut):
    """Verify hardware SMBus PEC CRC-8 auto-append on Write and auto-verify on Read."""
    tb = I2CTestbench(dut)
    slv = tb.add_slave(I2CSlaveModel(0x48))
    slv.pec_mode = True
    await tb.reset()
    await tb.apb_write(REG_PRESCALE, 2)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)

    # Write 2 bytes with PEC_EN=1 -> slave receives [0x12, 0x34, CRC8(0x90, 0x12, 0x34)]
    await tb.apb_write(REG_TX_DATA, 0x12)
    await tb.apb_write(REG_TX_DATA, 0x34)
    await tb.apb_write(REG_CMD, make_cmd(0x48, length=2, rw=0, gen_stop=1, pec_en=1))
    ist = await tb.wait_idle()
    assert ist == INT_DONE
    exp_pec = crc8_smbus([(0x48 << 1) | 0, 0x12, 0x34])
    assert slv.rx_log == [0x12, 0x34, exp_pec], f"PEC write mismatch: got {slv.rx_log}, exp_pec=0x{exp_pec:02X}"
    assert await tb.apb_read(REG_PEC_VAL) == exp_pec

    # Read 2 bytes with PEC_EN=1 -> valid PEC, no PEC_ERR, RX FIFO has ONLY 2 payload bytes!
    slv.tx_queue = [0xDE, 0xAD]
    await tb.apb_write(REG_INT_STAT, 0x3F)
    await tb.apb_write(REG_CMD, make_cmd(0x48, length=2, rw=1, gen_stop=1, pec_en=1))
    ist = await tb.wait_idle()
    assert ist == INT_DONE and not (ist & INT_PEC_ERR)
    assert [await tb.apb_read(REG_RX_DATA), await tb.apb_read(REG_RX_DATA)] == [0xDE, 0xAD]
    assert (await tb.apb_read(REG_STATUS)) & STAT_RX_EMPTY, "PEC byte must NOT be pushed into RX FIFO!"
