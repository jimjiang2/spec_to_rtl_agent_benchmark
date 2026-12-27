"""tb2_protocol: Bursts, Repeated START with chained SMBus PEC CRC-8, 10-bit W/R, prescalers, PEC_ERR."""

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
    REG_TX_DATA,
    STAT_BUS_HOLD,
    crc8_smbus,
    make_cmd,
)


@cocotb.test()
async def test_multibyte_burst_write_and_read(dut):
    """8-byte full-FIFO burst write and 8-byte read."""
    tb = I2CTestbench(dut)
    slv = tb.add_slave(I2CSlaveModel(0x52))
    await tb.reset()
    await tb.apb_write(REG_PRESCALE, 2)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)

    tx = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88]
    for b in tx:
        await tb.apb_write(REG_TX_DATA, b)
    await tb.apb_write(REG_CMD, make_cmd(0x52, length=8, rw=0, gen_stop=1))
    assert await tb.wait_idle() == INT_DONE
    assert slv.rx_log == tx

    slv.tx_queue = [0x91, 0xA2, 0xB3, 0xC4, 0xD5, 0xE6, 0xF7, 0x08]
    await tb.apb_write(REG_INT_STAT, 0x3F)
    await tb.apb_write(REG_CMD, make_cmd(0x52, length=8, rw=1, gen_stop=1))
    assert await tb.wait_idle() == INT_DONE
    got = [await tb.apb_read(REG_RX_DATA) for _ in range(8)]
    assert got == slv.tx_queue


@cocotb.test()
async def test_repeated_start_chained_smbus_pec(dut):
    """Standard SMBus Read Word with PEC: S | AddrW | Cmd | Sr | AddrR | Data0 | Data1 | PEC | P."""
    tb = I2CTestbench(dut)
    slv = tb.add_slave(I2CSlaveModel(0x2A))
    slv.pec_mode = True
    await tb.reset()
    await tb.apb_write(REG_PRESCALE, 2)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)

    # Phase 1: Write 1-byte register command with GEN_STOP=0 (no PEC appended yet, bus held!)
    await tb.apb_write(REG_TX_DATA, 0x8B)
    await tb.apb_write(REG_CMD, make_cmd(0x2A, length=1, rw=0, gen_stop=0, pec_en=0))
    assert await tb.wait_idle() == INT_DONE
    assert (await tb.apb_read(REG_STATUS)) & STAT_BUS_HOLD
    assert slv.rx_log == [0x8B]

    # Phase 2: Repeated START Read 2 bytes with PEC_EN=1 -> CRC-8 MUST cover [AddrW, 0x8B, AddrR, 0xCA, 0xFE]!
    slv.tx_queue = [0xCA, 0xFE]
    await tb.apb_write(REG_INT_STAT, 0x3F)
    await tb.apb_write(REG_CMD, make_cmd(0x2A, length=2, rw=1, gen_stop=1, pec_en=1))
    ist = await tb.wait_idle()
    assert ist == INT_DONE and not (ist & INT_PEC_ERR), f"Chained Sr SMBus PEC failed: ist=0x{ist:X}"
    assert [await tb.apb_read(REG_RX_DATA), await tb.apb_read(REG_RX_DATA)] == [0xCA, 0xFE]
    exp_crc = crc8_smbus([(0x2A << 1) | 0, 0x8B, (0x2A << 1) | 1, 0xCA, 0xFE])
    assert await tb.apb_read(REG_PEC_VAL) == exp_crc


@cocotb.test()
async def test_10bit_addressing_write_read_and_pec(dut):
    """10-bit addressing write and read (with internal Sr) including PEC CRC-8."""
    tb = I2CTestbench(dut)
    slv = tb.add_slave(I2CSlaveModel(0x2D5, is_10bit=True))
    slv.pec_mode = True
    await tb.reset()
    await tb.apb_write(REG_PRESCALE, 2)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)

    for b in [0x5A, 0xA5, 0x7E]:
        await tb.apb_write(REG_TX_DATA, b)
    await tb.apb_write(REG_CMD, make_cmd(0x2D5, length=3, rw=0, addr_10bit=1, gen_stop=1, pec_en=1))
    assert await tb.wait_idle() == INT_DONE
    exp_pec = crc8_smbus([0xF4, 0xD5, 0x5A, 0xA5, 0x7E])
    assert slv.rx_log == [0x5A, 0xA5, 0x7E, exp_pec]

    slv.tx_queue = [0x19, 0x28, 0x37]
    await tb.apb_write(REG_INT_STAT, 0x3F)
    await tb.apb_write(REG_CMD, make_cmd(0x2D5, length=3, rw=1, addr_10bit=1, gen_stop=1, pec_en=1))
    ist = await tb.wait_idle()
    assert ist == INT_DONE and not (ist & INT_PEC_ERR)
    assert [await tb.apb_read(REG_RX_DATA) for _ in range(3)] == [0x19, 0x28, 0x37]


@cocotb.test()
async def test_prescaler_variants_and_addr_probe(dut):
    """Verify PRESCALE=1 and PRESCALE=6 plus LEN=0 address-only probe."""
    tb = I2CTestbench(dut)
    tb.add_slave(I2CSlaveModel(0x33))
    await tb.reset()
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)

    for ps in (1, 6):
        await tb.apb_write(REG_PRESCALE, ps)
        await tb.apb_write(REG_INT_STAT, 0x3F)
        await tb.apb_write(REG_CMD, make_cmd(0x33, length=0, rw=0, gen_stop=1))
        assert await tb.wait_idle() == INT_DONE


@cocotb.test()
async def test_pec_mismatch_error_detection(dut):
    """Slave returns corrupted PEC byte -> master MUST set sticky INT_STAT.PEC_ERR and IRQ."""
    tb = I2CTestbench(dut)
    slv = tb.add_slave(I2CSlaveModel(0x41))
    slv.pec_mode = True
    slv.corrupt_pec = True
    await tb.reset()
    await tb.apb_write(REG_PRESCALE, 2)
    await tb.apb_write(REG_INT_EN, INT_PEC_ERR)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)

    slv.tx_queue = [0xBE, 0xEF]
    await tb.apb_write(REG_CMD, make_cmd(0x41, length=2, rw=1, gen_stop=1, pec_en=1))
    ist = await tb.wait_idle()
    assert (ist & INT_PEC_ERR) != 0, f"Expected PEC_ERR on corrupted PEC! ist=0x{ist:X}"
    assert (ist & INT_DONE) != 0
    assert safe_int(dut.irq) == 1
    assert [await tb.apb_read(REG_RX_DATA), await tb.apb_read(REG_RX_DATA)] == [0xBE, 0xEF]
    # W1C clear
    await tb.apb_write(REG_INT_STAT, INT_PEC_ERR)
    assert safe_int(dut.irq) == 0
