"""tb1_smoke: Reset defaults, CSR R/W, 1-bit full-duplex Mode 0, basic 4-phase QSPI write & read."""

import cocotb
from common.tb_utils import safe_int
from spi_bfm import (
    DIR_FD,
    DIR_READ,
    DIR_WRITE,
    INT_XFER_DONE,
    MODE_1BIT,
    MODE_4BIT,
    QSPITestbench,
    REG_ADDR_REG,
    REG_CLK_DIV,
    REG_CMD_REG,
    REG_CTRL,
    REG_DATA_LEN,
    REG_FIFO_LEVEL,
    REG_INT_EN,
    REG_INT_STAT,
    REG_STATUS,
    REG_XFER_CFG,
    STAT_BUSY,
    STAT_RX_EMPTY,
    STAT_TX_EMPTY,
    clk_div_val,
    xfer_cfg,
)


@cocotb.test()
async def test_reset_defaults(dut):
    """Check reset pin values and CSR default values."""
    tb = QSPITestbench(dut)
    await tb.reset()
    assert safe_int(dut.spi_cs_n) == 0xF
    assert safe_int(dut.spi_sclk) == 0
    assert safe_int(dut.spi_io_oe) == 0
    assert safe_int(dut.irq) == 0
    assert await tb.reg_read(REG_CTRL) == 0
    assert await tb.reg_read(REG_CLK_DIV) == 3
    assert await tb.reg_read(REG_STATUS) == (STAT_TX_EMPTY | STAT_RX_EMPTY)
    assert await tb.reg_read(REG_FIFO_LEVEL) == 0
    assert await tb.reg_read(REG_INT_STAT) == 0x1


@cocotb.test()
async def test_csr_read_write(dut):
    """Verify RW CSRs and unmapped offset return 0."""
    tb = QSPITestbench(dut)
    await tb.reset()
    await tb.reg_write(REG_CLK_DIV, clk_div_val(0x12, 3, 5))
    assert await tb.reg_read(REG_CLK_DIV) == clk_div_val(0x12, 3, 5)
    await tb.reg_write(REG_XFER_CFG, xfer_cfg(1, 3, 3, 6, 3, 1))
    assert await tb.reg_read(REG_XFER_CFG) == xfer_cfg(1, 3, 3, 6, 3, 1)
    await tb.reg_write(REG_CMD_REG, 0xEB)
    assert await tb.reg_read(REG_CMD_REG) == 0xEB
    await tb.reg_write(REG_ADDR_REG, 0x00123456)
    assert await tb.reg_read(REG_ADDR_REG) == 0x00123456
    await tb.reg_write(REG_DATA_LEN, 0x0040)
    assert await tb.reg_read(REG_DATA_LEN) == 0x0040
    await tb.reg_write(REG_INT_EN, 0xF)
    assert await tb.reg_read(REG_INT_EN) == 0xF
    assert await tb.reg_read(0xF0) == 0


@cocotb.test()
async def test_single_bit_full_duplex_mode0(dut):
    """4-byte 1-bit Full-Duplex Mode 0 transfer."""
    tb = QSPITestbench(dut)
    await tb.reset()
    tx = [0xA5, 0x5A, 0x12, 0xFE]
    slv = [0x3C, 0xC3, 0x99, 0x01]
    rx = await tb.run_transaction(
        data_mode=MODE_1BIT, data_dir=DIR_FD, tx_bytes=tx, slave_tx_bytes=slv, div=1
    )
    assert tb.slave.rx_data == tx, f"Master MOSI mismatch: {tb.slave.rx_data}"
    assert rx == slv, f"Master MISO mismatch: {rx}"
    assert (await tb.reg_read(REG_INT_STAT)) & INT_XFER_DONE


@cocotb.test()
async def test_basic_qspi_4phase_write_and_read(dut):
    """1-1-4 Quad Page Program (write) followed by 1-4-4 Quad Fast Read with 6 dummy cycles."""
    tb = QSPITestbench(dut)
    await tb.reset()
    # Quad Page Program (CMD=0x32 1b, ADDR=3B 1b, DATA=4B 4b)
    wdata = [0xDE, 0xAD, 0xBE, 0xEF]
    await tb.run_transaction(
        cmd_mode=MODE_1BIT, cmd=0x32,
        addr_mode=MODE_1BIT, addr_bytes=3, addr=0x123456,
        data_mode=MODE_4BIT, data_dir=DIR_WRITE, tx_bytes=wdata, div=1,
    )
    assert tb.slave.rx_cmd == 0x32
    assert tb.slave.rx_addr == [0x12, 0x34, 0x56]
    assert tb.slave.rx_data == wdata

    # Quad I/O Fast Read (CMD=0xEB 1b, ADDR=3B 4b, DUMMY=6, DATA=4B 4b Read)
    rdata = await tb.run_transaction(
        cmd_mode=MODE_1BIT, cmd=0xEB,
        addr_mode=MODE_4BIT, addr_bytes=3, addr=0x123456,
        dummy_cyc=6,
        data_mode=MODE_4BIT, data_dir=DIR_READ, slave_tx_bytes=wdata, div=1,
    )
    assert tb.slave.rx_cmd == 0xEB
    assert tb.slave.rx_addr == [0x12, 0x34, 0x56]
    assert tb.slave.dummy_count == 6
    assert rdata == wdata
    assert ((await tb.reg_read(REG_STATUS)) & STAT_BUSY) == 0
