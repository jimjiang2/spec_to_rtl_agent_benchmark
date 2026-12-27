"""tb3_corner_error: Live SCLK clock-gating stall/resume (>16B bursts), CLK_DIV=0, ABORT, W1C/FIFO clear, reset."""

import cocotb
from common.tb_utils import safe_int
from spi_bfm import (
    CTRL_ABORT,
    CTRL_RX_FIFO_CLR,
    CTRL_TX_FIFO_CLR,
    DIR_FD,
    DIR_READ,
    DIR_WRITE,
    INT_FIFO_STALL,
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
    REG_RX_DATA,
    REG_STATUS,
    REG_TX_DATA,
    REG_XFER_CFG,
    STAT_BUSY,
    STAT_RX_EMPTY,
    STAT_TX_EMPTY,
    STAT_TX_FULL,
    clk_div_val,
    ctrl_val,
    xfer_cfg,
)


@cocotb.test()
async def test_live_sclk_clock_gating_48byte_tx_and_rx(dut):
    """48-byte QSPI write & 48-byte QSPI read (3x FIFO depth) with deliberate TX-empty and RX-full pauses."""
    tb = QSPITestbench(dut)
    await tb.reset()
    await tb.reg_write(REG_INT_EN, INT_FIFO_STALL | INT_XFER_DONE)

    # 1) 48-byte Quad Write with deliberate TX-empty stall pauses (keeps CS low, pauses SCLK!)
    wbuf = [(i * 7 + 0x11) & 0xFF for i in range(48)]
    await tb.reg_write(REG_INT_STAT, INT_FIFO_STALL | INT_XFER_DONE)
    await tb.run_transaction(
        cpol=0, cpha=0, div=1,
        cmd_mode=MODE_1BIT, cmd=0x32,
        addr_mode=MODE_1BIT, addr_bytes=3, addr=0x001000,
        data_mode=MODE_4BIT, data_dir=DIR_WRITE,
        tx_bytes=wbuf, stream_push_delay=4,
    )
    assert tb.last_saw_stall, "Expected live TX-empty SCLK clock-gating stall during 48B write!"
    assert (await tb.reg_read(REG_INT_STAT)) & INT_FIFO_STALL
    assert (await tb.reg_read(REG_INT_STAT)) & INT_XFER_DONE
    assert safe_int(dut.irq) == 1
    assert tb.slave.rx_cmd == 0x32 and tb.slave.rx_addr == [0x00, 0x10, 0x00]
    assert tb.slave.rx_data == wbuf, "48-byte live-stalled Quad Write data corrupted!"

    # 2) 48-byte Quad Read (CPOL=1, CPHA=1) with deliberate RX-full stall pauses (ZERO overrun!)
    rbuf = [(0xF0 - i * 3) & 0xFF for i in range(48)]
    await tb.reg_write(REG_INT_STAT, INT_FIFO_STALL | INT_XFER_DONE)
    got = await tb.run_transaction(
        cpol=1, cpha=1, div=1,
        cmd_mode=MODE_1BIT, cmd=0xEB,
        addr_mode=MODE_4BIT, addr_bytes=3, addr=0x002000,
        dummy_cyc=4,
        data_mode=MODE_4BIT, data_dir=DIR_READ,
        slave_tx_bytes=rbuf, stream_pop_delay=5,
    )
    assert tb.last_saw_stall, "Expected live RX-full SCLK clock-gating stall during 48B read!"
    assert (await tb.reg_read(REG_INT_STAT)) & INT_FIFO_STALL
    assert got == rbuf, f"48-byte live-stalled Quad Read corrupted! len={len(got)}"


@cocotb.test()
async def test_clk_div_zero_max_speed(dut):
    """CLK_DIV=0 (2 sys_clk per SCLK) across Mode 0 & Mode 3 in 1-bit FD and 4-bit Read."""
    tb = QSPITestbench(dut)
    await tb.reset()
    for cpol, cpha in ((0, 0), (1, 1)):
        tx = [0xAA, 0x55, 0xF0, 0x0F, 0x12, 0x34]
        slv = [0x55, 0xAA, 0x0F, 0xF0, 0x21, 0x43]
        rx = await tb.run_transaction(
            cpol=cpol, cpha=cpha, div=0,
            data_mode=MODE_1BIT, data_dir=DIR_FD,
            tx_bytes=tx, slave_tx_bytes=slv,
        )
        assert tb.slave.rx_data == tx and rx == slv

        qrx = await tb.run_transaction(
            cpol=cpol, cpha=cpha, div=0,
            cmd_mode=MODE_4BIT, cmd=0xEC,
            addr_mode=MODE_4BIT, addr_bytes=2, addr=0xBEEF,
            dummy_cyc=4,
            data_mode=MODE_4BIT, data_dir=DIR_READ,
            slave_tx_bytes=[0xDE, 0xAD, 0xFA, 0xCE],
        )
        assert tb.slave.rx_cmd == 0xEC and tb.slave.rx_addr == [0xBE, 0xEF] and qrx == [0xDE, 0xAD, 0xFA, 0xCE]


@cocotb.test()
async def test_mid_transfer_abort_and_clean_recovery(dut):
    """Issue CTRL.ABORT mid-transaction: CS deasserts, OE=0, XFER_DONE NOT set, next transfer succeeds."""
    tb = QSPITestbench(dut)
    await tb.reset()
    await tb.reg_write(REG_INT_STAT, INT_XFER_DONE | INT_FIFO_STALL)
    await tb.reg_write(REG_CLK_DIV, clk_div_val(4))
    await tb.reg_write(REG_XFER_CFG, xfer_cfg(MODE_1BIT, MODE_1BIT, 3, 0, MODE_4BIT, DIR_WRITE))
    await tb.reg_write(REG_CMD_REG, 0x32)
    await tb.reg_write(REG_ADDR_REG, 0x112233)
    await tb.reg_write(REG_DATA_LEN, 16)
    for i in range(8):
        await tb.reg_write(REG_TX_DATA, i)

    await tb.reg_write(REG_CTRL, ctrl_val(cpol=1, cpha=0, cs_sel=2, start=1))
    for _ in range(30):
        await tb.step_cycle()
    assert (await tb.reg_read(REG_STATUS)) & STAT_BUSY
    assert safe_int(dut.spi_cs_n) == (~(1 << 2) & 0xF)

    # ABORT!
    await tb.reg_write(REG_CTRL, ctrl_val(cpol=1, cpha=0, cs_sel=2) | CTRL_ABORT | CTRL_TX_FIFO_CLR)
    await tb.step_cycle()
    assert ((await tb.reg_read(REG_STATUS)) & STAT_BUSY) == 0
    assert safe_int(dut.spi_cs_n) == 0xF
    assert safe_int(dut.spi_io_oe) == 0
    assert safe_int(dut.spi_sclk) == 1
    assert ((await tb.reg_read(REG_INT_STAT)) & INT_XFER_DONE) == 0, "ABORT must NOT set XFER_DONE"

    # Follow-up clean transfer must work
    rx = await tb.run_transaction(
        cmd_mode=MODE_1BIT, cmd=0x03,
        data_mode=MODE_1BIT, data_dir=DIR_READ,
        slave_tx_bytes=[0x5A, 0xA5], div=1,
    )
    assert rx == [0x5A, 0xA5]


@cocotb.test()
async def test_fifo_guards_clear_and_w1c(dut):
    """Test TX full drop protection, RX empty returns 0, FIFO_CLR self-clearing, W1C IRQ."""
    tb = QSPITestbench(dut)
    await tb.reset()
    assert await tb.reg_read(REG_RX_DATA) == 0
    for i in range(20):
        await tb.reg_write(REG_TX_DATA, 0x30 + i)
    assert (await tb.reg_read(REG_STATUS)) & STAT_TX_FULL
    assert (await tb.reg_read(REG_FIFO_LEVEL)) & 0x1F == 16

    await tb.reg_write(REG_CTRL, CTRL_TX_FIFO_CLR | CTRL_RX_FIFO_CLR)
    assert ((await tb.reg_read(REG_CTRL)) & (CTRL_TX_FIFO_CLR | CTRL_RX_FIFO_CLR)) == 0
    assert (await tb.reg_read(REG_STATUS)) & STAT_TX_EMPTY
    assert (await tb.reg_read(REG_STATUS)) & STAT_RX_EMPTY

    await tb.reg_write(REG_INT_EN, INT_XFER_DONE)
    await tb.run_transaction(cmd_mode=MODE_1BIT, cmd=0x06, div=1)
    assert safe_int(dut.irq) == 1
    await tb.reg_write(REG_INT_STAT, INT_XFER_DONE)
    assert safe_int(dut.irq) == 0


@cocotb.test()
async def test_mid_transfer_async_reset(dut):
    """Assert async reset mid-transaction and confirm clean recovery."""
    tb = QSPITestbench(dut)
    await tb.reset()
    await tb.reg_write(REG_CLK_DIV, clk_div_val(3))
    await tb.reg_write(REG_XFER_CFG, xfer_cfg(MODE_1BIT, 0, 0, 0, MODE_4BIT, DIR_WRITE))
    await tb.reg_write(REG_CMD_REG, 0x32)
    await tb.reg_write(REG_DATA_LEN, 4)
    for b in [1, 2, 3, 4]:
        await tb.reg_write(REG_TX_DATA, b)
    await tb.reg_write(REG_CTRL, ctrl_val(start=1))
    for _ in range(15):
        await tb.step_cycle()

    dut.rst_n.value = 0
    await tb.step_cycle()
    assert safe_int(dut.spi_cs_n) == 0xF
    assert safe_int(dut.spi_io_oe) == 0
    assert safe_int(dut.spi_sclk) == 0

    await tb.reset()
    rx = await tb.run_transaction(
        data_mode=MODE_1BIT, data_dir=DIR_FD,
        tx_bytes=[0x77, 0x88], slave_tx_bytes=[0x99, 0xAA], div=1,
    )
    assert tb.slave.rx_data == [0x77, 0x88] and rx == [0x99, 0xAA]
