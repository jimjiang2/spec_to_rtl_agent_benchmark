"""tb3_corner_error: 3-sample majority-vote glitch rejection + NOISE_ERR, Break gen/detect, W1C errors, FIFO guards, reset."""

import cocotb
from common.tb_utils import safe_int
from uart_bfm import (
    CTRL_P_EVEN,
    CTRL_RX_EN,
    CTRL_RX_FIFO_CLR,
    CTRL_SEND_BREAK,
    CTRL_TX_EN,
    CTRL_TX_FIFO_CLR,
    INT_BREAK_ERR,
    INT_FRAME_ERR,
    INT_NOISE_ERR,
    INT_PARITY_ERR,
    INT_RX_OVERRUN,
    REG_BAUD_CFG,
    REG_CTRL,
    REG_FIFO_LEVEL,
    REG_INT_EN,
    REG_INT_STAT,
    REG_RX_DATA,
    REG_STATUS,
    REG_TX_DATA,
    STAT_RX_EMPTY,
    STAT_RX_FULL,
    STAT_TX_EMPTY,
    STAT_TX_FULL,
    UARTTestbench,
    baud_cfg,
)


@cocotb.test()
async def test_majority_vote_noise_glitch_rejection(dut):
    """Inject a 1-tick noise spike mid-bit on data bit 3 -> majority vote MUST recover exact byte AND set NOISE_ERR."""
    tb = UARTTestbench(dut)
    await tb.reset()
    await tb.apb_write(REG_BAUD_CFG, baud_cfg(1, 0))
    await tb.apb_write(REG_INT_EN, INT_NOISE_ERR)
    await tb.apb_write(REG_CTRL, CTRL_RX_EN | CTRL_P_EVEN)

    await tb.drive_rx_frame(0xA5, bit_cyc=16, pmode=1, noise_on_data_bit=3)
    for _ in range(16):
        await tb.step_cycle()

    st = await tb.apb_read(REG_INT_STAT)
    assert st & INT_NOISE_ERR, "Expected NOISE_ERR set when 3-sample vote saw a 1-tick spike"
    assert not (st & INT_PARITY_ERR), "Majority vote failed: parity error triggered"
    assert not (st & INT_FRAME_ERR)
    assert safe_int(dut.irq) == 1
    assert await tb.apb_read(REG_RX_DATA) == 0xA5, "Majority vote failed to recover clean 0xA5 byte!"


@cocotb.test()
async def test_line_break_generation_and_detection(dut):
    """Verify SEND_BREAK forces txd=0; RX break sets BREAK_ERR without pushing bogus 0x00 or setting FRAME_ERR."""
    tb = UARTTestbench(dut)
    await tb.reset()
    await tb.apb_write(REG_BAUD_CFG, baud_cfg(1, 0))
    await tb.apb_write(REG_INT_EN, INT_BREAK_ERR)
    await tb.apb_write(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN | CTRL_SEND_BREAK)

    for _ in range(20):
        await tb.step_cycle()
        assert safe_int(dut.txd) == 0, "SEND_BREAK must hold txd=0 while idle"

    await tb.apb_write(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN)
    await tb.step_cycle()
    assert safe_int(dut.txd) == 1

    # Drive external break on rxd
    await tb.drive_rx_frame(0x00, bit_cyc=16, is_break=True)
    for _ in range(16):
        await tb.step_cycle()

    st = await tb.apb_read(REG_INT_STAT)
    assert st & INT_BREAK_ERR, "Expected BREAK_ERR set on line break"
    assert not (st & INT_FRAME_ERR), "Pure break must NOT set FRAME_ERR"
    assert (await tb.apb_read(REG_STATUS)) & STAT_RX_EMPTY, "Break must NOT push bogus 0x00 into RX FIFO!"
    assert safe_int(dut.irq) == 1

    # Normal byte right after break must receive cleanly
    await tb.drive_rx_frame(0x5E, bit_cyc=16)
    for _ in range(16):
        await tb.step_cycle()
    assert await tb.apb_read(REG_RX_DATA) == 0x5E


@cocotb.test()
async def test_framing_parity_and_overrun_errors(dut):
    """Inject parity error, framing error, and 17th-byte RX overrun; verify sticky W1C and FIFO integrity."""
    tb = UARTTestbench(dut)
    await tb.reset()
    await tb.apb_write(REG_BAUD_CFG, baud_cfg(1, 0))
    await tb.apb_write(REG_CTRL, CTRL_RX_EN | CTRL_P_EVEN)

    await tb.drive_rx_frame(0x42, bit_cyc=16, pmode=1, bad_parity=True)
    for _ in range(16):
        await tb.step_cycle()
    assert (await tb.apb_read(REG_INT_STAT)) & INT_PARITY_ERR
    assert await tb.apb_read(REG_RX_DATA) == 0x42
    await tb.apb_write(REG_INT_STAT, INT_PARITY_ERR)
    assert ((await tb.apb_read(REG_INT_STAT)) & INT_PARITY_ERR) == 0

    await tb.drive_rx_frame(0x99, bit_cyc=16, pmode=1, bad_stop=True)
    for _ in range(16):
        await tb.step_cycle()
    assert (await tb.apb_read(REG_INT_STAT)) & INT_FRAME_ERR
    _ = await tb.apb_read(REG_RX_DATA)

    # RX Overrun on 17th byte
    await tb.apb_write(REG_CTRL, CTRL_RX_EN)
    for i in range(17):
        await tb.drive_rx_frame(0x20 + i, bit_cyc=16)
    for _ in range(16):
        await tb.step_cycle()
    assert (await tb.apb_read(REG_INT_STAT)) & INT_RX_OVERRUN
    assert [await tb.apb_read(REG_RX_DATA) for _ in range(16)] == [0x20 + i for i in range(16)]


@cocotb.test()
async def test_fifo_clear_full_and_empty_guards(dut):
    """Verify TX full protection, empty RX read returns 0, and TX/RX_FIFO_CLR self-clearing flush."""
    tb = UARTTestbench(dut)
    await tb.reset()
    assert await tb.apb_read(REG_RX_DATA) == 0
    for i in range(18):
        await tb.apb_write(REG_TX_DATA, 0x10 + i)
    assert (await tb.apb_read(REG_STATUS)) & STAT_TX_FULL
    assert (await tb.apb_read(REG_FIFO_LEVEL)) & 0x1F == 16

    await tb.apb_write(REG_CTRL, CTRL_TX_FIFO_CLR | CTRL_RX_FIFO_CLR)
    assert ((await tb.apb_read(REG_CTRL)) & (CTRL_TX_FIFO_CLR | CTRL_RX_FIFO_CLR)) == 0
    assert (await tb.apb_read(REG_STATUS)) & STAT_TX_EMPTY


@cocotb.test()
async def test_mid_frame_async_reset_recovery(dut):
    """Assert async reset mid-transmission and verify clean recovery."""
    tb = UARTTestbench(dut)
    await tb.reset()
    await tb.apb_write(REG_BAUD_CFG, baud_cfg(1, 4))
    await tb.apb_write(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN)
    await tb.apb_write(REG_TX_DATA, 0x00)
    for _ in range(30):
        await tb.step_cycle()

    dut.rst_n.value = 0
    await tb.step_cycle()
    assert safe_int(dut.txd) == 1 and safe_int(dut.rts_n) == 1 and safe_int(dut.irq) == 0

    await tb.reset()
    await tb.apb_write(REG_BAUD_CFG, baud_cfg(1, 0))
    await tb.apb_write(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN)
    await tb.apb_write(REG_TX_DATA, 0xC3)
    assert await tb.capture_tx_frame(bit_cyc=16) == 0xC3
