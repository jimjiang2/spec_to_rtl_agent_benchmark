"""tb1_smoke: Reset defaults & rts_n/txd, CSR R/W & pstrb, loopback 8N1, external 8N1 TX/RX."""

import cocotb
from common.tb_utils import safe_int
from uart_bfm import (
    CTRL_LOOPBACK,
    CTRL_RX_EN,
    CTRL_TX_EN,
    INT_TX_WM,
    REG_BAUD_CFG,
    REG_CTRL,
    REG_FIFO_LEVEL,
    REG_INT_EN,
    REG_INT_STAT,
    REG_RX_DATA,
    REG_RX_TIMEOUT_CFG,
    REG_STATUS,
    REG_TX_DATA,
    REG_WATERMARK,
    STAT_RX_EMPTY,
    STAT_TX_EMPTY,
    UARTTestbench,
    baud_cfg,
    bit_cycles_from_cfg,
)


@cocotb.test()
async def test_reset_values(dut):
    """Verify post-reset txd=1, rts_n=1, irq=0, and all CSR defaults."""
    tb = UARTTestbench(dut)
    await tb.reset()
    assert safe_int(dut.txd) == 1
    assert safe_int(dut.rts_n) == 1
    assert safe_int(dut.irq) == 0
    assert await tb.apb_read(REG_CTRL) == 0
    assert await tb.apb_read(REG_BAUD_CFG) == 0x0010
    assert (await tb.apb_read(REG_STATUS)) & 0x3F == (STAT_TX_EMPTY | STAT_RX_EMPTY)
    assert await tb.apb_read(REG_WATERMARK) == 0x000C_0104
    assert await tb.apb_read(REG_INT_STAT) == INT_TX_WM
    assert await tb.apb_read(REG_RX_TIMEOUT_CFG) == 4


@cocotb.test()
async def test_csr_rw_and_pstrb(dut):
    """Verify CSR byte-strobe writes on BAUD_CFG and WATERMARK."""
    tb = UARTTestbench(dut)
    await tb.reset()
    await tb.apb_write(REG_BAUD_CFG, 0x0000_0325, strb=0xF)
    assert await tb.apb_read(REG_BAUD_CFG) == 0x0325
    await tb.apb_write(REG_BAUD_CFG, 0x0000_FF17, strb=0x1)
    assert await tb.apb_read(REG_BAUD_CFG) == 0x0317
    await tb.apb_write(REG_WATERMARK, 0x000A_0503, strb=0xF)
    assert await tb.apb_read(REG_WATERMARK) == 0x000A_0503
    assert await tb.apb_read(REG_TX_DATA) == 0


@cocotb.test()
async def test_loopback_8n1(dut):
    """Basic 8N1 internal loopback at 16 cycles/bit."""
    tb = UARTTestbench(dut)
    await tb.reset()
    await tb.apb_write(REG_BAUD_CFG, baud_cfg(1, 0))
    await tb.apb_write(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN | CTRL_LOOPBACK)
    await tb.apb_write(REG_TX_DATA, 0xA5)

    for _ in range(300):
        if not ((await tb.apb_read(REG_STATUS)) & STAT_RX_EMPTY):
            break
        await tb.step_cycle()
    assert await tb.apb_read(REG_RX_DATA) == 0xA5


@cocotb.test()
async def test_external_8n1_tx_and_rx(dut):
    """Verify external TX capture and external RX reception at 16 cycles/bit."""
    tb = UARTTestbench(dut)
    await tb.reset()
    await tb.apb_write(REG_BAUD_CFG, baud_cfg(1, 0))
    await tb.apb_write(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN)

    await tb.apb_write(REG_TX_DATA, 0x5C)
    assert await tb.capture_tx_frame(bit_cyc=16) == 0x5C

    await tb.drive_rx_frame(0x3A, bit_cyc=16)
    for _ in range(20):
        await tb.step_cycle()
    assert await tb.apb_read(REG_RX_DATA) == 0x3A
