"""tb2_protocol: Fractional baud rates, 5/6/7/8-bit widths, all parity modes, RTS/CTS flow control, RX idle timeout."""

import cocotb
from common.tb_utils import safe_int
from uart_bfm import (
    CTRL_AUTO_CTS,
    CTRL_AUTO_RTS,
    CTRL_LOOPBACK,
    CTRL_P_EVEN,
    CTRL_P_MARK,
    CTRL_P_NONE,
    CTRL_P_ODD,
    CTRL_P_SPACE,
    CTRL_RTS_FORCE,
    CTRL_RX_EN,
    CTRL_STOP_2BIT,
    CTRL_TX_EN,
    CTRL_W5,
    CTRL_W6,
    CTRL_W7,
    CTRL_W8,
    INT_RX_TIMEOUT,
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
    STAT_TX_BUSY,
    UARTTestbench,
    baud_cfg,
    bit_cycles_from_cfg,
)


@cocotb.test()
async def test_fractional_baud_rates(dut):
    """Verify non-integer fractional 16x baud configs (18, 21, 27, 37 cycles/bit) on TX and RX."""
    tb = UARTTestbench(dut)
    await tb.reset()
    for bi, bf, tx_b, rx_b in [(1, 2, 0x55, 0xAA), (1, 5, 0x93, 0x6C), (1, 11, 0xE1, 0x1E), (2, 5, 0x4B, 0xB4)]:
        bc = bit_cycles_from_cfg(bi, bf)
        await tb.apb_write(REG_CTRL, 0)
        await tb.apb_write(REG_BAUD_CFG, baud_cfg(bi, bf))
        await tb.apb_write(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN)

        await tb.apb_write(REG_TX_DATA, tx_b)
        assert await tb.capture_tx_frame(bit_cyc=bc) == tx_b

        await tb.drive_rx_frame(rx_b, bit_cyc=bc)
        for _ in range(bc):
            await tb.step_cycle()
        assert await tb.apb_read(REG_RX_DATA) == rx_b
        assert ((await tb.apb_read(REG_INT_STAT)) & 0x7C) == 0


@cocotb.test()
async def test_5_6_7_8_bit_data_widths(dut):
    """Verify 5-bit, 6-bit, 7-bit, and 8-bit framing and zero-extension of upper bits in RX_DATA."""
    tb = UARTTestbench(dut)
    await tb.reset()
    await tb.apb_write(REG_BAUD_CFG, baud_cfg(1, 0))

    for wcode, nbits, raw_v in [(CTRL_W5, 5, 0xF5), (CTRL_W6, 6, 0xEA), (CTRL_W7, 7, 0xD3), (CTRL_W8, 8, 0xC9)]:
        mask = (1 << nbits) - 1
        exp = raw_v & mask
        await tb.apb_write(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN | wcode)
        await tb.apb_write(REG_TX_DATA, raw_v)
        assert await tb.capture_tx_frame(bit_cyc=16, data_bits=nbits) == exp

        await tb.drive_rx_frame(exp, bit_cyc=16, data_bits=nbits)
        for _ in range(16):
            await tb.step_cycle()
        got = await tb.apb_read(REG_RX_DATA)
        assert got == exp, f"{nbits}-bit RX mismatch: got 0x{got:02X}, exp 0x{exp:02X}"


@cocotb.test()
async def test_even_odd_mark_space_parity_and_2stop(dut):
    """Verify Even, Odd, Mark, and Space parity modes with 2 stop bits."""
    tb = UARTTestbench(dut)
    await tb.reset()
    await tb.apb_write(REG_BAUD_CFG, baud_cfg(1, 0))

    for pctrl, pmode in [(CTRL_P_EVEN, 1), (CTRL_P_ODD, 2), (CTRL_P_MARK, 3), (CTRL_P_SPACE, 4)]:
        await tb.apb_write(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN | pctrl | CTRL_STOP_2BIT)
        for val in (0x00, 0x55, 0x7F, 0xFF):
            await tb.apb_write(REG_TX_DATA, val)
            assert await tb.capture_tx_frame(bit_cyc=16, pmode=pmode, stop_2bit=True) == val
            await tb.drive_rx_frame(val ^ 0x33, bit_cyc=16, pmode=pmode, stop_2bit=True)
            for _ in range(16):
                await tb.step_cycle()
            assert await tb.apb_read(REG_RX_DATA) == (val ^ 0x33)
            assert ((await tb.apb_read(REG_INT_STAT)) & 0x7C) == 0


@cocotb.test()
async def test_hardware_rts_cts_flow_control(dut):
    """Verify AUTO_CTS pauses TX when cts_n=1 and resumes when cts_n=0; AUTO_RTS throttles at RTS_THRESH."""
    tb = UARTTestbench(dut)
    await tb.reset()
    await tb.apb_write(REG_BAUD_CFG, baud_cfg(1, 0))
    # RTS_THRESH = 3
    await tb.apb_write(REG_WATERMARK, (3 << 16) | (1 << 8) | 4)

    # 1. AUTO_CTS: hold cts_n=1, push TX byte -> TX MUST NOT start!
    dut.cts_n.value = 1
    await tb.apb_write(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN | CTRL_AUTO_CTS | CTRL_AUTO_RTS)
    assert safe_int(dut.rts_n) == 0, "AUTO_RTS should assert rts_n=0 when RX_LEVEL(0) < RTS_THRESH(3)"

    await tb.apb_write(REG_TX_DATA, 0x77)
    for _ in range(40):
        await tb.step_cycle()
        assert safe_int(dut.txd) == 1, "TX started despite AUTO_CTS=1 & cts_n=1!"

    # Release cts_n=0 -> TX immediately transmits 0x77!
    dut.cts_n.value = 0
    assert await tb.capture_tx_frame(bit_cyc=16) == 0x77

    # 2. AUTO_RTS: feed 3 RX bytes -> rts_n must deassert (1) once RX_LEVEL reaches 3!
    for b in (0x11, 0x22):
        await tb.drive_rx_frame(b, bit_cyc=16)
    for _ in range(10):
        await tb.step_cycle()
    assert safe_int(dut.rts_n) == 0, "rts_n deasserted too early at RX_LEVEL=2"

    await tb.drive_rx_frame(0x33, bit_cyc=16)
    for _ in range(10):
        await tb.step_cycle()
    assert safe_int(dut.rts_n) == 1, "rts_n failed to deassert (1) when RX_LEVEL reached RTS_THRESH=3"

    # Pop 1 byte -> RX_LEVEL=2 < 3 -> rts_n re-asserts 0!
    assert await tb.apb_read(REG_RX_DATA) == 0x11
    await tb.step_cycle()
    assert safe_int(dut.rts_n) == 0

    # Manual RTS mode
    await tb.apb_write(REG_CTRL, CTRL_RX_EN)  # AUTO_RTS=0, RTS_FORCE=0 -> rts_n=1
    assert safe_int(dut.rts_n) == 1
    await tb.apb_write(REG_CTRL, CTRL_RX_EN | CTRL_RTS_FORCE)  # RTS_FORCE=1 -> rts_n=0
    assert safe_int(dut.rts_n) == 0


@cocotb.test()
async def test_rx_idle_timeout_interrupt(dut):
    """Verify RX_TIMEOUT triggers after TO_BITS idle bit-times with unread RX FIFO data and resets on pop."""
    tb = UARTTestbench(dut)
    await tb.reset()
    await tb.apb_write(REG_BAUD_CFG, baud_cfg(1, 0))  # 16 cycles/bit
    await tb.apb_write(REG_RX_TIMEOUT_CFG, 3)         # 3 bit-times = 48 cycles
    await tb.apb_write(REG_INT_EN, INT_RX_TIMEOUT)
    await tb.apb_write(REG_CTRL, CTRL_RX_EN)

    # Empty RX FIFO -> timeout must NOT fire
    for _ in range(100):
        await tb.step_cycle()
    assert ((await tb.apb_read(REG_INT_STAT)) & INT_RX_TIMEOUT) == 0

    # Receive 1 byte and stay idle -> timeout fires after ~3 bit-times!
    await tb.drive_rx_frame(0x99, bit_cyc=16)
    for _ in range(80):
        await tb.step_cycle()
    assert (await tb.apb_read(REG_INT_STAT)) & INT_RX_TIMEOUT, "RX_TIMEOUT did not fire!"
    assert safe_int(dut.irq) == 1

    # Clear W1C and pop byte -> no further timeout
    assert await tb.apb_read(REG_RX_DATA) == 0x99
    await tb.apb_write(REG_INT_STAT, INT_RX_TIMEOUT)
    for _ in range(80):
        await tb.step_cycle()
    assert ((await tb.apb_read(REG_INT_STAT)) & INT_RX_TIMEOUT) == 0
