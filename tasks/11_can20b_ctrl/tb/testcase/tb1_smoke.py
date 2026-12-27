"""tb1_smoke: Reset defaults, 11-bit TX with stuffing & CRC-15, 11-bit RX with ACK, internal loopback."""

import cocotb
from common.tb_utils import safe_int
from can_bfm import (
    CANTestbench,
    CTRL_ENABLE,
    CTRL_LOOPBACK,
    CTRL_RX_RELEASE,
    INT_RX_EVT,
    INT_TX_DONE,
    REG_BIT_DIV,
    REG_CTRL,
    REG_ERR_CNT,
    REG_INT_STAT,
    REG_STATUS,
)


@cocotb.test()
async def test_reset_defaults(dut):
    """Verify recessive can_tx=1, irq=0, TEC=REC=0, Error Active, and CSR defaults."""
    tb = CANTestbench(dut)
    await tb.reset()
    assert safe_int(dut.dut_tx) == 1, "can_tx must reset recessive (1)"
    assert safe_int(dut.irq) == 0
    assert await tb.apb_read(REG_CTRL) == 0
    assert await tb.apb_read(REG_BIT_DIV) == 7
    assert await tb.apb_read(REG_STATUS) == 0
    assert await tb.apb_read(REG_ERR_CNT) == 0
    assert await tb.apb_read(REG_INT_STAT) == 0


@cocotb.test()
async def test_11bit_standard_tx(dut):
    """Transmit an 11-bit standard data frame and verify exact bit stuffing & CRC-15 on the wire."""
    tb = CANTestbench(dut, bit_div=7)
    await tb.reset()
    await tb.apb_write(REG_BIT_DIV, 7)

    payload = [0x12, 0x34, 0x56, 0x78]
    await tb.load_tx_and_request(frame_id=0x2A5, data=payload, ide=False, rtr=False)
    decoded = await tb.capture_dut_tx(send_ack=True)

    assert decoded == {"id": 0x2A5, "ide": False, "rtr": False, "dlc": 4, "data": payload}
    assert (await tb.apb_read(REG_INT_STAT)) & INT_TX_DONE
    assert await tb.apb_read(REG_ERR_CNT) == 0


@cocotb.test()
async def test_11bit_standard_rx_with_ack(dut):
    """Peer sends an 11-bit CAN frame; DUT must drive ACK=0 in ACK slot and decode payload cleanly."""
    tb = CANTestbench(dut, bit_div=7)
    await tb.reset()
    await tb.apb_write(REG_BIT_DIV, 7)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)

    payload = [0xDE, 0xAD, 0xBE, 0xEF, 0x55]
    acked, saw_err = await tb.peer_send_frame(frame_id=0x123, data=payload, ide=False, rtr=False)
    assert acked, "DUT failed to ACK valid 11-bit CAN frame!"
    assert not saw_err, "Unexpected error flag during valid RX"

    assert (await tb.apb_read(REG_STATUS)) & 0x2, "RX_AVAIL should be 1"
    assert (await tb.apb_read(REG_INT_STAT)) & INT_RX_EVT
    got = await tb.read_rx_frame()
    assert got == {"id": 0x123, "ide": False, "rtr": False, "dlc": 5, "data": payload}

    await tb.apb_write(REG_CTRL, CTRL_ENABLE | CTRL_RX_RELEASE)
    assert ((await tb.apb_read(REG_STATUS)) & 0x2) == 0


@cocotb.test()
async def test_internal_loopback(dut):
    """Verify internal loopback self-ACKs and receives own 11-bit TX frame."""
    tb = CANTestbench(dut, bit_div=7)
    await tb.reset()
    await tb.apb_write(REG_BIT_DIV, 7)

    payload = [0xA1, 0xB2, 0xC3]
    await tb.load_tx_and_request(frame_id=0x3FE, data=payload, ctrl_flags=CTRL_ENABLE | CTRL_LOOPBACK)
    for _ in range(150 * tb.bit_period):
        if (await tb.apb_read(REG_INT_STAT)) & INT_TX_DONE:
            break
        await tb.step_cycle()

    ist = await tb.apb_read(REG_INT_STAT)
    assert (ist & INT_TX_DONE) and (ist & INT_RX_EVT), f"Loopback INT_STAT=0x{ist:02X}"
    got = await tb.read_rx_frame()
    assert got == {"id": 0x3FE, "ide": False, "rtr": False, "dlc": 3, "data": payload}
