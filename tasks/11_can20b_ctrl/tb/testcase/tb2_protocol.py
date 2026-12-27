"""tb2_protocol: 29-bit extended frames, Remote frames (RTR=1), heavy stuffing, acceptance filter, DLC clamp."""

import cocotb
from can_bfm import (
    CANTestbench,
    CTRL_ENABLE,
    CTRL_RX_RELEASE,
    INT_RX_EVT,
    INT_TX_DONE,
    REG_BIT_DIV,
    REG_CTRL,
    REG_FILTER_ID,
    REG_FILTER_MASK,
    REG_INT_STAT,
    REG_STATUS,
)


@cocotb.test()
async def test_29bit_extended_tx_and_rx(dut):
    """Verify full 29-bit Extended CAN 2.0B TX and RX with 8-byte payloads."""
    tb = CANTestbench(dut, bit_div=7)
    await tb.reset()
    await tb.apb_write(REG_BIT_DIV, 7)

    ext_id = 0x1ABC_DEF5
    tx_data = [0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF]
    await tb.load_tx_and_request(frame_id=ext_id, data=tx_data, ide=True, rtr=False)
    dec = await tb.capture_dut_tx(send_ack=True)
    assert dec == {"id": ext_id, "ide": True, "rtr": False, "dlc": 8, "data": tx_data}

    rx_id = 0x1555_AAAA
    rx_data = [0xFE, 0xDC, 0xBA, 0x98, 0x76, 0x54, 0x32, 0x10]
    acked, saw_err = await tb.peer_send_frame(frame_id=rx_id, data=rx_data, ide=True, rtr=False)
    assert acked and not saw_err
    assert await tb.read_rx_frame() == {"id": rx_id, "ide": True, "rtr": False, "dlc": 8, "data": rx_data}


@cocotb.test()
async def test_remote_frames_std_and_ext(dut):
    """Verify Remote Transmission Request (RTR=1) frames carry 0 data bytes while preserving DLC."""
    tb = CANTestbench(dut, bit_div=7)
    await tb.reset()
    await tb.apb_write(REG_BIT_DIV, 7)

    # Standard RTR with DLC=6
    await tb.load_tx_and_request(frame_id=0x155, data=[], ide=False, rtr=True, dlc=6)
    dec = await tb.capture_dut_tx(send_ack=True)
    assert dec == {"id": 0x155, "ide": False, "rtr": True, "dlc": 6, "data": []}

    # Extended RTR RX with DLC=4
    acked, saw_err = await tb.peer_send_frame(frame_id=0x0F12_3456, data=[], ide=True, rtr=True, dlc=4)
    assert acked and not saw_err
    assert await tb.read_rx_frame() == {"id": 0x0F12_3456, "ide": True, "rtr": True, "dlc": 4, "data": []}


@cocotb.test()
async def test_heavy_bit_stuffing_stress_payloads(dut):
    """Send worst-case bit-stuffing payloads (all 0x00, all 0xFF, alternating runs 0x00/0xFF) on TX & RX."""
    tb = CANTestbench(dut, bit_div=7)
    await tb.reset()
    await tb.apb_write(REG_BIT_DIV, 7)

    for fid, payload in [
        (0x000, [0x00] * 8),
        (0x7FF, [0xFF] * 8),
        (0x7C0, [0x00, 0xFF, 0x00, 0xFF, 0xF8, 0x07, 0xE0, 0x1F]),
    ]:
        await tb.apb_write(REG_INT_STAT, 0x1F)
        await tb.load_tx_and_request(frame_id=fid, data=payload, ide=False)
        dec = await tb.capture_dut_tx(send_ack=True)
        assert dec["data"] == payload and dec["id"] == fid

        acked, saw_err = await tb.peer_send_frame(frame_id=fid, data=payload, ide=False)
        assert acked and not saw_err
        assert (await tb.read_rx_frame())["data"] == payload
        await tb.apb_write(REG_CTRL, CTRL_ENABLE | CTRL_RX_RELEASE)


@cocotb.test()
async def test_acceptance_filter_acks_bus_but_filters_buffer(dut):
    """Non-matching IDs must still be ACKed on the CAN bus, while only matching IDs enter the RX buffer."""
    tb = CANTestbench(dut, bit_div=7)
    await tb.reset()
    await tb.apb_write(REG_BIT_DIV, 7)
    # Match IDs 0x200..0x20F (mask 0x7F0, id 0x200)
    await tb.apb_write(REG_FILTER_ID, 0x200)
    await tb.apb_write(REG_FILTER_MASK, 0x7F0)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)

    # Non-matching ID 0x305 -> MUST still ACK on bus, but RX_AVAIL remains 0!
    acked, saw_err = await tb.peer_send_frame(frame_id=0x305, data=[0xAA, 0xBB])
    assert acked and not saw_err, "Filtered-out valid frame must still be ACKed on the CAN bus!"
    assert ((await tb.apb_read(REG_STATUS)) & 0x2) == 0, "Filtered-out frame erroneously stored in RX buffer!"

    # Matching ID 0x20B -> ACKed AND stored in RX buffer!
    acked2, saw_err2 = await tb.peer_send_frame(frame_id=0x20B, data=[0xCC, 0xDD])
    assert acked2 and not saw_err2
    assert (await tb.apb_read(REG_STATUS)) & 0x2
    assert await tb.read_rx_frame() == {"id": 0x20B, "ide": False, "rtr": False, "dlc": 2, "data": [0xCC, 0xDD]}


@cocotb.test()
async def test_dlc_zero_and_dlc_gt_8_clamp(dut):
    """Verify DLC=0 (0 bytes) and DLC=12 (clamped to 8 data bytes, DLC preserved as 12) on TX & RX."""
    tb = CANTestbench(dut, bit_div=7)
    await tb.reset()
    await tb.apb_write(REG_BIT_DIV, 7)

    # DLC=0
    await tb.load_tx_and_request(frame_id=0x111, data=[], dlc=0)
    assert await tb.capture_dut_tx(send_ack=True) == {"id": 0x111, "ide": False, "rtr": False, "dlc": 0, "data": []}

    # DLC=12 (>8 -> transmits 8 bytes, reports dlc=12)
    d8 = [0x10 + i for i in range(8)]
    await tb.load_tx_and_request(frame_id=0x222, data=d8, dlc=12)
    assert await tb.capture_dut_tx(send_ack=True) == {"id": 0x222, "ide": False, "rtr": False, "dlc": 12, "data": d8}

    acked, saw_err = await tb.peer_send_frame(frame_id=0x333, data=d8, dlc=15)
    assert acked and not saw_err
    assert await tb.read_rx_frame() == {"id": 0x333, "ide": False, "rtr": False, "dlc": 15, "data": d8}
