"""tb3_corner_error: Bitwise arbitration + seamless RX, stuff/CRC errors, TEC->Passive->BusOff & recovery, listen-only, reset."""

import cocotb
from common.tb_utils import safe_int
from can_bfm import (
    CANTestbench,
    CTRL_ENABLE,
    CTRL_LISTEN_ONLY,
    CTRL_ONE_SHOT,
    INT_ARB_LOST,
    INT_BUS_OFF,
    INT_ERR,
    INT_RX_EVT,
    INT_TX_DONE,
    REG_BIT_DIV,
    REG_CTRL,
    REG_ERR_CNT,
    REG_INT_EN,
    REG_INT_STAT,
    REG_STATUS,
    encode_can_frame,
)


@cocotb.test()
async def test_arbitration_lost_and_seamless_rx_takeover(dut):
    """DUT transmits lower-priority ID 0x350 while peer transmits higher-priority ID 0x120 simultaneously;
    DUT must lose arbitration cleanly, receive 0x120 seamlessly (and ACK it!), and set ARB_LOST."""
    tb = CANTestbench(dut, bit_div=7)
    await tb.reset()
    await tb.apb_write(REG_BIT_DIV, 7)

    # DUT starts transmitting ID=0x350 (ONE_SHOT so we check arb-loss cleanly before retry)
    await tb.load_tx_and_request(
        frame_id=0x350, data=[0xAA, 0xBB], ctrl_flags=CTRL_ENABLE | CTRL_ONE_SHOT
    )

    # Wait until DUT drives SOF (0) with bounded timeout
    found_sof = False
    for _ in range(200):
        if safe_int(dut.dut_tx) == 0:
            found_sof = True
            break
        await tb.step_cycle()
    assert found_sof, "Timed out waiting for DUT SOF during arbitration test"

    win_data = [0xDE, 0xAD, 0x42]
    bits_win, _ = encode_can_frame(frame_id=0x120, data=win_data, ide=False)
    # Drive winning peer frame starting from SOF (bit 0) synchronously with DUT
    for b in bits_win:
        dut.peer_tx.value = b
        for _ in range(tb.bit_period):
            await tb.step_cycle()

    # ACK_SLOT: peer releases to 1; DUT (having switched to RX!) MUST drive dominant 0 ACK!
    dut.peer_tx.value = 1
    dut_acked = False
    for c in range(tb.bit_period):
        await tb.step_cycle()
        if c == tb.sample_pt and safe_int(dut.dut_tx) == 0:
            dut_acked = True

    # ACK_DELIM + EOF + IFS
    for _ in range(11 * tb.bit_period):
        await tb.step_cycle()

    assert dut_acked, "DUT failed to ACK winning frame after arbitration loss!"
    ist = await tb.apb_read(REG_INT_STAT)
    assert (ist & INT_ARB_LOST) != 0, f"Expected INT_ARB_LOST set, INT_STAT=0x{ist:02X}"
    assert (ist & INT_RX_EVT) != 0, "Expected winning frame received into RX buffer!"
    assert (ist & INT_TX_DONE) == 0
    got = await tb.read_rx_frame()
    assert got == {"id": 0x120, "ide": False, "rtr": False, "dlc": 3, "data": win_data}, (
        f"Seamless RX takeover corrupted winning frame: {got}"
    )


@cocotb.test()
async def test_rx_stuff_and_crc_error_active_flag(dut):
    """Inject RX stuff error and RX CRC error; verify no ACK, Active Error Flag driven, REC increments, LAST_ERR set."""
    tb = CANTestbench(dut, bit_div=7)
    await tb.reset()
    await tb.apb_write(REG_BIT_DIV, 7)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)

    # 1. CRC-15 Error
    acked, saw_err = await tb.peer_send_frame(frame_id=0x101, data=[0x12, 0x34], corrupt_crc=True)
    assert not acked, "DUT must NOT ACK frame with bad CRC-15!"
    assert saw_err, "Error-Active DUT must drive 6-bit dominant Active Error Flag on CRC error!"
    ist = await tb.apb_read(REG_INT_STAT)
    assert (ist & INT_ERR) and ((ist >> 5) & 0x7) == 2, f"Expected LAST_ERR=2 (CRC), got INT_STAT=0x{ist:02X}"
    rec1 = (await tb.apb_read(REG_ERR_CNT)) >> 16
    assert rec1 == 8, f"Expected REC=8 after 1 RX error, got {rec1}"

    # 2. Stuff Error
    await tb.apb_write(REG_INT_STAT, 0x1F)
    acked2, saw_err2 = await tb.peer_send_frame(frame_id=0x102, data=[0x55, 0x66], inject_stuff_err_at=8)
    assert saw_err2, "Error-Active DUT must drive Active Error Flag on stuff error!"
    ist2 = await tb.apb_read(REG_INT_STAT)
    assert (ist2 & INT_ERR) and ((ist2 >> 5) & 0x7) == 1, f"Expected LAST_ERR=1 (Stuff), got INT_STAT=0x{ist2:02X}"
    rec2 = (await tb.apb_read(REG_ERR_CNT)) >> 16
    assert rec2 == 16, f"Expected REC=16 after 2 RX errors, got {rec2}"


@cocotb.test()
async def test_tec_escalation_active_passive_busoff_and_recovery(dut):
    """Deny ACK repeatedly (ONE_SHOT) to escalate TEC: Active -> Passive (>=128) -> Bus-Off (256), then recover after 128 recessive bits."""
    tb = CANTestbench(dut, bit_div=7)
    await tb.reset()
    await tb.apb_write(REG_BIT_DIV, 7)
    await tb.apb_write(REG_INT_EN, INT_BUS_OFF)

    # 16 ACK errors -> TEC = 128 -> Error Passive (ERR_STATE = 1)
    for k in range(16):
        await tb.apb_write(REG_INT_STAT, 0x1F)
        await tb.load_tx_and_request(frame_id=0x100, data=[], dlc=0, ctrl_flags=CTRL_ENABLE | CTRL_ONE_SHOT)
        await tb.capture_dut_tx(send_ack=False)

    tec_mid = (await tb.apb_read(REG_ERR_CNT)) & 0x1FF
    err_st_mid = ((await tb.apb_read(REG_STATUS)) >> 3) & 0x3
    assert tec_mid == 128, f"Expected TEC=128 after 16 ACK errors, got {tec_mid}"
    assert err_st_mid == 1, f"Expected ERR_STATE=1 (Error Passive), got {err_st_mid}"

    # 16 more ACK errors -> TEC = 256 -> Bus-Off (ERR_STATE = 2, BUS_OFF_EVT=1, irq=1)
    for k in range(16):
        await tb.apb_write(REG_INT_STAT, 0x1F)
        await tb.load_tx_and_request(frame_id=0x100, data=[], dlc=0, ctrl_flags=CTRL_ENABLE | CTRL_ONE_SHOT)
        await tb.capture_dut_tx(send_ack=False)

    tec_bo = (await tb.apb_read(REG_ERR_CNT)) & 0x1FF
    err_st_bo = ((await tb.apb_read(REG_STATUS)) >> 3) & 0x3
    assert tec_bo == 256 and err_st_bo == 2, f"Expected Bus-Off (TEC=256, state=2), got TEC={tec_bo}, state={err_st_bo}"
    assert (await tb.apb_read(REG_INT_STAT)) & INT_BUS_OFF
    assert safe_int(dut.irq) == 1
    assert safe_int(dut.dut_tx) == 1

    # Hold bus recessive for 130 bit-times -> automatic Bus-Off recovery to Error Active (TEC=0, REC=0)!
    dut.peer_tx.value = 1
    for _ in range(132 * tb.bit_period):
        await tb.step_cycle()

    assert ((await tb.apb_read(REG_STATUS)) >> 3) & 0x3 == 0, "Failed to recover from Bus-Off after 128 recessive bits!"
    assert await tb.apb_read(REG_ERR_CNT) == 0

    # Verify clean TX works immediately after Bus-Off recovery!
    await tb.apb_write(REG_INT_STAT, 0x1F)
    await tb.load_tx_and_request(frame_id=0x234, data=[0x5A], ctrl_flags=CTRL_ENABLE)
    dec = await tb.capture_dut_tx(send_ack=True)
    assert dec == {"id": 0x234, "ide": False, "rtr": False, "dlc": 1, "data": [0x5A]}


@cocotb.test()
async def test_listen_only_mode_receives_without_acking(dut):
    """In LISTEN_ONLY mode, DUT receives valid frames into RX buffer without ever driving dominant ACK."""
    tb = CANTestbench(dut, bit_div=7)
    await tb.reset()
    await tb.apb_write(REG_BIT_DIV, 7)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE | CTRL_LISTEN_ONLY)

    acked, saw_err = await tb.peer_send_frame(frame_id=0x444, data=[0x77, 0x88])
    assert not acked, "LISTEN_ONLY node must NEVER drive dominant ACK!"
    assert not saw_err
    assert await tb.read_rx_frame() == {"id": 0x444, "ide": False, "rtr": False, "dlc": 2, "data": [0x77, 0x88]}


@cocotb.test()
async def test_mid_frame_async_reset_recovery(dut):
    """Assert async reset mid-TX-frame; verify immediate recessive can_tx=1 and clean post-reset TX."""
    tb = CANTestbench(dut, bit_div=7)
    await tb.reset()
    await tb.apb_write(REG_BIT_DIV, 7)
    await tb.load_tx_and_request(frame_id=0x000, data=[0x00, 0x00])
    for _ in range(20):
        await tb.step_cycle()

    dut.rst_n.value = 0
    await tb.step_cycle()
    assert safe_int(dut.dut_tx) == 1
    assert safe_int(dut.irq) == 0

    await tb.reset()
    await tb.apb_write(REG_BIT_DIV, 7)
    await tb.load_tx_and_request(frame_id=0x1A2, data=[0x99])
    assert await tb.capture_dut_tx(send_ack=True) == {"id": 0x1A2, "ide": False, "rtr": False, "dlc": 1, "data": [0x99]}
