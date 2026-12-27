"""tb4_stress_rand: 40+ randomized 11b/29b Data/Remote TX & RX frames with filter checks & error recovery."""

import random
import cocotb
from common.tb_utils import get_seed
from can_bfm import (
    CANTestbench,
    CTRL_ENABLE,
    CTRL_RX_RELEASE,
    INT_RX_EVT,
    INT_TX_DONE,
    REG_BIT_DIV,
    REG_CTRL,
    REG_ERR_CNT,
    REG_FILTER_ID,
    REG_FILTER_MASK,
    REG_INT_STAT,
    REG_STATUS,
)


@cocotb.test()
async def test_random_30_tx_and_rx_mixed_frames(dut):
    """30 randomized 11-bit & 29-bit Data/Remote TX and RX frames verified against Python golden CAN 2.0B codec."""
    rng = random.Random(get_seed())
    tb = CANTestbench(dut, bit_div=7)
    await tb.reset()
    await tb.apb_write(REG_BIT_DIV, 7)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)

    for step in range(30):
        ide = rng.choice([False, True])
        rtr = rng.random() < 0.2
        fid = rng.randint(0, 0x1FFFFFFF if ide else 0x7FF)
        dlc = rng.randint(0, 8)
        data = [] if rtr else [rng.randint(0, 255) for _ in range(dlc)]

        await tb.apb_write(REG_INT_STAT, 0x1F)
        if rng.random() < 0.5:
            await tb.load_tx_and_request(frame_id=fid, data=data, ide=ide, rtr=rtr, dlc=dlc)
            dec = await tb.capture_dut_tx(send_ack=True)
            assert dec == {"id": fid, "ide": ide, "rtr": rtr, "dlc": dlc, "data": data}, (
                f"step {step} TX mismatch: got={dec}"
            )
            assert (await tb.apb_read(REG_INT_STAT)) & INT_TX_DONE
        else:
            acked, saw_err = await tb.peer_send_frame(frame_id=fid, data=data, ide=ide, rtr=rtr, dlc=dlc)
            assert acked and not saw_err, f"step {step} RX failed (acked={acked}, err={saw_err})"
            got = await tb.read_rx_frame()
            assert got == {"id": fid, "ide": ide, "rtr": rtr, "dlc": dlc, "data": data}, (
                f"step {step} RX mismatch: got={got}"
            )
            await tb.apb_write(REG_CTRL, CTRL_ENABLE | CTRL_RX_RELEASE)

    assert await tb.apb_read(REG_ERR_CNT) == 0


@cocotb.test()
async def test_random_filtered_rx_with_error_recovery(dut):
    """20 randomized frames with acceptance filtering and occasional bad-CRC frames verifying REC increment & decrement."""
    rng = random.Random(get_seed() + 42)
    tb = CANTestbench(dut, bit_div=7)
    await tb.reset()
    await tb.apb_write(REG_BIT_DIV, 7)
    # Accept frames with bit[0] == 0
    await tb.apb_write(REG_FILTER_ID, 0x0)
    await tb.apb_write(REG_FILTER_MASK, 0x1)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)

    exp_rec = 0
    for step in range(20):
        ide = rng.choice([False, True])
        fid = rng.randint(0, 0x1FFFFFFF if ide else 0x7FF)
        dlc = rng.randint(0, 8)
        data = [rng.randint(0, 255) for _ in range(dlc)]
        bad_crc = (rng.random() < 0.25)

        await tb.apb_write(REG_INT_STAT, 0x1F)
        acked, saw_err = await tb.peer_send_frame(frame_id=fid, data=data, ide=ide, corrupt_crc=bad_crc)
        if bad_crc:
            assert not acked and saw_err
            exp_rec = min(255, exp_rec + 8)
        else:
            assert acked and not saw_err
            exp_rec = 127 if exp_rec > 127 else max(0, exp_rec - 1)
            if (fid & 1) == 0:
                assert (await tb.apb_read(REG_STATUS)) & 0x2
                assert (await tb.read_rx_frame())["data"] == data
                await tb.apb_write(REG_CTRL, CTRL_ENABLE | CTRL_RX_RELEASE)
            else:
                assert ((await tb.apb_read(REG_STATUS)) & 0x2) == 0

        got_rec = (await tb.apb_read(REG_ERR_CNT)) >> 16
        assert got_rec == exp_rec, f"step {step} REC mismatch: got={got_rec}, exp={exp_rec}"
