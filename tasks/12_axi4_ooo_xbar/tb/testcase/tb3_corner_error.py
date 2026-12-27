"""tb3_corner_error: 4-deep outstanding saturation, heavy backpressure stability, SLVERR+DECERR, async reset."""

import random
import cocotb
from xbar_bfm import RESP_DECERR, RESP_OKAY, RESP_SLVERR, XbarTestbench


@cocotb.test()
async def test_4deep_outstanding_saturation_and_drain(dut):
    """Master 0 issues 6 different-ID reads while Slave 2 is frozen -> 4 accepted, 5th stalls until drain."""
    tb = XbarTestbench(dut)
    await tb.reset()
    tb.slaves[2].hold_rd = True
    for i in range(6):
        tb.slaves[2].mem[0x0002_0000 + i * 4] = 0x5000 + i
        tb.masters[0].enqueue_read(arid=i, addr=0x0002_0000 + i * 4, nbeats=1)

    for _ in range(25):
        await tb.step_cycle()
    # Exactly MAX_OUTSTANDING=4 ARs accepted while R is frozen (2 still queued in master)
    assert len(tb.masters[0].ar_q) == 2, f"Expected 4 accepted / 2 queued, got {len(tb.masters[0].ar_q)} queued"

    tb.slaves[2].hold_rd = False
    for _ in range(60):
        await tb.step_cycle()
        if len(tb.masters[0].r_completed) == 6:
            break
    assert len(tb.masters[0].r_completed) == 6
    tb.assert_clean()


@cocotb.test()
async def test_heavy_backpressure_axi_stability(dut):
    """Randomly stall AWREADY, WREADY, ARREADY, BREADY, RREADY across all 4x4 ports and verify zero stability violations."""
    tb = XbarTestbench(dut)
    await tb.reset()
    rng = random.Random(120302)
    for mp in tb.masters:
        mp.rng = rng
        mp.bready_prob = 0.4
        mp.rready_prob = 0.4
    for sp in tb.slaves:
        sp.rng = rng
        sp.aw_ready_prob = 0.45
        sp.w_ready_prob = 0.45
        sp.ar_ready_prob = 0.45
        sp.rd_latency = 3
        sp.wr_latency = 3

    for m in range(4):
        for k in range(3):
            s = (m + k) % 4
            addr = (s << 16) + 0x0200 + m * 32 + k * 8
            tb.masters[m].enqueue_write(awid=k + 1, addr=addr, data_list=[0xA000 + m * 16 + k, 0xB000 + m * 16 + k])
            tb.masters[m].enqueue_read(arid=k + 5, addr=addr, nbeats=2)

    for _ in range(600):
        await tb.step_cycle()
        if all(len(mp.b_log) == 3 and len(mp.r_completed) == 3 for mp in tb.masters):
            break
    assert all(len(mp.b_log) == 3 and len(mp.r_completed) == 3 for mp in tb.masters)
    tb.assert_clean()


@cocotb.test()
async def test_slverr_and_decerr_isolation(dut):
    """SLVERR on Slave 1 and DECERR on unmapped address do not corrupt OKAY traffic on other masters."""
    tb = XbarTestbench(dut)
    await tb.reset()
    tb.slaves[1].err_addrs.add(0x0001_0008)
    tb.slaves[0].mem[0x0000_0008] = 0x1234_5678

    tb.masters[0].enqueue_read(arid=1, addr=0x0000_0008, nbeats=1)  # OKAY
    tb.masters[1].enqueue_read(arid=2, addr=0x0001_0008, nbeats=1)  # SLVERR
    tb.masters[2].enqueue_read(arid=3, addr=0x0006_0008, nbeats=2)  # DECERR
    tb.masters[3].enqueue_write(awid=4, addr=0x0001_0008, data_list=[0xDEAD])  # SLVERR

    for _ in range(60):
        await tb.step_cycle()
        if (tb.masters[0].r_completed and tb.masters[1].r_completed
                and tb.masters[2].r_completed and tb.masters[3].b_log):
            break

    assert tb.masters[0].r_completed[0][1:] == (1, [(0x1234_5678, RESP_OKAY)])
    assert tb.masters[1].r_completed[0][1:] == (2, [(0, RESP_SLVERR)])
    assert tb.masters[2].r_completed[0][1:] == (3, [(0, RESP_DECERR), (0, RESP_DECERR)])
    assert tb.masters[3].b_log[0][1:] == (4, RESP_SLVERR)
    tb.assert_clean()


@cocotb.test()
async def test_mid_traffic_async_reset_recovery(dut):
    """Assert async reset mid-burst across 4 masters and verify clean post-reset operation."""
    tb = XbarTestbench(dut)
    await tb.reset()
    tb.slaves[0].hold_rd = True
    for m in range(4):
        tb.masters[m].enqueue_write(awid=m, addr=(m << 16) + 0x10, data_list=[1, 2, 3, 4])
        tb.masters[m].enqueue_read(arid=m, addr=0x0000_0010, nbeats=4)
    for _ in range(8):
        await tb.step_cycle()

    tb.slaves[0].hold_rd = False
    await tb.reset()
    tb.masters[2].enqueue_write(awid=0xE, addr=0x0003_0040, data_list=[0xCAFE_1234])
    for _ in range(30):
        await tb.step_cycle()
        if tb.masters[2].b_log:
            break
    assert tb.masters[2].b_log[0][1:] == (0xE, RESP_OKAY)
    tb.masters[0].enqueue_read(arid=0xF, addr=0x0003_0040, nbeats=1)
    for _ in range(30):
        await tb.step_cycle()
        if tb.masters[0].r_completed:
            break
    assert tb.masters[0].r_completed[0][1:] == (0xF, [(0xCAFE_1234, RESP_OKAY)])
    tb.assert_clean()
