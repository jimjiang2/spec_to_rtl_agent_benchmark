"""tb3_corner_error: Periodic Auto-Refresh under load, queue saturation + rsp_ready backpressure, thrashing, reset."""

import random
import cocotb
from ddr_bfm import DDRTestbench, T_REFI


@cocotb.test()
async def test_periodic_auto_refresh_under_continuous_load(dut):
    """Saturate controller for ~320 cycles (> 2x T_REFI); verify >= 2 clean CMD_REFs within bounded latency!"""
    tb = DDRTestbench(dut)
    await tb.reset()
    total = 80
    for i in range(total):
        tb.enqueue_write(req_id=i & 0xF, row=i % 4, bank=i & 3, col=i, data=0x9000 + i)
    await tb.wait_responses(total, max_cycles=1500)
    # Run enough extra cycles to guarantee >= 2 refresh intervals if traffic finished fast
    while tb.cycle < 2 * T_REFI + 60:
        await tb.step_cycle()

    assert len(tb.ref_cycles) >= 2, f"Refresh starvation! Only {len(tb.ref_cycles)} CMD_REFs in {tb.cycle} cycles"
    assert tb.ref_cycles[0] <= T_REFI + 40, f"First refresh too late: t={tb.ref_cycles[0]}"
    gap = tb.ref_cycles[1] - tb.ref_cycles[0]
    assert gap <= T_REFI + 40, f"Refresh interval gap too large: {gap}"
    tb.assert_clean()


@cocotb.test()
async def test_queue_saturation_and_heavy_rsp_backpressure(dut):
    """Fill 8-entry queue completely while stalling rsp_ready heavily -> ZERO dropped reads & exact stability."""
    tb = DDRTestbench(dut)
    await tb.reset()
    rng = random.Random(130302)
    tb.rng = rng
    tb.rsp_ready_prob = 0.25  # 75% response stall!

    # Write 24 words then read all 24 back under heavy rsp_ready backpressure
    for i in range(24):
        tb.enqueue_write(req_id=i & 0xF, row=i % 3, bank=i & 3, col=i, data=0xCA00_0000 + i)
    await tb.wait_responses(24, max_cycles=1500)
    tb.rsp_log.clear()

    for i in range(24):
        tb.enqueue_read(req_id=i & 0xF, row=i % 3, bank=i & 3, col=i)
    await tb.wait_responses(24, max_cycles=1500)
    got_vals = sorted([r[3] for r in tb.rsp_log])
    exp_vals = [0xCA00_0000 + i for i in range(24)]
    assert got_vals == exp_vals, "Lost or corrupted read data under heavy rsp_ready backpressure!"
    tb.assert_clean()


@cocotb.test()
async def test_single_bank_row_thrashing(dut):
    """Hammer Bank 0 with 16 alternating different rows to stress PRE/ACT/tRAS/tRP/tWR edge cases."""
    tb = DDRTestbench(dut)
    await tb.reset()
    for i in range(16):
        tb.enqueue_write(req_id=i & 0xF, row=i, bank=0, col=i, data=0x7700_0000 + i)
    await tb.wait_responses(16, max_cycles=1000)
    tb.rsp_log.clear()
    for i in range(16):
        tb.enqueue_read(req_id=i & 0xF, row=i, bank=0, col=i)
    await tb.wait_responses(16, max_cycles=1000)
    assert sorted([r[3] for r in tb.rsp_log]) == [0x7700_0000 + i for i in range(16)]
    tb.assert_clean()


@cocotb.test()
async def test_mid_traffic_async_reset_recovery(dut):
    """Assert async reset mid-ACT/RD pipeline and confirm clean post-reset timing & operation."""
    tb = DDRTestbench(dut)
    await tb.reset()
    for i in range(8):
        tb.enqueue_write(req_id=i, row=i % 2, bank=i & 3, col=i, data=0x3333_0000 + i)
    for _ in range(10):
        await tb.step_cycle()

    await tb.reset()
    tb.enqueue_write(req_id=5, row=7, bank=3, col=9, data=0xBEEF_CAFE)
    tb.enqueue_read(req_id=6, row=7, bank=3, col=9)
    await tb.wait_responses(2)
    assert tb.rsp_log[1][1:] == (6, 0, 0xBEEF_CAFE)
    tb.assert_clean()
