"""tb2_protocol: 4x4 parallel concurrency, MANDATORY diff-ID OOO overtaking, strict same-ID ordering, RR fairness, W-order."""

import cocotb
from xbar_bfm import RESP_OKAY, XbarTestbench


@cocotb.test()
async def test_true_4x4_parallel_concurrency(dut):
    """All 4 masters simultaneously access disjoint slaves (M0->S0, M1->S1, M2->S2, M3->S3) in parallel!"""
    tb = XbarTestbench(dut)
    await tb.reset()
    for k in range(4):
        tb.masters[k].enqueue_write(awid=k, addr=(k << 16) + 0x20, data_list=[0x100 + k, 0x200 + k, 0x300 + k, 0x400 + k])
    t0 = tb.cycle
    for _ in range(40):
        await tb.step_cycle()
        if all(len(tb.masters[k].b_log) == 1 for k in range(4)):
            break
    elapsed = tb.cycle - t0
    assert all(len(tb.masters[k].b_log) == 1 for k in range(4))
    # 4 parallel 4-beat bursts must finish well under 18 cycles (a serial crossbar would take >25 cycles!)
    assert elapsed <= 18, f"4x4 parallel traffic too slow ({elapsed} cycles) — crossbar is serializing disjoint slaves!"
    tb.assert_clean()


@cocotb.test()
async def test_mandatory_different_id_ooo_read_and_write_overtaking(dut):
    """ANTI-BLOCKING CONTRACT: Slow Slave 1 is FROZEN; different-ID Read & Write to Fast Slave 0 MUST overtake it!"""
    tb = XbarTestbench(dut)
    await tb.reset()
    tb.slaves[0].mem[0x0000_0040] = 0xFA57_0001
    tb.slaves[1].mem[0x0001_0040] = 0x5100_0002

    # --- 1) Out-of-Order READ overtaking ---
    tb.slaves[1].hold_rd = True
    tb.masters[0].enqueue_read(arid=1, addr=0x0001_0040, nbeats=1)  # Slow slave, ID=1
    tb.masters[0].enqueue_read(arid=2, addr=0x0000_0040, nbeats=1)  # Fast slave, DIFFERENT ID=2!

    for _ in range(30):
        await tb.step_cycle()
        if tb.masters[0].r_completed:
            break

    # While Slave 1 is STILL frozen, ID=2 MUST HAVE ALREADY COMPLETED!
    assert len(tb.masters[0].r_completed) == 1, (
        "Different-ID fast read (ARID=2 -> S0) failed to overtake frozen slow read (ARID=1 -> S1)!"
    )
    assert tb.masters[0].r_completed[0][1] == 2
    assert tb.masters[0].r_completed[0][2] == [(0xFA57_0001, RESP_OKAY)]

    # Now release Slow Slave 1 -> ID=1 completes second!
    tb.slaves[1].hold_rd = False
    for _ in range(30):
        await tb.step_cycle()
        if len(tb.masters[0].r_completed) == 2:
            break
    assert len(tb.masters[0].r_completed) == 2
    assert tb.masters[0].r_completed[1][1] == 1
    assert tb.masters[0].r_completed[1][2] == [(0x5100_0002, RESP_OKAY)]

    # --- 2) Out-of-Order WRITE overtaking ---
    tb.slaves[1].hold_wr = True
    tb.masters[0].enqueue_write(awid=3, addr=0x0001_0080, data_list=[0x1111_2222])  # Slow slave B, ID=3
    tb.masters[0].enqueue_write(awid=4, addr=0x0000_0080, data_list=[0x3333_4444])  # Fast slave B, DIFFERENT ID=4!

    for _ in range(30):
        await tb.step_cycle()
        if tb.masters[0].b_log:
            break

    assert len(tb.masters[0].b_log) == 1, (
        "Different-ID fast write (AWID=4 -> S0) failed to overtake frozen slow write (AWID=3 -> S1)!"
    )
    assert tb.masters[0].b_log[0][1:] == (4, RESP_OKAY)

    tb.slaves[1].hold_wr = False
    for _ in range(30):
        await tb.step_cycle()
        if len(tb.masters[0].b_log) == 2:
            break
    assert len(tb.masters[0].b_log) == 2
    assert tb.masters[0].b_log[1][1:] == (3, RESP_OKAY)
    tb.assert_clean()


@cocotb.test()
async def test_strict_same_id_ordering_across_slaves(dut):
    """AXI4 ORDERING RULE: Same-ID Read (and Write) to Fast S0 MUST NOT overtake earlier Same-ID to Frozen S1!"""
    tb = XbarTestbench(dut)
    await tb.reset()
    tb.slaves[0].mem[0x0000_0100] = 0xBBBB_2222
    tb.slaves[1].mem[0x0001_0100] = 0xAAAA_1111

    # --- Same-ID Read ---
    tb.slaves[1].hold_rd = True
    tb.masters[1].enqueue_read(arid=7, addr=0x0001_0100, nbeats=1)  # Older, ID=7 -> S1 (frozen)
    tb.masters[1].enqueue_read(arid=7, addr=0x0000_0100, nbeats=1)  # Younger, SAME ID=7 -> S0 (fast!)

    for _ in range(25):
        await tb.step_cycle()
    assert len(tb.masters[1].r_completed) == 0, (
        "AXI4 VIOLATION: Younger same-ID read (S0) overtook older frozen same-ID read (S1)!"
    )

    tb.slaves[1].hold_rd = False
    for _ in range(40):
        await tb.step_cycle()
        if len(tb.masters[1].r_completed) == 2:
            break
    assert len(tb.masters[1].r_completed) == 2
    assert tb.masters[1].r_completed[0][2] == [(0xAAAA_1111, RESP_OKAY)]
    assert tb.masters[1].r_completed[1][2] == [(0xBBBB_2222, RESP_OKAY)]

    # --- Same-ID Write ---
    tb.slaves[1].hold_wr = True
    tb.masters[1].enqueue_write(awid=6, addr=0x0001_0104, data_list=[0xDEAD_0001])
    tb.masters[1].enqueue_write(awid=6, addr=0x0000_0104, data_list=[0xDEAD_0002])
    for _ in range(25):
        await tb.step_cycle()
    assert len(tb.masters[1].b_log) == 0, (
        "AXI4 VIOLATION: Younger same-ID write (S0) returned B before older frozen same-ID write (S1)!"
    )
    tb.slaves[1].hold_wr = False
    for _ in range(40):
        await tb.step_cycle()
        if len(tb.masters[1].b_log) == 2:
            break
    assert len(tb.masters[1].b_log) == 2
    assert tb.slaves[1].mem[0x0001_0104] == 0xDEAD_0001
    assert tb.slaves[0].mem[0x0000_0104] == 0xDEAD_0002
    tb.assert_clean()


@cocotb.test()
async def test_multimaster_fair_round_robin_contention(dut):
    """All 4 masters hammer Slave 0 continuously -> no master may be starved."""
    tb = XbarTestbench(dut)
    await tb.reset()
    for m in range(4):
        for i in range(4):
            tb.masters[m].enqueue_read(arid=i, addr=0x0000_0000 + m * 4, nbeats=1)

    for _ in range(120):
        await tb.step_cycle()
        if all(len(tb.masters[m].r_completed) == 4 for m in range(4)):
            break
    assert all(len(tb.masters[m].r_completed) == 4 for m in range(4))
    # First 4 grants at Slave 0 must include at least 3 distinct masters (round-robin fairness)
    assert len(set(tb.slaves[0].ar_master_log[:4])) >= 3, (
        f"Unfair arbitration at Slave 0: {tb.slaves[0].ar_master_log[:8]}"
    )
    tb.assert_clean()


@cocotb.test()
async def test_w_channel_strict_aw_order_under_contention(dut):
    """All 4 masters simultaneously send 4-beat write bursts to Slave 3; verify zero W-beat corruption or cross-mixing."""
    tb = XbarTestbench(dut)
    await tb.reset()
    for m in range(4):
        base = 0x0003_0100 + m * 0x20
        vals = [((m + 1) << 28) | i for i in range(4)]
        tb.masters[m].enqueue_write(awid=m + 1, addr=base, data_list=vals)

    for _ in range(120):
        await tb.step_cycle()
        if all(len(tb.masters[m].b_log) == 1 for m in range(4)):
            break
    assert all(len(tb.masters[m].b_log) == 1 for m in range(4))
    for m in range(4):
        base = 0x0003_0100 + m * 0x20
        for i in range(4):
            assert tb.slaves[3].mem[base + i * 4] == (((m + 1) << 28) | i)
    tb.assert_clean()
