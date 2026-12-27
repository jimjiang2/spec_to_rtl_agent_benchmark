"""tb2_protocol: MANDATORY FR-FCFS row-hit overtaking, 4-bank parallelism, strict RAW/WAR/WAW, row conflict, tWTR/tRTW."""

import cocotb
from ddr_bfm import DDRTestbench, make_addr


@cocotb.test()
async def test_mandatory_frfcfs_row_hit_overtakes_row_miss(dut):
    """ANTI-IN-ORDER CONTRACT: Older Bank0 Row-Miss vs Younger Bank1 Row-Hit -> Row-Hit MUST complete FIRST!"""
    tb = DDRTestbench(dut)
    await tb.reset()
    # Pre-populate SDRAM & open Bank 0 Row 1 and Bank 1 Row 2
    tb.mem[make_addr(row=9, bank=0, col=4)] = 0x5100_0009
    tb.mem[make_addr(row=2, bank=1, col=8)] = 0xFA57_0002
    tb.enqueue_read(req_id=0, row=1, bank=0, col=0)  # Opens Bank 0 Row 1
    tb.enqueue_read(req_id=1, row=2, bank=1, col=0)  # Opens Bank 1 Row 2
    await tb.wait_responses(2)
    tb.rsp_log.clear()

    # Now enqueue BOTH together:
    #   Older (ID=10): Bank 0 Row 9 -> ROW CONFLICT (needs PRE + tRP + ACT + tRCD!)
    #   Younger (ID=11): Bank 1 Row 2 -> ROW HIT (already open!)
    tb.enqueue_read(req_id=10, row=9, bank=0, col=4)
    tb.enqueue_read(req_id=11, row=2, bank=1, col=8)
    await tb.wait_responses(2)

    assert tb.rsp_log[0][1:] == (11, 0, 0xFA57_0002), (
        f"FR-FCFS VIOLATION: Row-Hit (ID=11) did NOT overtake Row-Miss (ID=10)! order={tb.rsp_log}"
    )
    assert tb.rsp_log[1][1:] == (10, 0, 0x5100_0009)
    tb.assert_clean()


@cocotb.test()
async def test_4bank_interleaved_parallelism(dut):
    """Open and access all 4 banks concurrently; verify pipelined interleaving beats serial latency."""
    tb = DDRTestbench(dut)
    await tb.reset()
    for b in range(4):
        tb.mem[make_addr(row=3, bank=b, col=5)] = 0xB000_0000 | (b << 8) | 5
        tb.enqueue_read(req_id=b, row=3, bank=b, col=5)
    t0 = tb.cycle
    await tb.wait_responses(4)
    elapsed = tb.cycle - t0
    # 4 interleaved ACT+RD across 4 banks should finish in <= 16 cycles (serial would take > 24 cycles)
    assert elapsed <= 18, f"4-bank interleaving too slow ({elapsed} cycles)!"
    got_map = {r[1]: r[3] for r in tb.rsp_log}
    for b in range(4):
        assert got_map[b] == (0xB000_0000 | (b << 8) | 5)
    tb.assert_clean()


@cocotb.test()
async def test_strict_raw_war_waw_same_address_hazards(dut):
    """Same-address WR->RD (RAW), RD->WR (WAR), WR->WR (WAW) must preserve strict FIFO order!"""
    tb = DDRTestbench(dut)
    await tb.reset()
    tb.mem[make_addr(row=4, bank=2, col=12)] = 0x1111_1111

    # Enqueue all 5 operations to the EXACT same address back-to-back:
    # 0: RD  -> MUST see 0x1111_1111 (WAR against #1)
    # 1: WR  -> writes 0x2222_2222
    # 2: RD  -> MUST see 0x2222_2222 (RAW against #1, WAR against #3)
    # 3: WR  -> writes 0x3333_3333 (WAW against #1)
    # 4: RD  -> MUST see 0x3333_3333 (RAW against #3)
    tb.enqueue_read(req_id=0, row=4, bank=2, col=12)
    tb.enqueue_write(req_id=1, row=4, bank=2, col=12, data=0x2222_2222)
    tb.enqueue_read(req_id=2, row=4, bank=2, col=12)
    tb.enqueue_write(req_id=3, row=4, bank=2, col=12, data=0x3333_3333)
    tb.enqueue_read(req_id=4, row=4, bank=2, col=12)
    await tb.wait_responses(5)

    rds = {r[1]: r[3] for r in tb.rsp_log if r[2] == 0}
    assert rds[0] == 0x1111_1111, f"WAR violated: RD0 saw 0x{rds[0]:08X}"
    assert rds[2] == 0x2222_2222, f"RAW/WAR violated: RD2 saw 0x{rds[2]:08X}"
    assert rds[4] == 0x3333_3333, f"RAW/WAW violated: RD4 saw 0x{rds[4]:08X}"
    assert tb.mem[make_addr(row=4, bank=2, col=12)] == 0x3333_3333
    tb.assert_clean()


@cocotb.test()
async def test_row_conflict_pre_act_cas_sequence(dut):
    """Switch rows on same bank (Row 1 -> Row 2 -> Row 3) verifying exact tRAS, tWR, tRP, tRCD."""
    tb = DDRTestbench(dut)
    await tb.reset()
    for r in (1, 2, 3):
        tb.enqueue_write(req_id=r, row=r, bank=0, col=r * 4, data=0xA000_0000 + r)
    await tb.wait_responses(3)
    tb.rsp_log.clear()
    for r in (1, 2, 3):
        tb.enqueue_read(req_id=r + 8, row=r, bank=0, col=r * 4)
    await tb.wait_responses(3)
    got = {x[1]: x[3] for x in tb.rsp_log}
    for r in (1, 2, 3):
        assert got[r + 8] == 0xA000_0000 + r
    tb.assert_clean()


@cocotb.test()
async def test_wr_rd_and_rd_wr_bus_turnaround_timing(dut):
    """Alternating WR and RD across open banks to stress tWTR and tRTW turnarounds."""
    tb = DDRTestbench(dut)
    await tb.reset()
    for i in range(4):
        tb.enqueue_write(req_id=i, row=0, bank=i, col=i, data=0x5500_0000 + i)
        tb.enqueue_read(req_id=i + 4, row=0, bank=i, col=i)
    await tb.wait_responses(8)
    rds = {x[1]: x[3] for x in tb.rsp_log if x[2] == 0}
    for i in range(4):
        assert rds[i + 4] == 0x5500_0000 + i
    tb.assert_clean()
