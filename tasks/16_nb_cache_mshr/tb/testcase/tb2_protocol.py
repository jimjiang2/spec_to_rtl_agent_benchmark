"""tb2_protocol: MANDATORY Hit-Under-Miss, OOO Miss-Under-Miss, MSHR Coalescing + St->Ld, WB Coherency, Same-Set."""

import cocotb
from nb_cache_bfm import NBCacheTestbench


@cocotb.test()
async def test_mandatory_hit_under_miss(dut):
    """ANTI-BLOCKING CONTRACT: Freeze AXI R on Miss #1; 4 Hits to resident lines MUST complete BEFORE Miss #1 returns!"""
    tb = NBCacheTestbench(dut)
    await tb.reset()
    # Pre-load 2 resident lines into Set 1 and Set 2
    tb.mem[0x0000_0010] = 0x1111_1111
    tb.mem[0x0000_0020] = 0x2222_2222
    tb.mem[0x0000_0030] = 0x3333_3333  # Cold line in Set 3
    tb.enqueue_load(req_id=0, addr=0x0000_0010)
    tb.enqueue_load(req_id=1, addr=0x0000_0020)
    await tb.wait_responses(2)
    tb.cpu_rsp_log.clear()

    # Freeze AXI R completely! Issue Cold Miss to Set 3 (ID=10), then 4 Hits to Set 1 & Set 2 (ID=11..14)!
    tb.hold_r = True
    tb.enqueue_load(req_id=10, addr=0x0000_0030)                         # MISS (frozen on AXI!)
    tb.enqueue_load(req_id=11, addr=0x0000_0010)                         # HIT
    tb.enqueue_store(req_id=12, addr=0x0000_0020, wdata=0xCAFE_0020)     # HIT (dirty)
    tb.enqueue_load(req_id=13, addr=0x0000_0020)                         # HIT (reads 0xCAFE_0020!)
    tb.enqueue_load(req_id=14, addr=0x0000_0010)                         # HIT

    for _ in range(35):
        await tb.step_cycle()
        if len(tb.cpu_rsp_log) >= 4:
            break

    # While AXI R is STILL frozen, ALL 4 HITS MUST HAVE ALREADY COMPLETED!
    assert len(tb.cpu_rsp_log) == 4, (
        f"HIT-UNDER-MISS VIOLATION: only {len(tb.cpu_rsp_log)}/4 hits completed while Miss #1 was frozen!"
    )
    assert [r[1] for r in tb.cpu_rsp_log] == [11, 12, 13, 14]
    assert tb.cpu_rsp_log[0][3] == 0x1111_1111
    assert tb.cpu_rsp_log[2][3] == 0xCAFE_0020

    # Release AXI R -> Miss #1 (ID=10) completes cleanly!
    tb.hold_r = False
    await tb.wait_responses(5)
    assert tb.cpu_rsp_log[4][1:] == (10, 0, 0x3333_3333)
    tb.assert_clean()


@cocotb.test()
async def test_mandatory_miss_under_miss_and_ooo_axi_returns(dut):
    """Issue 4 concurrent misses across Sets 0..3 -> ALL 4 ARs must fire before R returns, then R returns IN REVERSE!"""
    tb = NBCacheTestbench(dut)
    await tb.reset()
    addrs = [0x0000_0100, 0x0000_0110, 0x0000_0120, 0x0000_0130]  # Sets 0, 1, 2, 3
    for i, a in enumerate(addrs):
        for w in range(4):
            tb.mem[a + w * 4] = 0xD000_0000 | (i << 8) | w

    tb.hold_r = True
    tb.reverse_r_order = True
    for i, a in enumerate(addrs):
        tb.enqueue_load(req_id=i + 1, addr=a + i * 4)

    for _ in range(25):
        await tb.step_cycle()
        if len(tb.ar_log) == 4:
            break

    assert len(tb.ar_log) == 4, (
        f"MISS-UNDER-MISS VIOLATION: expected 4 concurrent AXI ARs before R returns, got {len(tb.ar_log)}!"
    )
    # Distinct ARIDs for all 4 concurrent misses!
    assert len({e[1] for e in tb.ar_log}) == 4, f"Expected 4 distinct ARIDs, got {tb.ar_log}"

    # Release R in reverse/interleaved order!
    tb.hold_r = False
    await tb.wait_responses(4)
    got = {r[1]: r[3] for r in tb.cpu_rsp_log}
    for i in range(4):
        assert got[i + 1] == (0xD000_0000 | (i << 8) | i), f"Miss {i} data corrupted under OOO R return!"
    tb.assert_clean()


@cocotb.test()
async def test_mshr_secondary_miss_coalescing_and_merged_store_to_load(dut):
    """4 CPU reqs to SAME in-flight line (Load w0, partial Store w1, Load w1, Load w3) -> STRICTLY 1 AR + exact St->Ld!"""
    tb = NBCacheTestbench(dut)
    await tb.reset()
    base = 0x0000_4050  # Set 5
    tb.mem[base + 0] = 0x1111_0000
    tb.mem[base + 4] = 0x2222_3333
    tb.mem[base + 8] = 0x4444_5555
    tb.mem[base + 12] = 0x6666_7777

    tb.hold_r = True
    tb.enqueue_load(req_id=1, addr=base + 0)
    tb.enqueue_store(req_id=2, addr=base + 4, wdata=0x00AA_00BB, wstrb=0x5)  # Merges byte 0=BB, byte 2=AA -> 0x22AA_33BB!
    tb.enqueue_load(req_id=3, addr=base + 4)                                 # MUST see 0x22AA_33BB!
    tb.enqueue_load(req_id=4, addr=base + 12)

    for _ in range(25):
        await tb.step_cycle()

    # All 4 requests accepted into the SAME MSHR entry, and STRICTLY 1 AXI AR issued!
    assert len(tb.cpu_req_q) == 0, f"Secondary misses did not coalesce into MSHR! remaining={len(tb.cpu_req_q)}"
    assert len(tb.ar_log) == 1, f"MSHR COALESCING VIOLATION: issued {len(tb.ar_log)} ARs for same line (must be 1)!"

    tb.hold_r = False
    await tb.wait_responses(4)
    got = {r[1]: r[3] for r in tb.cpu_rsp_log}
    assert got[1] == 0x1111_0000
    assert got[3] == 0x22AA_33BB, f"Merged Store->Load forwarding failed! got 0x{got[3]:08X}, exp 0x22AA33BB"
    assert got[4] == 0x6666_7777
    tb.assert_clean()


@cocotb.test()
async def test_victim_write_buffer_coherency_no_stale_ram_read(dut):
    """Evict dirty line while AXI AW/B is stalled -> re-read evicted line -> MUST NEVER read stale RAM!"""
    tb = NBCacheTestbench(dut)
    await tb.reset()
    a0, a1, a2 = 0x0001_0060, 0x0002_0060, 0x0003_0060  # All map to Set 6
    tb.mem[a0] = 0x57A1_E000  # Stale initial RAM value!
    tb.mem[a1] = 0x2222_0000
    tb.mem[a2] = 0x3333_0000

    # Fill Way 0 (dirty a0 = 0xF00D_CAFE), Way 1 (clean a1)
    tb.enqueue_store(req_id=1, addr=a0, wdata=0xF00D_CAFE, wstrb=0xF)
    await tb.wait_responses(1)
    tb.enqueue_load(req_id=2, addr=a1)
    await tb.wait_responses(2)

    # Freeze AXI Write-Back AW/B channel! Evict dirty a0 by loading a2, then IMMEDIATELY load a0!
    tb.hold_aw = True
    tb.hold_b = True
    tb.enqueue_load(req_id=3, addr=a2)
    await tb.wait_responses(3)
    tb.enqueue_load(req_id=4, addr=a0)  # Must NOT read stale 0x57A1_E000 from tb.mem!

    for _ in range(25):
        await tb.step_cycle()
    # Now release AXI Write-Back AW/B
    tb.hold_aw = False
    tb.hold_b = False
    await tb.wait_responses(4)
    assert tb.cpu_rsp_log[3][1:] == (4, 0, 0xF00D_CAFE), (
        f"COHERENCY VIOLATION: read stale RAM 0x{tb.cpu_rsp_log[3][3]:08X} instead of dirty WB 0xF00DCAFE!"
    )
    tb.assert_clean()


@cocotb.test()
async def test_same_set_three_way_conflict_integrity(dut):
    """Issue 3 distinct-tag dirty stores to the EXACT SAME set back-to-back, then read all 3 back."""
    tb = NBCacheTestbench(dut)
    await tb.reset()
    a0, a1, a2 = 0x0005_0080, 0x0006_0080, 0x0007_0080  # All map to Set 8
    tb.enqueue_store(req_id=1, addr=a0, wdata=0xAAAA_0001)
    tb.enqueue_store(req_id=2, addr=a1, wdata=0xBBBB_0002)
    tb.enqueue_store(req_id=3, addr=a2, wdata=0xCCCC_0003)
    await tb.wait_responses(3)
    tb.cpu_rsp_log.clear()

    tb.enqueue_load(req_id=4, addr=a0)
    tb.enqueue_load(req_id=5, addr=a1)
    tb.enqueue_load(req_id=6, addr=a2)
    await tb.wait_responses(3)
    got = {r[1]: r[3] for r in tb.cpu_rsp_log}
    assert got == {4: 0xAAAA_0001, 5: 0xBBBB_0002, 6: 0xCCCC_0003}
    tb.assert_clean()
