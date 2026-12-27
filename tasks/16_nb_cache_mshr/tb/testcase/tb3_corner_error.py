"""tb3_corner_error: MSHR full & merge saturation, heavy backpressure, beat-interleaved R, mid-refill async reset."""

import random
import cocotb
from common.tb_utils import safe_int
from nb_cache_bfm import NBCacheTestbench


@cocotb.test()
async def test_mshr_full_and_merge_saturation_backpressure(dut):
    """Fill all 4 MSHRs + 5 requests to one line -> 5th stalls cleanly until drain without dropping anything."""
    tb = NBCacheTestbench(dut)
    await tb.reset()
    for s in range(5):
        tb.mem[0x0000_0000 + (s << 4)] = 0x7000 + s

    tb.hold_r = True
    # 4 distinct-set misses fill all 4 MSHRs; 5th distinct-set miss must stall cleanly until R unfreezes!
    for s in range(5):
        tb.enqueue_load(req_id=s, addr=(s << 4))
    for _ in range(25):
        await tb.step_cycle()
    assert len(tb.ar_log) == 4, f"Expected 4 MSHRs full, got {len(tb.ar_log)} ARs"
    assert len(tb.cpu_req_q) == 1, "5th distinct-set miss should stall on full MSHR!"

    tb.hold_r = False
    await tb.wait_responses(5)
    got = {r[1]: r[3] for r in tb.cpu_rsp_log}
    for s in range(5):
        assert got[s] == 0x7000 + s
    tb.assert_clean()


@cocotb.test()
async def test_beat_interleaved_axi_r_and_heavy_backpressure(dut):
    """Beat-interleave AXI4 R beats across 4 concurrent RIDs while heavily stalling cpu_rsp_ready & AXI AR/AW/W."""
    tb = NBCacheTestbench(dut)
    await tb.reset()
    rng = random.Random(160302)
    tb.rng = rng
    tb.interleave_r = True
    tb.cpu_rsp_ready_prob = 0.35
    tb.ar_ready_prob = 0.5
    tb.aw_ready_prob = 0.5
    tb.w_ready_prob = 0.5

    for s in range(8):
        for w in range(4):
            tb.mem[0x0000_1000 + (s << 4) + w * 4] = 0xE000_0000 | (s << 8) | w

    for s in range(8):
        tb.enqueue_load(req_id=s, addr=0x0000_1000 + (s << 4) + (s & 3) * 4)
    await tb.wait_responses(8, max_cycles=1000)
    got = {r[1]: r[3] for r in tb.cpu_rsp_log}
    for s in range(8):
        assert got[s] == (0xE000_0000 | (s << 8) | (s & 3))
    tb.assert_clean()


@cocotb.test()
async def test_partial_strobe_coalesced_writes_and_dirty_eviction(dut):
    """Coalesce 3 partial-strobe stores to the same cold word in one MSHR, then evict and verify RAM."""
    tb = NBCacheTestbench(dut)
    await tb.reset()
    a0, a1, a2 = 0x0001_00A0, 0x0002_00A0, 0x0003_00A0  # Set 0xA
    tb.mem[a0 + 4] = 0x1122_3344

    tb.hold_r = True
    tb.enqueue_store(req_id=1, addr=a0 + 4, wdata=0x0000_00AA, wstrb=0x1)
    tb.enqueue_store(req_id=2, addr=a0 + 4, wdata=0x00BB_0000, wstrb=0x4)
    tb.enqueue_store(req_id=3, addr=a0 + 4, wdata=0xCC00_0000, wstrb=0x8)
    tb.enqueue_load(req_id=4, addr=a0 + 4)  # Must see 0xCCBB_33AA!
    for _ in range(20):
        await tb.step_cycle()
    assert len(tb.ar_log) == 1
    tb.hold_r = False
    await tb.wait_responses(4)
    assert tb.cpu_rsp_log[3][1:] == (4, 0, 0xCCBB_33AA)

    # Evict a0 via a1 & a2 and verify 0xCCBB_33AA lands in AXI RAM
    tb.enqueue_load(req_id=5, addr=a1)
    await tb.wait_responses(5)
    tb.enqueue_load(req_id=6, addr=a2)
    await tb.wait_responses(6)
    for _ in range(30):
        await tb.step_cycle()
    assert tb.mem[a0 + 4] == 0xCCBB_33AA
    tb.assert_clean()


@cocotb.test()
async def test_mid_refill_async_reset_recovery(dut):
    """Assert async reset while 2 MSHRs are mid-refill, then verify clean post-reset cache operation."""
    tb = NBCacheTestbench(dut)
    await tb.reset()
    tb.hold_r = True
    tb.enqueue_load(req_id=1, addr=0x0000_0000)
    tb.enqueue_load(req_id=2, addr=0x0000_0010)
    for _ in range(8):
        await tb.step_cycle()

    dut.rst_n.value = 0
    tb.check_enabled = False
    await tb.step_cycle()
    assert safe_int(dut.m_axi_arvalid) == 0 and safe_int(dut.cpu_rsp_valid) == 0

    await tb.reset()
    tb.mem[0x0000_0040] = 0x1234_ABCD
    tb.enqueue_load(req_id=7, addr=0x0000_0040)
    await tb.wait_responses(1)
    assert tb.cpu_rsp_log[0][1:] == (7, 0, 0x1234_ABCD)
    tb.assert_clean()
