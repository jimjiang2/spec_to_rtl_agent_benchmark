"""tb4_stress_rand: Randomized multi-set/hot-line loads & partial stores with OOO AXI4 & backpressure vs scoreboard."""

import random
import cocotb
from nb_cache_bfm import NBCacheTestbench


@cocotb.test()
async def test_random_multiset_ooo_cache_scoreboard(dut):
    """24 batches x 8 mixed loads/partial stores across hot sets (dense MSHR merge, evictions, WB hazards)."""
    tb = NBCacheTestbench(dut)
    await tb.reset()
    rng = random.Random(202616)
    tb.rng = rng
    tb.interleave_r = True
    tb.cpu_rsp_ready_prob = 0.75
    tb.ar_ready_prob = 0.75
    tb.aw_ready_prob = 0.75
    tb.w_ready_prob = 0.75

    # Small hot pool: 4 sets (0..3) x 4 tags (0..3) x 4 words = 64 words -> dense conflict misses + MSHR merges!
    pool = [((tag << 8) | (st << 4) | (w << 2)) for tag in range(4) for st in range(4) for w in range(4)]
    golden: dict[int, int] = {}
    for a in pool:
        v = rng.getrandbits(32)
        tb.mem[a] = v
        golden[a] = v

    for batch in range(24):
        tb.cpu_rsp_log.clear()
        exp_loads: dict[int, int] = {}
        # Use disjoint sets or same-line coalescing cleanly within each 8-op batch (or track per-line order!)
        # Wait: within a batch, if two ops touch the EXACT SAME address, out-of-order completion between
        # a cache hit and an earlier miss can't happen because they share the SAME line (either both hit
        # or both merge in FIFO order in the same MSHR!). So golden[a] is 100% exact even under full OOO!
        for req_id in range(8):
            a = rng.choice(pool[:24] if rng.random() < 0.4 else pool)
            if rng.random() < 0.5:
                wd = rng.getrandbits(32)
                st = rng.choice([0xF, 0xF, 0x1, 0x3, 0xC, 0x5, 0xA])
                old = golden[a]
                new = old
                for b in range(4):
                    if (st >> b) & 1:
                        m = 0xFF << (8 * b)
                        new = (new & ~m) | (wd & m)
                golden[a] = new
                tb.enqueue_store(req_id=req_id, addr=a, wdata=wd, wstrb=st)
            else:
                exp_loads[req_id] = golden[a]
                tb.enqueue_load(req_id=req_id, addr=a)

        await tb.wait_responses(8, max_cycles=1200)
        got_loads = {r[1]: r[3] for r in tb.cpu_rsp_log if r[2] == 0}
        assert got_loads == exp_loads, f"Batch {batch} mismatch!\ngot={got_loads}\nexp={exp_loads}"

    tb.assert_clean()


@cocotb.test()
async def test_random_reverse_ooo_refill_eviction_sweep(dut):
    """Write 32 distinct dirty lines across 8 sets, evict all of them, and verify every word via cold reload."""
    tb = NBCacheTestbench(dut)
    await tb.reset()
    rng = random.Random(202661)
    tb.reverse_r_order = True
    tb.rd_latency = 4

    golden: dict[int, int] = {}
    addrs = [((tag << 8) | (st << 4) | (w << 2)) for tag in range(4) for st in range(8) for w in (0, 2)]
    for i, a in enumerate(addrs):
        v = rng.getrandbits(32)
        golden[a] = v
        tb.enqueue_store(req_id=i & 0xF, addr=a, wdata=v, wstrb=0xF)
    await tb.wait_responses(len(addrs), max_cycles=2000)
    tb.cpu_rsp_log.clear()

    # Read all 64 words back in shuffled order (forces evictions & reloads!)
    order = list(addrs)
    rng.shuffle(order)
    for idx in range(0, len(order), 8):
        chunk = order[idx:idx + 8]
        tb.cpu_rsp_log.clear()
        for rid, a in enumerate(chunk):
            tb.enqueue_load(req_id=rid, addr=a)
        await tb.wait_responses(len(chunk), max_cycles=1000)
        got = {r[1]: r[3] for r in tb.cpu_rsp_log}
        for rid, a in enumerate(chunk):
            assert got[rid] == golden[a], f"Addr 0x{a:08X}: got 0x{got[rid]:08X} != exp 0x{golden[a]:08X}"

    tb.assert_clean()
