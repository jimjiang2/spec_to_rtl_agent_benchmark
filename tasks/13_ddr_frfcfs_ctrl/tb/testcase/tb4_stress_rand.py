"""tb4_stress_rand: 250+ randomized mixed-bank/row/hotspot reads & writes with refresh & backpressure vs scoreboard."""

import random
import cocotb
from ddr_bfm import DDRTestbench, make_addr


@cocotb.test()
async def test_random_multibank_frfcfs_with_hotspots(dut):
    """180 randomized reads & writes across 4 banks with hot-spot same-address hazards & refresh preemption."""
    tb = DDRTestbench(dut)
    await tb.reset()
    rng = random.Random(202613)
    tb.rng = rng
    tb.rsp_ready_prob = 0.75

    # Track exact per-address expected value using unique 4-bit IDs in batches of <= 8
    # Wait: even better, keep a small pool of 12 addresses (so RAW/WAR/WAW hazards happen CONSTANTLY!)
    # and issue bursts of 8 with distinct IDs 0..7 so each read's expected value is 100% deterministic!
    golden: dict[int, int] = {}
    addrs = [(r, b, c) for r in (0, 1, 2) for b in (0, 1, 2, 3) for c in (0, 4)]

    # Seed initial values
    for idx, (r, b, c) in enumerate(addrs):
        val = rng.getrandbits(32)
        tb.mem[make_addr(r, b, c)] = val
        golden[make_addr(r, b, c)] = val

    for batch in range(24):
        tb.rsp_log.clear()
        exp_reads: dict[int, int] = {}
        batch_len = 8
        for req_id in range(batch_len):
            # 35% chance to reuse an address from earlier in the SAME batch -> dense RAW/WAR/WAW hazards!
            r, b, c = rng.choice(addrs[:8] if rng.random() < 0.35 else addrs)
            a = make_addr(r, b, c)
            if rng.random() < 0.5:
                wdata = rng.getrandbits(32)
                wstrb = rng.choice([0xF, 0xF, 0x3, 0xC, 0x5, 0xA])
                old = golden[a]
                new = old
                for bi in range(4):
                    if (wstrb >> bi) & 1:
                        m = 0xFF << (8 * bi)
                        new = (new & ~m) | (wdata & m)
                golden[a] = new
                tb.enqueue_write(req_id=req_id, row=r, bank=b, col=c, data=wdata, strb=wstrb)
            else:
                exp_reads[req_id] = golden[a]
                tb.enqueue_read(req_id=req_id, row=r, bank=b, col=c)

        await tb.wait_responses(batch_len, max_cycles=1000)
        got_reads = {x[1]: x[3] for x in tb.rsp_log if x[2] == 0}
        assert got_reads == exp_reads, f"Batch {batch} read mismatch!\ngot={got_reads}\nexp={exp_reads}"

    assert len(tb.ref_cycles) >= 3, f"Expected >= 3 refreshes during stress, got {len(tb.ref_cycles)}"
    tb.assert_clean()


@cocotb.test()
async def test_random_streaming_high_throughput_mix(dut):
    """Continuous 100-request stream across 4 banks & 6 rows with random backpressure."""
    tb = DDRTestbench(dut)
    await tb.reset()
    rng = random.Random(202631)
    tb.rng = rng
    tb.rsp_ready_prob = 0.85

    # Write 50 unique addresses then read all 50 back in shuffled order
    locs = [(rng.randint(0, 5), rng.randint(0, 3), i) for i in range(50)]
    vals = [rng.getrandbits(32) for _ in range(50)]

    for i, ((r, b, c), v) in enumerate(zip(locs, vals)):
        tb.enqueue_write(req_id=i & 0xF, row=r, bank=b, col=c, data=v)
    await tb.wait_responses(50, max_cycles=1500)
    tb.rsp_log.clear()

    order = list(range(50))
    rng.shuffle(order)
    for idx in order:
        r, b, c = locs[idx]
        tb.enqueue_read(req_id=idx & 0xF, row=r, bank=b, col=c)
    await tb.wait_responses(50, max_cycles=1500)

    assert sorted([r[3] for r in tb.rsp_log]) == sorted(vals)
    tb.assert_clean()
