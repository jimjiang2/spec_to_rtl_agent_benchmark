"""tb4_stress_rand: 4-master concurrent randomized bursts + circular cross-slave AW deadlock-freedom stress."""

import random
import cocotb
from xbar_bfm import RESP_DECERR, RESP_OKAY, RESP_SLVERR, XbarTestbench


@cocotb.test()
async def test_random_4x4_concurrent_mixed_id_traffic(dut):
    """4 masters issue 20 randomized writes then 20 randomized reads with mixed IDs & variable slave latencies."""
    tb = XbarTestbench(dut)
    await tb.reset()
    rng = random.Random(202612)

    latencies = [1, 7, 3, 12]
    for s in range(4):
        tb.slaves[s].rd_latency = latencies[s]
        tb.slaves[s].wr_latency = latencies[s]
        tb.slaves[s].rng = rng
        tb.slaves[s].aw_ready_prob = 0.75
        tb.slaves[s].w_ready_prob = 0.75
        tb.slaves[s].ar_ready_prob = 0.75
        tb.slaves[s].err_addrs.add((s << 16) + 0x00FC)
    for m in range(4):
        tb.masters[m].rng = rng
        tb.masters[m].bready_prob = 0.8
        tb.masters[m].rready_prob = 0.8

    # Phase 1: Disjoint per-master write regions across all 4 slaves + unmapped
    expected_mem: dict[int, int] = {}
    exp_b_counts = [0] * 4
    exp_b_resps = [{}, {}, {}, {}]  # master -> list per id

    for m in range(4):
        for i in range(10):
            tx_id = rng.randint(0, 7)
            if rng.random() < 0.12:
                addr = 0x0005_0000 + m * 0x100 + i * 16
                n = rng.randint(1, 3)
                resp = RESP_DECERR
            else:
                s = rng.randint(0, 3)
                addr = (s << 16) + 0x0400 + m * 0x100 + i * 16
                n = rng.randint(1, 4)
                resp = RESP_OKAY
                for b in range(n):
                    expected_mem[addr + b * 4] = rng.getrandbits(32)
            vals = [expected_mem.get(addr + b * 4, 0xBAD00000 + b) for b in range(n)]
            tb.masters[m].enqueue_write(awid=tx_id, addr=addr, data_list=vals)
            exp_b_resps[m].setdefault(tx_id, []).append(resp)
            exp_b_counts[m] += 1

    for _ in range(1200):
        await tb.step_cycle()
        if all(len(tb.masters[m].b_log) == exp_b_counts[m] for m in range(4)):
            break
    assert all(len(tb.masters[m].b_log) == exp_b_counts[m] for m in range(4)), "Timed out in Phase 1 writes"

    # Verify per-ID exact order of B responses (strict AXI4 per-ID ordering!)
    for m in range(4):
        got_by_id: dict[int, list[int]] = {}
        for _, bid, bresp in tb.masters[m].b_log:
            got_by_id.setdefault(bid, []).append(bresp)
        assert got_by_id == exp_b_resps[m], f"Master {m} B per-ID mismatch!"

    # Phase 2: Randomized reads across all written locations + SLVERR + DECERR
    written_addrs = list(expected_mem.keys())
    exp_r_counts = [0] * 4
    exp_r_by_id = [{}, {}, {}, {}]

    for m in range(4):
        for i in range(12):
            tx_id = rng.randint(0, 7)
            pick = rng.random()
            if pick < 0.12:
                addr = 0x0004_0000 + i * 4
                exp_beats = [(0, RESP_DECERR)]
            elif pick < 0.24:
                s = rng.randint(0, 3)
                addr = (s << 16) + 0x00FC
                exp_beats = [(0, RESP_SLVERR)]
            else:
                addr = rng.choice(written_addrs)
                exp_beats = [(expected_mem[addr], RESP_OKAY)]
            tb.masters[m].enqueue_read(arid=tx_id, addr=addr, nbeats=1)
            exp_r_by_id[m].setdefault(tx_id, []).append(exp_beats)
            exp_r_counts[m] += 1

    for _ in range(1200):
        await tb.step_cycle()
        if all(len(tb.masters[m].r_completed) == exp_r_counts[m] for m in range(4)):
            break
    assert all(len(tb.masters[m].r_completed) == exp_r_counts[m] for m in range(4)), "Timed out in Phase 2 reads"

    for m in range(4):
        got_by_id: dict[int, list] = {}
        for _, rid, beats in tb.masters[m].r_completed:
            got_by_id.setdefault(rid, []).append(beats)
        assert got_by_id == exp_r_by_id[m], f"Master {m} R per-ID order/data mismatch!"
    tb.assert_clean()


@cocotb.test()
async def test_circular_cross_slave_aw_deadlock_freedom(dut):
    """M0 writes S0->S1->S2->S3, M1 writes S1->S2->S3->S0, M2 writes S2->S3->S0->S1, M3 writes S3->S0->S1->S2."""
    tb = XbarTestbench(dut)
    await tb.reset()
    for m in range(4):
        for k in range(4):
            s = (m + k) % 4
            addr = (s << 16) + 0x0800 + m * 16
            vals = [(m << 16) | (s << 8) | b for b in range(3)]
            tb.masters[m].enqueue_write(awid=k, addr=addr, data_list=vals)

    for _ in range(300):
        await tb.step_cycle()
        if all(len(tb.masters[m].b_log) == 4 for m in range(4)):
            break
    assert all(len(tb.masters[m].b_log) == 4 for m in range(4)), "Circular AW/W deadlock detected!"
    for m in range(4):
        for k in range(4):
            s = (m + k) % 4
            addr = (s << 16) + 0x0800 + m * 16
            for b in range(3):
                assert tb.slaves[s].mem[addr + b * 4] == ((m << 16) | (s << 8) | b)
    tb.assert_clean()
