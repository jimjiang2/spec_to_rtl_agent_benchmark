"""tb4_stress_rand: Randomized interleaved FIXED/INCR/WRAP bursts across 4 APB4 slaves + unmapped + PSLVERR."""

import random
import cocotb
from bridge_bfm import (
    BURST_FIXED,
    BURST_INCR,
    BURST_WRAP,
    RESP_DECERR,
    RESP_OKAY,
    RESP_SLVERR,
    BridgeTestbench,
    compute_axi4_addrs,
)


@cocotb.test()
async def test_random_4slave_bursts_scoreboard(dut):
    """60 randomized INCR/WRAP/FIXED read & write bursts across 4 APB4 slaves vs golden scoreboard."""
    tb = BridgeTestbench(dut)
    await tb.reset()
    rng = random.Random(202604)

    # Golden shadow memory across 4 slaves (word-addressed)
    golden: dict[int, int] = {}
    err_set = {0x0001_003C, 0x0002_007C, 0x0003_00BC}
    for addr in err_set:
        tb.slaves[(addr >> 16) & 3].err_addrs.add(addr)

    for k in range(4):
        tb.slaves[k].wait_fn = lambda _a, r=rng: r.choice([0, 0, 1, 2, 3])

    for idx in range(60):
        is_write = rng.random() < 0.55
        tx_id = rng.randint(0, 15)
        prot = rng.randint(0, 7)

        # Pick burst type & legal address/len/size
        burst = rng.choice([BURST_INCR, BURST_INCR, BURST_WRAP, BURST_FIXED])
        if burst == BURST_WRAP:
            size = rng.choice([1, 2])
            length = rng.choice([1, 3, 7])
            slave_id = rng.randint(0, 3)
            base = (slave_id << 16) | (rng.randint(0, 63) << 4)
            start_addr = base + (rng.randint(0, length) << size)
        elif burst == BURST_FIXED:
            size = 2
            length = rng.randint(0, 3)
            slave_id = rng.randint(0, 3)
            start_addr = (slave_id << 16) | (rng.randint(0, 63) << 2)
        else:
            size = rng.choice([0, 1, 2, 2])
            length = rng.randint(0, 7)
            if rng.random() < 0.10:
                # Unmapped or cross-boundary
                start_addr = rng.choice([0x0004_0000, 0x0003_FFFC, 0x0000_FFFC])
            else:
                slave_id = rng.randint(0, 3)
                start_addr = (slave_id << 16) | rng.randint(0, 255)

        addrs = compute_axi4_addrs(start_addr, length, size, burst)

        if is_write:
            datas = [rng.getrandbits(32) for _ in range(length + 1)]
            strbs = [rng.randint(1, 15) for _ in range(length + 1)]
            exp_bresp = RESP_OKAY
            for a, d, st in zip(addrs, datas, strbs):
                waddr = a & 0xFFFFFFFC
                if (waddr >> 16) >= 4:
                    exp_bresp = RESP_DECERR
                elif waddr in err_set:
                    if exp_bresp != RESP_DECERR:
                        exp_bresp = RESP_SLVERR
                else:
                    old = golden.get(waddr, 0)
                    new = old
                    for b in range(4):
                        if (st >> b) & 1:
                            m = 0xFF << (8 * b)
                            new = (new & ~m) | (d & m)
                    golden[waddr] = new

            bid, bresp = await tb.axi_write_burst(
                start_addr, datas, strb_list=strbs, awid=tx_id, size=size, burst=burst, prot=prot,
                aw_delay=rng.choice([0, 0, 2]), w_delay=rng.choice([0, 0, 2]), bready_delay=rng.choice([0, 1, 2]),
            )
            assert bid == tx_id, f"iter {idx}: BID mismatch {bid} != {tx_id}"
            assert bresp == exp_bresp, f"iter {idx}: BRESP mismatch {bresp} != {exp_bresp}"
        else:
            beats = await tb.axi_read_burst(
                start_addr, length + 1, arid=tx_id, size=size, burst=burst, prot=prot,
                rready_stall_cycles=rng.choice([0, 0, 1, 2]),
            )
            for b_idx, (a, (rid, rdata, rresp, rlast)) in enumerate(zip(addrs, beats)):
                waddr = a & 0xFFFFFFFC
                assert rid == tx_id, f"iter {idx} beat {b_idx}: RID mismatch"
                assert rlast == (1 if b_idx == length else 0), f"iter {idx} beat {b_idx}: RLAST mismatch"
                if (waddr >> 16) >= 4:
                    assert rresp == RESP_DECERR
                elif waddr in err_set:
                    assert rresp == RESP_SLVERR
                else:
                    assert rresp == RESP_OKAY
                    assert rdata == golden.get(waddr, 0), (
                        f"iter {idx} beat {b_idx} @0x{waddr:08X}: got 0x{rdata:08X} != exp 0x{golden.get(waddr, 0):08X}"
                    )

    assert not tb.apb_errors


@cocotb.test()
async def test_random_long_wrap16_and_incr16_bursts(dut):
    """Test 16-beat WRAP and 16-beat INCR bursts across all 4 slaves with mixed wait states."""
    tb = BridgeTestbench(dut)
    await tb.reset()
    rng = random.Random(202644)

    for k in range(4):
        tb.slaves[k].wait_states = k
        base = (k << 16) + 0x0200
        # 16-beat INCR write & read
        w16 = [rng.getrandbits(32) for _ in range(16)]
        bid, bresp = await tb.axi_write_burst(base, w16, awid=k, size=2, burst=BURST_INCR)
        assert bid == k and bresp == RESP_OKAY
        r16 = await tb.axi_read_burst(base, 16, arid=k + 4, size=2, burst=BURST_INCR)
        assert [b[1] for b in r16] == w16 and r16[-1][3] == 1

        # 16-beat WRAP read starting mid-window (base + 0x24 = word 9 of 16)
        wbase = base + 0x24
        exp_addrs = compute_axi4_addrs(wbase, 15, 2, BURST_WRAP)
        exp_vals = [tb.slaves[k].mem[a] for a in exp_addrs]
        rw16 = await tb.axi_read_burst(wbase, 16, arid=k + 8, size=2, burst=BURST_WRAP)
        assert [b[1] for b in rw16] == exp_vals and rw16[-1][3] == 1

    assert not tb.apb_errors
