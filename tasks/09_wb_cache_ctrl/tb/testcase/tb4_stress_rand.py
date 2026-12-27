"""tb4_stress_rand: 400+ randomized cacheable/NC/flush/invalidate ops under AXI4 stalls vs golden memory."""

import random
import cocotb
from common.tb_utils import get_seed, safe_int
from cache_bfm import CacheTestbench, OP_FLUSH, OP_INVAL, OP_READ, OP_WRITE


@cocotb.test()
async def test_random_400_ops_golden_memory_scoreboard(dut):
    """400 randomized reads, byte-masked writes, NC bypasses, and FLUSH_ALL across thrashing sets with AXI4 stalls."""
    rng = random.Random(get_seed())
    tb = CacheTestbench(dut, num_words=1024)
    tb.rng = random.Random(get_seed() + 5)
    tb.aw_ready_prob = 0.6
    tb.w_ready_prob = 0.65
    tb.b_delay_range = (0, 3)
    tb.ar_ready_prob = 0.6
    tb.r_valid_prob = 0.65
    await tb.reset()

    golden = list(tb.mem)

    for step in range(400):
        if rng.random() < 0.04:
            _, err = await tb.issue(OP_FLUSH, resp_delay=rng.randint(0, 2))
            assert err == 0
            assert tb.mem == golden, f"step {step}: backing memory diverged after FLUSH_ALL"
            continue

        tag = rng.randint(0, 3)
        set_i = rng.randint(0, 15)
        word_i = rng.randint(0, 3)
        addr = (tag << 8) | (set_i << 4) | (word_i << 2)
        widx = addr >> 2
        cacheable = 0 if (rng.random() < 0.15) else 1

        if rng.random() < 0.5:
            wdata = rng.randint(0, 0xFFFFFFFF)
            wstrb = rng.randint(0, 0xF)
            _, err = await tb.issue(
                OP_WRITE, addr=addr, wdata=wdata, wstrb=wstrb, cacheable=cacheable, resp_delay=rng.randint(0, 2)
            )
            assert err == 0
            old = golden[widx]
            for b in range(4):
                if (wstrb >> b) & 1:
                    old = (old & ~(0xFF << (8 * b))) | (wdata & (0xFF << (8 * b)))
            golden[widx] = old
        else:
            rd, err = await tb.issue(OP_READ, addr=addr, cacheable=cacheable, resp_delay=rng.randint(0, 2))
            assert err == 0
            assert rd == golden[widx], (
                f"step {step} (cacheable={cacheable}) addr=0x{addr:X} mismatch: "
                f"got=0x{rd:08X}, exp=0x{golden[widx]:08X}"
            )

    _, err = await tb.issue(OP_FLUSH)
    assert err == 0
    assert tb.mem == golden, "Final backing memory diverged from golden model"
    assert safe_int(dut.stat_hit_cnt) > 50 and safe_int(dut.stat_miss_cnt) > 50 and safe_int(dut.stat_wb_cnt) > 20
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_random_invalidate_and_external_dma_coherency(dut):
    """Simulate external DMA modifying backing memory while CPU invalidates stale cache lines and reads new DMA data."""
    rng = random.Random(get_seed() + 77)
    tb = CacheTestbench(dut, num_words=1024)
    tb.ar_ready_prob = 0.7
    tb.r_valid_prob = 0.7
    await tb.reset()

    for i in range(25):
        addr = (rng.randint(0, 3) << 8) | (rng.randint(0, 15) << 4) | (rng.randint(0, 3) << 2)
        rd1, err = await tb.issue(OP_READ, addr=addr)
        assert err == 0 and rd1 == tb.read_word(addr)
        new_val = rng.randint(0, 0xFFFFFFFF)
        tb.write_word(addr, new_val)
        _, err = await tb.issue(OP_INVAL, addr=addr)
        assert err == 0
        rd2, err = await tb.issue(OP_READ, addr=addr)
        assert err == 0 and rd2 == new_val, f"iter {i}: stale data after INVALIDATE_LINE"

    tb.check_no_protocol_errors()
