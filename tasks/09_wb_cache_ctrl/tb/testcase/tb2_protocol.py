"""tb2_protocol: Exact 2-way LRU eviction, dirty WB before refill, FLUSH_ALL, INVALIDATE_LINE, coherent NC."""

import cocotb
from common.tb_utils import safe_int
from cache_bfm import CacheTestbench, OP_FLUSH, OP_INVAL, OP_READ, OP_WRITE


@cocotb.test()
async def test_exact_2way_lru_eviction(dut):
    """3 lines mapping to set 0 (0x000, 0x100, 0x200): touching Way 0 makes Way 1 the LRU victim."""
    tb = CacheTestbench(dut)
    await tb.reset()
    a0, a1, a2 = 0x0000, 0x0100, 0x0200
    tb.write_word(a0, 0xAAAA_0000)
    tb.write_word(a1, 0xBBBB_1111)
    tb.write_word(a2, 0xCCCC_2222)

    assert (await tb.issue(OP_READ, addr=a0))[0] == 0xAAAA_0000
    assert (await tb.issue(OP_READ, addr=a1))[0] == 0xBBBB_1111
    assert (await tb.issue(OP_READ, addr=a0))[0] == 0xAAAA_0000
    assert safe_int(dut.stat_hit_cnt) == 1

    assert (await tb.issue(OP_READ, addr=a2))[0] == 0xCCCC_2222
    assert safe_int(dut.stat_miss_cnt) == 3

    hits_before = safe_int(dut.stat_hit_cnt)
    assert (await tb.issue(OP_READ, addr=a0))[0] == 0xAAAA_0000
    assert safe_int(dut.stat_hit_cnt) == hits_before + 1, "LRU wrong: a0 was evicted instead of a1!"

    misses_before = safe_int(dut.stat_miss_cnt)
    assert (await tb.issue(OP_READ, addr=a1))[0] == 0xBBBB_1111
    assert safe_int(dut.stat_miss_cnt) == misses_before + 1
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_dirty_eviction_writeback_before_refill(dut):
    """Modify Way 0 & Way 1 in set 3, evict dirty LRU via 3rd line, verify AXI memory receives dirty line."""
    tb = CacheTestbench(dut)
    await tb.reset()
    a0, a1, a2 = 0x0030, 0x0130, 0x0230

    await tb.issue(OP_WRITE, addr=a0 + 4, wdata=0xDEAD_BEEF, wstrb=0xF)
    await tb.issue(OP_WRITE, addr=a1 + 8, wdata=0xCAFE_BABE, wstrb=0xF)
    assert tb.read_word(a0 + 4) != 0xDEAD_BEEF

    await tb.issue(OP_READ, addr=a2)
    assert safe_int(dut.stat_wb_cnt) == 1
    assert tb.read_word(a0 + 4) == 0xDEAD_BEEF, "Dirty evicted line was NOT written back to memory!"
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_flush_all_writes_back_all_dirty_and_keeps_valid(dut):
    """Dirty 5 lines across different sets, issue FLUSH_ALL, verify backing memory updated & lines still hit cleanly."""
    tb = CacheTestbench(dut)
    await tb.reset()
    addrs = [0x0000, 0x0024, 0x0058, 0x015C, 0x00F0]
    for i, a in enumerate(addrs):
        await tb.issue(OP_WRITE, addr=a, wdata=0x7700_0000 | i, wstrb=0xF)

    assert safe_int(dut.stat_wb_cnt) == 0
    _, err = await tb.issue(OP_FLUSH)
    assert err == 0
    assert safe_int(dut.stat_wb_cnt) == len(addrs)

    for i, a in enumerate(addrs):
        assert tb.read_word(a) == (0x7700_0000 | i), f"FLUSH_ALL missed dirty line at 0x{a:X}"

    hits_before = safe_int(dut.stat_hit_cnt)
    for i, a in enumerate(addrs):
        rd, err = await tb.issue(OP_READ, addr=a)
        assert err == 0 and rd == (0x7700_0000 | i)
    assert safe_int(dut.stat_hit_cnt) == hits_before + len(addrs)

    _, err = await tb.issue(OP_FLUSH)
    assert err == 0 and safe_int(dut.stat_wb_cnt) == len(addrs)
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_invalidate_line_discards_without_wb(dut):
    """INVALIDATE_LINE drops a dirty line WITHOUT writing back, so next read refills original backing memory."""
    tb = CacheTestbench(dut)
    await tb.reset()
    tb.write_word(0x0040, 0x1234_5678)
    await tb.issue(OP_WRITE, addr=0x0040, wdata=0x9999_9999, wstrb=0xF)
    assert (await tb.issue(OP_READ, addr=0x0040))[0] == 0x9999_9999

    _, err = await tb.issue(OP_INVAL, addr=0x0040)
    assert err == 0
    assert safe_int(dut.stat_wb_cnt) == 0
    assert tb.read_word(0x0040) == 0x1234_5678

    misses_before = safe_int(dut.stat_miss_cnt)
    rd, err = await tb.issue(OP_READ, addr=0x0040)
    assert err == 0 and rd == 0x1234_5678
    assert safe_int(dut.stat_miss_cnt) == misses_before + 1
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_coherent_nc_access_hitting_cached_lines(dut):
    """NC read hitting dirty line writes back first so it sees latest data; NC write hitting clean line invalidates it."""
    tb = CacheTestbench(dut)
    await tb.reset()

    await tb.issue(OP_WRITE, addr=0x0060, wdata=0xFACE_B00C, wstrb=0xF)
    assert tb.read_word(0x0060) != 0xFACE_B00C

    rd, err = await tb.issue(OP_READ, addr=0x0060, cacheable=0)
    assert err == 0 and rd == 0xFACE_B00C, f"Coherent NC read got stale data: 0x{rd:08X}"
    assert safe_int(dut.stat_wb_cnt) == 1
    assert tb.read_word(0x0060) == 0xFACE_B00C

    tb.write_word(0x0070, 0x1111_1111)
    assert (await tb.issue(OP_READ, addr=0x0070))[0] == 0x1111_1111
    await tb.issue(OP_WRITE, addr=0x0070, wdata=0x2222_2222, wstrb=0xF, cacheable=0)
    rd2, err = await tb.issue(OP_READ, addr=0x0070)
    assert err == 0 and rd2 == 0x2222_2222, f"Stale clean line returned after NC write: 0x{rd2:08X}"
    tb.check_no_protocol_errors()
