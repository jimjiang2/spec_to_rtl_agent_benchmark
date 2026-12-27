"""tb1_smoke: Reset outputs, read miss & hit, write-allocate with wstrb, NC bypass."""

import cocotb
from common.tb_utils import safe_int
from cache_bfm import CacheTestbench, OP_READ, OP_WRITE


@cocotb.test()
async def test_reset_outputs(dut):
    """Verify telemetry counters and valid outputs reset to 0."""
    tb = CacheTestbench(dut)
    await tb.reset()
    assert safe_int(dut.cpu_resp_valid) == 0
    assert safe_int(dut.m_axi_awvalid) == 0
    assert safe_int(dut.m_axi_wvalid) == 0
    assert safe_int(dut.m_axi_arvalid) == 0
    assert safe_int(dut.stat_hit_cnt) == 0
    assert safe_int(dut.stat_miss_cnt) == 0
    assert safe_int(dut.stat_wb_cnt) == 0


@cocotb.test()
async def test_read_miss_refill_and_hit(dut):
    """First read misses and refills 4-word line; subsequent reads in same 16B line hit without AXI traffic."""
    tb = CacheTestbench(dut)
    await tb.reset()
    for w in range(4):
        tb.write_word(0x100 + w * 4, 0x1111_0000 | w)

    rd, err = await tb.issue(OP_READ, addr=0x108)
    assert err == 0 and rd == 0x1111_0002
    assert safe_int(dut.stat_miss_cnt) == 1
    assert safe_int(dut.stat_hit_cnt) == 0
    assert len(tb.rd_bursts) == 1 and tb.rd_bursts[0] == {"addr": 0x100, "len": 3}

    for w in range(4):
        rd, err = await tb.issue(OP_READ, addr=0x100 + w * 4)
        assert err == 0 and rd == (0x1111_0000 | w)
    assert safe_int(dut.stat_hit_cnt) == 4
    assert len(tb.rd_bursts) == 1
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_write_allocate_and_wstrb_hit(dut):
    """Cacheable write miss allocates line, applies masked wstrb, stays dirty (no immediate AXI write)."""
    tb = CacheTestbench(dut)
    await tb.reset()
    tb.write_word(0x204, 0xAABB_CCDD)

    _, err = await tb.issue(OP_WRITE, addr=0x204, wdata=0x1122_3344, wstrb=0b0101)
    assert err == 0
    assert safe_int(dut.stat_miss_cnt) == 1
    assert len(tb.wr_bursts) == 0, "Write-back cache must NOT write through to AXI on write miss!"
    assert tb.read_word(0x204) == 0xAABB_CCDD

    rd, err = await tb.issue(OP_READ, addr=0x204)
    assert err == 0 and rd == 0xAA22_CC44
    assert safe_int(dut.stat_hit_cnt) == 1
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_non_cacheable_bypass(dut):
    """Non-cacheable write & read bypass cache (1-beat AXI bursts) without altering hit/miss counts."""
    tb = CacheTestbench(dut)
    await tb.reset()
    _, err = await tb.issue(OP_WRITE, addr=0x308, wdata=0x5566_7788, wstrb=0xF, cacheable=0)
    assert err == 0
    assert tb.read_word(0x308) == 0x5566_7788
    assert tb.wr_bursts == [{"addr": 0x308, "len": 0}]

    rd, err = await tb.issue(OP_READ, addr=0x308, cacheable=0)
    assert err == 0 and rd == 0x5566_7788
    assert tb.rd_bursts == [{"addr": 0x308, "len": 0}]
    assert safe_int(dut.stat_hit_cnt) == 0 and safe_int(dut.stat_miss_cnt) == 0
    tb.check_no_protocol_errors()
