"""tb1_smoke: Reset outputs, cold read miss + hit, write-allocate + partial wstrb, dirty eviction write-back."""

import cocotb
from common.tb_utils import safe_int
from nb_cache_bfm import NBCacheTestbench


@cocotb.test()
async def test_reset_outputs(dut):
    """During async reset, all valid/ready outputs must be 0."""
    tb = NBCacheTestbench(dut)
    tb.check_enabled = False
    dut.rst_n.value = 0
    await tb.step_cycle()
    assert safe_int(dut.cpu_req_ready) == 0
    assert safe_int(dut.cpu_rsp_valid) == 0
    assert safe_int(dut.m_axi_arvalid) == 0
    assert safe_int(dut.m_axi_awvalid) == 0
    assert safe_int(dut.m_axi_wvalid) == 0


@cocotb.test()
async def test_cold_read_miss_then_hit(dut):
    """Cold miss refills 16B line (1 AR); subsequent reads to all 4 words hit with 0 extra ARs."""
    tb = NBCacheTestbench(dut)
    await tb.reset()
    base = 0x0000_1000
    for w in range(4):
        tb.mem[base + w * 4] = 0xAAAA_0000 + w

    tb.enqueue_load(req_id=1, addr=base + 4)
    await tb.wait_responses(1)
    assert tb.cpu_rsp_log[0][1:] == (1, 0, 0xAAAA_0001)
    assert len(tb.ar_log) == 1

    # Hit all 4 words in the same line -> ZERO additional AXI ARs!
    for w in range(4):
        tb.enqueue_load(req_id=2 + w, addr=base + w * 4)
    await tb.wait_responses(5)
    assert [r[3] for r in tb.cpu_rsp_log[1:]] == [0xAAAA_0000 + w for w in range(4)]
    assert len(tb.ar_log) == 1
    tb.assert_clean()


@cocotb.test()
async def test_write_allocate_and_partial_strobe_hit(dut):
    """Partial-strobe write miss allocates line and merges cleanly with RAM bytes."""
    tb = NBCacheTestbench(dut)
    await tb.reset()
    base = 0x0000_2020
    tb.mem[base] = 0x1122_3344
    tb.mem[base + 4] = 0x5566_7788

    tb.enqueue_store(req_id=3, addr=base, wdata=0xAA00_BB00, wstrb=0xA)
    await tb.wait_responses(1)
    assert tb.cpu_rsp_log[0][1:] == (3, 1, 0)

    tb.enqueue_load(req_id=4, addr=base)
    tb.enqueue_load(req_id=5, addr=base + 4)
    await tb.wait_responses(3)
    assert tb.cpu_rsp_log[1][1:] == (4, 0, 0xAA22_BB44)
    assert tb.cpu_rsp_log[2][1:] == (5, 0, 0x5566_7788)
    tb.assert_clean()


@cocotb.test()
async def test_dirty_eviction_writeback_to_axi4(dut):
    """Dirty way evicted when 3rd tag maps to same set must write back exact updated line to AXI4 RAM."""
    tb = NBCacheTestbench(dut)
    await tb.reset()
    # 3 lines all mapping to Set 0 (addr[7:4] == 0): tags 0x100, 0x200, 0x300
    a0, a1, a2 = 0x0001_0000, 0x0002_0000, 0x0003_0000
    for a, v in [(a0, 0x1000), (a1, 0x2000), (a2, 0x3000)]:
        for w in range(4):
            tb.mem[a + w * 4] = v + w

    # Fill Way 0 (dirty) and Way 1 (clean)
    tb.enqueue_store(req_id=1, addr=a0 + 8, wdata=0xDEAD_BEEF, wstrb=0xF)
    await tb.wait_responses(1)
    tb.enqueue_load(req_id=2, addr=a1)
    await tb.wait_responses(2)
    # Access a2 -> evicts LRU Way 0 (dirty a0) -> must write back 0xDEAD_BEEF to tb.mem[a0 + 8]!
    tb.enqueue_load(req_id=3, addr=a2)
    await tb.wait_responses(3)
    for _ in range(30):
        await tb.step_cycle()
    assert tb.mem[a0 + 8] == 0xDEAD_BEEF, f"Dirty line not written back! mem=0x{tb.mem[a0 + 8]:08X}"
    assert len(tb.aw_log) == 1 and tb.aw_log[0][2] == a0
    tb.assert_clean()
