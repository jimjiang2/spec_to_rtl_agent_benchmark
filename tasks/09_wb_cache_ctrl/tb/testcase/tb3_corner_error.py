"""tb3_corner_error: Heavy AXI4 stalls, cpu_resp_ready backpressure, SLVERR, 3-way set thrashing, reset."""

import cocotb
from cocotb.triggers import Timer
from common.tb_utils import safe_int
from cache_bfm import CacheTestbench, OP_FLUSH, OP_READ, OP_WRITE


@cocotb.test()
async def test_heavy_axi4_channel_stalls(dut):
    """Aggressive random AW/W/B/AR/R stalls while performing dirty evictions and refills (checks AXI4 stability)."""
    tb = CacheTestbench(dut)
    await tb.reset()
    tb.aw_ready_prob = 0.25
    tb.w_ready_prob = 0.30
    tb.b_delay_range = (2, 6)
    tb.ar_ready_prob = 0.25
    tb.r_valid_prob = 0.30

    for t in range(4):
        addr = (t << 8) | 0x20
        _, err = await tb.issue(OP_WRITE, addr=addr, wdata=0xA000_0000 | t, wstrb=0xF)
        assert err == 0
    for t in range(4):
        addr = (t << 8) | 0x20
        rd, err = await tb.issue(OP_READ, addr=addr)
        assert err == 0 and rd == (0xA000_0000 | t)

    tb.check_no_protocol_errors()


@cocotb.test()
async def test_cpu_resp_ready_backpressure(dut):
    """Hold cpu_resp_ready=0 for 8 cycles on hits, misses, and NC bypasses; verify payload stability."""
    tb = CacheTestbench(dut)
    await tb.reset()
    tb.write_word(0x0090, 0x5A5A_A5A5)
    rd, err = await tb.issue(OP_READ, addr=0x0090, resp_delay=8)
    assert err == 0 and rd == 0x5A5A_A5A5
    rd2, err2 = await tb.issue(OP_READ, addr=0x0090, resp_delay=8)
    assert err2 == 0 and rd2 == 0x5A5A_A5A5
    rd3, err3 = await tb.issue(OP_READ, addr=0x00A0, cacheable=0, resp_delay=8)
    assert err3 == 0 and rd3 == tb.read_word(0x00A0)
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_axi_slverr_propagation(dut):
    """Verify AXI4 SLVERR on refill read and NC write propagates to cpu_resp_err without caching bad line."""
    tb = CacheTestbench(dut)
    await tb.reset()
    tb.err_addrs.add(0x0400)

    _, err = await tb.issue(OP_READ, addr=0x0400)
    assert err == 1, "Expected cpu_resp_err=1 on AXI refill SLVERR"

    tb.err_addrs.remove(0x0400)
    tb.write_word(0x0400, 0x600D_1234)
    misses_before = safe_int(dut.stat_miss_cnt)
    rd, err = await tb.issue(OP_READ, addr=0x0400)
    assert err == 0 and rd == 0x600D_1234
    assert safe_int(dut.stat_miss_cnt) == misses_before + 1, "Errored refill was erroneously marked valid!"

    tb.err_addrs.add(0x0500)
    _, err = await tb.issue(OP_WRITE, addr=0x0500, wdata=0x1234, wstrb=0xF, cacheable=0)
    assert err == 1
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_same_set_thrashing_partial_wstrb(dut):
    """Thrash 4 tags on the same set with partial byte writes and verify byte-exact coherency after FLUSH_ALL."""
    tb = CacheTestbench(dut)
    await tb.reset()
    golden = {}
    for tag in range(4):
        base = (tag << 8) | 0x50
        for w in range(4):
            a = base + w * 4
            golden[a] = tb.read_word(a)

    for step in range(24):
        tag = step % 4
        w = (step // 4) % 4
        a = (tag << 8) | 0x50 | (w << 2)
        strb = [0x1, 0x2, 0x4, 0x8, 0x3, 0xC, 0x5, 0xF][step % 8]
        val = (0x1234_5678 + step * 0x0103_0507) & 0xFFFFFFFF
        _, err = await tb.issue(OP_WRITE, addr=a, wdata=val, wstrb=strb)
        assert err == 0
        old = golden[a]
        for b in range(4):
            if (strb >> b) & 1:
                old = (old & ~(0xFF << (8 * b))) | (val & (0xFF << (8 * b)))
        golden[a] = old

    await tb.issue(OP_FLUSH)
    for a, exp in golden.items():
        assert tb.read_word(a) == exp, f"Thrashing mismatch at 0x{a:X}: mem=0x{tb.read_word(a):08X}, exp=0x{exp:08X}"
    tb.check_no_protocol_errors()


@cocotb.test()
async def test_mid_miss_async_reset_recovery(dut):
    """Assert async reset while an AXI4 refill burst is stalled; verify clean recovery."""
    tb = CacheTestbench(dut)
    await tb.reset()
    tb.ar_ready_prob = 0.0

    # Launch CPU read manually and step until m_axi_arvalid == 1
    dut.cpu_req_valid.value = 1
    dut.cpu_req_op.value = OP_READ
    dut.cpu_req_cacheable.value = 1
    dut.cpu_req_addr.value = 0x0100
    await tb.step_cycle()
    dut.cpu_req_valid.value = 0
    for _ in range(5):
        await tb.step_cycle()
    assert safe_int(dut.m_axi_arvalid) == 1

    # Assert async reset mid-stall
    dut.rst_n.value = 0
    await Timer(2, units="ns")
    assert safe_int(dut.m_axi_arvalid) == 0
    assert safe_int(dut.cpu_resp_valid) == 0

    tb.ar_ready_prob = 1.0
    await tb.reset()
    tb.write_word(0x0100, 0xABCD_EF01)
    rd, err = await tb.issue(OP_READ, addr=0x0100)
    assert err == 0 and rd == 0xABCD_EF01
