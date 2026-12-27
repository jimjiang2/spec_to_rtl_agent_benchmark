"""tb3_corner_error: Unmapped DECERR, sticky BRESP precedence, backpressure stability, APB timeout, async reset."""

import cocotb
from common.tb_utils import safe_int
from bridge_bfm import BURST_INCR, RESP_DECERR, RESP_OKAY, RESP_SLVERR, BridgeTestbench


@cocotb.test()
async def test_unmapped_decerr_no_psel_and_w_drain(dut):
    """Unmapped write & read bursts must return DECERR (2'b11), drain all W beats, and NEVER assert PSEL."""
    tb = BridgeTestbench(dut)
    await tb.reset()
    tb.psel_events = 0

    bid, bresp = await tb.axi_write_burst(0x0004_0000, [1, 2, 3, 4], awid=0xA, burst=BURST_INCR)
    assert bid == 0xA and bresp == RESP_DECERR
    assert tb.psel_events == 0, "Unmapped write must NOT assert any m_apb_psel!"

    beats = await tb.axi_read_burst(0x0005_0010, 3, arid=0xB, burst=BURST_INCR)
    assert beats == [(0xB, 0, RESP_DECERR, 0), (0xB, 0, RESP_DECERR, 0), (0xB, 0, RESP_DECERR, 1)]
    assert tb.psel_events == 0, "Unmapped read must NOT assert any m_apb_psel!"
    assert not tb.apb_errors


@cocotb.test()
async def test_sticky_bresp_precedence_and_perbeat_rresp(dut):
    """Verify OKAY < SLVERR < DECERR sticky aggregation on write burst and exact per-beat RRESP on read burst."""
    tb = BridgeTestbench(dut)
    await tb.reset()
    tb.slaves[3].err_addrs.add(0x0003_FFF8)
    tb.slaves[3].mem[0x0003_FFF4] = 0x1111_2222
    tb.slaves[3].mem[0x0003_FFFC] = 0x3333_4444

    # 1) Write burst hitting OKAY (0xFFF4) + SLVERR (0xFFF8) + OKAY (0xFFFC) -> BRESP == SLVERR
    bid, bresp = await tb.axi_write_burst(0x0003_FFF4, [0xAAAA, 0xBBBB, 0xCCCC], awid=1)
    assert bid == 1 and bresp == RESP_SLVERR
    assert tb.slaves[3].mem[0x0003_FFF4] == 0xAAAA
    assert tb.slaves[3].mem[0x0003_FFFC] == 0xCCCC

    # 2) Write burst hitting OKAY (0xFFF4) + SLVERR (0xFFF8) + OKAY (0xFFFC) + UNMAPPED (0x4_0000) -> BRESP == DECERR!
    bid, bresp = await tb.axi_write_burst(0x0003_FFF4, [0x1111, 0x2222, 0x3333, 0x4444], awid=2)
    assert bid == 2 and bresp == RESP_DECERR

    # 3) Read burst across same 4 addresses -> per-beat [OKAY, SLVERR, OKAY, DECERR]!
    beats = await tb.axi_read_burst(0x0003_FFF4, 4, arid=3)
    assert [b[2] for b in beats] == [RESP_OKAY, RESP_SLVERR, RESP_OKAY, RESP_DECERR]
    assert beats[0][1] == 0x1111 and beats[2][1] == 0x3333
    assert [b[3] for b in beats] == [0, 0, 0, 1]
    assert not tb.apb_errors


@cocotb.test()
async def test_pready_bready_rready_backpressure(dut):
    """Multi-cycle PREADY wait-states combined with BREADY and RREADY stall backpressure."""
    tb = BridgeTestbench(dut)
    await tb.reset()
    tb.slaves[2].wait_states = 5

    vals = [0xDEAD_0001, 0xDEAD_0002, 0xDEAD_0003, 0xDEAD_0004]
    bid, bresp = await tb.axi_write_burst(0x0002_0080, vals, awid=4, bready_delay=6)
    assert bid == 4 and bresp == RESP_OKAY

    beats = await tb.axi_read_burst(0x0002_0080, 4, arid=5, rready_stall_cycles=4)
    assert [b[1] for b in beats] == vals
    assert [b[2] for b in beats] == [RESP_OKAY] * 4
    assert not tb.apb_errors


@cocotb.test()
async def test_perbeat_apb_hang_timeout_and_recovery(dut):
    """Slave hangs PREADY=0 on beat 1 -> bridge times out with SLVERR, finishes beat 2 OKAY, and recovers cleanly."""
    tb = BridgeTestbench(dut)
    await tb.reset()
    tb.slaves[1].hang_addrs.add(0x0001_0004)
    tb.slaves[1].mem[0x0001_0000] = 0x1000_0001
    tb.slaves[1].mem[0x0001_0008] = 0x1000_0003

    # 3-beat read where beat 1 hangs -> per-beat [OKAY, SLVERR(timeout), OKAY]
    beats = await tb.axi_read_burst(0x0001_0000, 3, arid=7)
    assert [b[2] for b in beats] == [RESP_OKAY, RESP_SLVERR, RESP_OKAY], f"Unexpected timeout RRESP: {beats}"
    assert beats[0][1] == 0x1000_0001 and beats[2][1] == 0x1000_0003

    # 2-beat write where beat 1 hangs -> sticky SLVERR, then clean recovery on Slave 0!
    bid, bresp = await tb.axi_write_burst(0x0001_0000, [0x5555, 0x6666], awid=8)
    assert bid == 8 and bresp == RESP_SLVERR

    bid2, bresp2 = await tb.axi_write_burst(0x0000_0010, [0x7777_8888], awid=9)
    assert bid2 == 9 and bresp2 == RESP_OKAY
    assert (await tb.axi_read_burst(0x0000_0010, 1, arid=10)) == [(10, 0x7777_8888, RESP_OKAY, 1)]
    assert not tb.apb_errors


@cocotb.test()
async def test_mid_burst_async_reset_recovery(dut):
    """Assert async reset in the middle of a stalled APB burst and verify full recovery."""
    tb = BridgeTestbench(dut)
    await tb.reset()
    tb.slaves[0].wait_states = 10

    dut.s_axi_awid.value = 1
    dut.s_axi_awaddr.value = 0x0000_0000
    dut.s_axi_awlen.value = 3
    dut.s_axi_awsize.value = 2
    dut.s_axi_awburst.value = BURST_INCR
    dut.s_axi_awvalid.value = 1
    dut.s_axi_wdata.value = 0xABCD
    dut.s_axi_wstrb.value = 0xF
    dut.s_axi_wlast.value = 0
    dut.s_axi_wvalid.value = 1
    for _ in range(5):
        await tb.step_cycle()

    dut.rst_n.value = 0
    tb.monitor_enabled = False
    await tb.step_cycle()
    assert safe_int(dut.m_apb_psel) == 0 and safe_int(dut.m_apb_penable) == 0

    tb.slaves[0].wait_states = 0
    await tb.reset()
    bid, bresp = await tb.axi_write_burst(0x0000_0020, [0xFACE_B00C], awid=3)
    assert bid == 3 and bresp == RESP_OKAY
    assert (await tb.axi_read_burst(0x0000_0020, 1, arid=4)) == [(4, 0xFACE_B00C, RESP_OKAY, 1)]
    assert not tb.apb_errors
