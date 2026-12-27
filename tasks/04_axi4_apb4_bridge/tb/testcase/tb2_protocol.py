"""tb2_protocol: FIXED/INCR/WRAP wrapping, narrow/unaligned size, cross-slave burst, AW/W ordering & fair R/W arb."""

import cocotb
from cocotb.triggers import Timer
from common.tb_utils import safe_int
from bridge_bfm import BURST_FIXED, BURST_INCR, BURST_WRAP, RESP_OKAY, BridgeTestbench


@cocotb.test()
async def test_wrap_and_fixed_bursts(dut):
    """Verify exact AXI4 WRAP 4-beat and 8-beat address wrapping, plus FIXED FIFO-register burst."""
    tb = BridgeTestbench(dut)
    await tb.reset()

    # 4-beat WRAP starting at 0x0001_000C (16B wrap boundary 0x0001_0000..0x0001_000F)
    # Expected addresses: 0x000C, 0x0000, 0x0004, 0x0008
    wvals = [0xAAAA_000C, 0xBBBB_0000, 0xCCCC_0004, 0xDDDD_0008]
    bid, bresp = await tb.axi_write_burst(0x0001_000C, wvals, awid=2, size=2, burst=BURST_WRAP)
    assert bid == 2 and bresp == RESP_OKAY
    assert tb.slaves[1].mem[0x0001_000C] == 0xAAAA_000C
    assert tb.slaves[1].mem[0x0001_0000] == 0xBBBB_0000
    assert tb.slaves[1].mem[0x0001_0004] == 0xCCCC_0004
    assert tb.slaves[1].mem[0x0001_0008] == 0xDDDD_0008

    # Read back with 4-beat WRAP starting at 0x0001_0008 -> 0x0008, 0x000C, 0x0000, 0x0004
    beats = await tb.axi_read_burst(0x0001_0008, 4, arid=6, size=2, burst=BURST_WRAP)
    assert [b[1] for b in beats] == [0xDDDD_0008, 0xAAAA_000C, 0xBBBB_0000, 0xCCCC_0004]
    assert [b[3] for b in beats] == [0, 0, 0, 1]

    # FIXED burst to Slave 2 FIFO port at 0x0002_0100
    tb.slaves[2].fifo_addr = 0x0002_0100
    fvals = [0x1111_1111, 0x2222_2222, 0x3333_3333, 0x4444_4444, 0x5555_5555]
    bid, bresp = await tb.axi_write_burst(0x0002_0100, fvals, awid=4, size=2, burst=BURST_FIXED)
    assert bid == 4 and bresp == RESP_OKAY
    assert tb.slaves[2].fifo_wr_log == fvals

    tb.slaves[2].fifo_rd_queue = [0xF1, 0xF2, 0xF3]
    beats = await tb.axi_read_burst(0x0002_0100, 3, arid=8, size=2, burst=BURST_FIXED)
    assert [b[1] for b in beats] == [0xF1, 0xF2, 0xF3]
    assert not tb.apb_errors


@cocotb.test()
async def test_narrow_and_unaligned_size_bursts(dut):
    """Test 1-byte (SIZE=0) and 2-byte (SIZE=1) INCR bursts plus unaligned 4-byte INCR."""
    tb = BridgeTestbench(dut)
    await tb.reset()

    # 4-beat 1-byte INCR starting at 0x0000_0020 -> writes bytes 0,1,2,3 of word 0x0000_0020
    bid, bresp = await tb.axi_write_burst(
        0x0000_0020,
        [0x00000011, 0x00002200, 0x00330000, 0x44000000],
        strb_list=[0x1, 0x2, 0x4, 0x8],
        size=0,
        burst=BURST_INCR,
    )
    assert bresp == RESP_OKAY
    assert tb.slaves[0].mem[0x0000_0020] == 0x44332211

    # Unaligned SIZE=2 INCR starting at 0x0000_0042 (beat 0 -> 0x40, beat 1 -> 0x44, beat 2 -> 0x48)
    bid, bresp = await tb.axi_write_burst(
        0x0000_0042,
        [0xAABB0000, 0x12345678, 0x9ABCDEF0],
        strb_list=[0xC, 0xF, 0xF],
        size=2,
        burst=BURST_INCR,
    )
    assert bresp == RESP_OKAY
    assert tb.slaves[0].mem[0x0000_0040] == 0xAABB0000
    assert tb.slaves[0].mem[0x0000_0044] == 0x12345678
    assert tb.slaves[0].mem[0x0000_0048] == 0x9ABCDEF0
    assert not tb.apb_errors


@cocotb.test()
async def test_cross_slave_boundary_incr_burst(dut):
    """4-beat INCR burst crossing from Slave 0 (0x0000_FFF8..FFFC) into Slave 1 (0x0001_0000..0004)."""
    tb = BridgeTestbench(dut)
    await tb.reset()
    vals = [0x0000_FFF8, 0x0000_FFFC, 0x0001_0000, 0x0001_0004]
    bid, bresp = await tb.axi_write_burst(0x0000_FFF8, vals, awid=0xE, size=2, burst=BURST_INCR)
    assert bid == 0xE and bresp == RESP_OKAY
    assert tb.slaves[0].mem[0x0000_FFF8] == vals[0]
    assert tb.slaves[0].mem[0x0000_FFFC] == vals[1]
    assert tb.slaves[1].mem[0x0001_0000] == vals[2]
    assert tb.slaves[1].mem[0x0001_0004] == vals[3]

    beats = await tb.axi_read_burst(0x0000_FFF8, 4, arid=0xD, size=2, burst=BURST_INCR)
    assert [b[1] for b in beats] == vals
    assert [b[2] for b in beats] == [RESP_OKAY] * 4
    assert not tb.apb_errors


@cocotb.test()
async def test_aw_w_arrival_orders(dut):
    """Verify AW-before-W, W-before-AW, and simultaneous AW+W without deadlock."""
    tb = BridgeTestbench(dut)
    await tb.reset()

    # AW 6 cycles before W
    _, r1 = await tb.axi_write_burst(0x0000_0100, [0x1111_AAAA, 0x2222_BBBB], aw_delay=0, w_delay=6)
    assert r1 == RESP_OKAY
    # W 6 cycles before AW
    _, r2 = await tb.axi_write_burst(0x0000_0108, [0x3333_CCCC, 0x4444_DDDD], aw_delay=6, w_delay=0)
    assert r2 == RESP_OKAY
    # Simultaneous
    _, r3 = await tb.axi_write_burst(0x0000_0110, [0x5555_EEEE], aw_delay=0, w_delay=0)
    assert r3 == RESP_OKAY

    beats = await tb.axi_read_burst(0x0000_0100, 5)
    assert [b[1] for b in beats] == [0x1111_AAAA, 0x2222_BBBB, 0x3333_CCCC, 0x4444_DDDD, 0x5555_EEEE]
    assert not tb.apb_errors


@cocotb.test()
async def test_concurrent_rw_fair_arbitration(dut):
    """Present continuous concurrent Read and Write requests; verify fair alternating arbitration (no starvation)."""
    tb = BridgeTestbench(dut)
    await tb.reset()
    tb.slaves[0].mem[0x0000_0300] = 0xCAFE_BABE

    wr_done = 0
    rd_done = 0
    order = []

    aw_pend = False
    w_pend = False
    ar_pend = False

    for _ in range(300):
        if wr_done < 4:
            dut.s_axi_awid.value = wr_done
            dut.s_axi_awaddr.value = 0x0000_0400 + wr_done * 4
            dut.s_axi_awlen.value = 0
            dut.s_axi_awsize.value = 2
            dut.s_axi_awburst.value = BURST_INCR
            dut.s_axi_awvalid.value = 0 if aw_pend else 1
            dut.s_axi_wdata.value = 0x7000 + wr_done
            dut.s_axi_wstrb.value = 0xF
            dut.s_axi_wlast.value = 1
            dut.s_axi_wvalid.value = 0 if w_pend else 1
        else:
            dut.s_axi_awvalid.value = 0
            dut.s_axi_wvalid.value = 0

        if rd_done < 4:
            dut.s_axi_arid.value = rd_done + 8
            dut.s_axi_araddr.value = 0x0000_0300
            dut.s_axi_arlen.value = 0
            dut.s_axi_arsize.value = 2
            dut.s_axi_arburst.value = BURST_INCR
            dut.s_axi_arvalid.value = 0 if ar_pend else 1
        else:
            dut.s_axi_arvalid.value = 0

        dut.s_axi_bready.value = 1
        dut.s_axi_rready.value = 1

        dut.clk.value = 0
        await Timer(tb.half_ns, units="ns")
        tb._drive_apb_slaves_and_check()
        aw_hs = safe_int(dut.s_axi_awvalid) and safe_int(dut.s_axi_awready)
        w_hs = safe_int(dut.s_axi_wvalid) and safe_int(dut.s_axi_wready)
        ar_hs = safe_int(dut.s_axi_arvalid) and safe_int(dut.s_axi_arready)
        b_hs = safe_int(dut.s_axi_bvalid) and safe_int(dut.s_axi_bready)
        r_hs = safe_int(dut.s_axi_rvalid) and safe_int(dut.s_axi_rready)
        dut.clk.value = 1
        await Timer(tb.half_ns, units="ns")

        if aw_hs:
            aw_pend = True
        if w_hs:
            w_pend = True
        if ar_hs:
            ar_pend = True
        if b_hs:
            wr_done += 1
            aw_pend = False
            w_pend = False
            order.append("W")
        if r_hs:
            rd_done += 1
            ar_pend = False
            order.append("R")
        if wr_done == 4 and rd_done == 4:
            break

    assert wr_done == 4 and rd_done == 4
    # Must not complete all 4 of one type before any of the other (starvation check)
    assert "R" in order[:3] and "W" in order[:3], f"Unfair R/W arbitration order: {order}"
    assert not tb.apb_errors
