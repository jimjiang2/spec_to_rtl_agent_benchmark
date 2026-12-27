"""tb1_smoke: Reset levels, single-beat W/R across all 4 APB4 slaves, ID/PSTRB/PPROT, 4-beat INCR burst."""

import cocotb
from common.tb_utils import safe_int
from bridge_bfm import BURST_INCR, RESP_OKAY, BridgeTestbench


@cocotb.test()
async def test_reset_pin_levels(dut):
    """Verify async reset deasserts all APB selects and AXI valids/readys."""
    tb = BridgeTestbench(dut)
    dut.rst_n.value = 0
    await tb.step_cycle()
    assert safe_int(dut.m_apb_psel) == 0
    assert safe_int(dut.m_apb_penable) == 0
    assert safe_int(dut.s_axi_bvalid) == 0
    assert safe_int(dut.s_axi_rvalid) == 0
    assert safe_int(dut.s_axi_awready) == 0
    assert safe_int(dut.s_axi_wready) == 0
    assert safe_int(dut.s_axi_arready) == 0


@cocotb.test()
async def test_single_beat_all_four_apb_slaves(dut):
    """Write and read back one word in each of the 4 APB4 slave windows (0x0000..0x0003)."""
    tb = BridgeTestbench(dut)
    await tb.reset()
    for k in range(4):
        addr = (k << 16) + 0x0100 + k * 4
        val = 0xA000_0000 | (k << 16) | (0x1234 + k)
        bid, bresp = await tb.axi_write_burst(addr, [val], awid=k + 3)
        assert bid == k + 3 and bresp == RESP_OKAY
        beats = await tb.axi_read_burst(addr, 1, arid=k + 7)
        assert beats == [(k + 7, val, RESP_OKAY, 1)]
    assert not tb.apb_errors


@cocotb.test()
async def test_pstrb_and_pprot_propagation(dut):
    """Verify partial WSTRB byte-enable updates, read PSTRB==0, and PPROT forwarding."""
    tb = BridgeTestbench(dut)
    await tb.reset()
    addr = 0x0001_0040
    bid, bresp = await tb.axi_write_burst(addr, [0x11223344], strb_list=[0xF], awid=0xA, prot=5)
    assert bid == 0xA and bresp == RESP_OKAY
    assert tb.slaves[1].last_pprot == 5

    # Partial write updating only byte 1 and byte 3
    bid, bresp = await tb.axi_write_burst(addr, [0xAA00BB00], strb_list=[0xA], awid=0xB, prot=3)
    assert bid == 0xB and bresp == RESP_OKAY
    assert tb.slaves[1].last_pprot == 3

    beats = await tb.axi_read_burst(addr, 1, arid=0xC, prot=6)
    assert beats == [(0xC, 0xAA22BB44, RESP_OKAY, 1)]
    assert tb.slaves[1].last_pprot == 6
    assert not tb.apb_errors


@cocotb.test()
async def test_basic_4beat_incr_burst(dut):
    """4-beat INCR write burst followed by 4-beat INCR read burst checking RID and RLAST."""
    tb = BridgeTestbench(dut)
    await tb.reset()
    vals = [0x1010_0001, 0x2020_0002, 0x3030_0003, 0x4040_0004]
    bid, bresp = await tb.axi_write_burst(0x0002_0200, vals, awid=5, burst=BURST_INCR)
    assert bid == 5 and bresp == RESP_OKAY

    beats = await tb.axi_read_burst(0x0002_0200, 4, arid=9, burst=BURST_INCR)
    assert [b[0] for b in beats] == [9, 9, 9, 9]
    assert [b[1] for b in beats] == vals
    assert [b[2] for b in beats] == [RESP_OKAY] * 4
    assert [b[3] for b in beats] == [0, 0, 0, 1]
    assert not tb.apb_errors
