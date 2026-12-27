"""tb1_smoke: Reset outputs, basic multi-beat packet, store-and-forward gating, single-beat packet."""

import cocotb
from common.tb_utils import safe_int
from axis_pkt_bfm import DualClockPktHarness


@cocotb.test()
async def test_reset_outputs(dut):
    """Verify reset pin values and zeroed counters/levels."""
    h = DualClockPktHarness(dut, s_period_ps=10_000, m_period_ps=12_000)
    await h.reset()
    assert safe_int(dut.m_axis_tvalid) == 0
    assert safe_int(dut.drop_err_cnt) == 0
    assert safe_int(dut.drop_ovf_cnt) == 0
    assert safe_int(dut.s_fifo_level) == 0
    assert safe_int(dut.m_fifo_level) == 0


@cocotb.test()
async def test_basic_multibeat_packet(dut):
    """Send a 5-beat packet across async clocks and verify exact data/keep/last preservation."""
    h = DualClockPktHarness(dut, s_period_ps=10_000, m_period_ps=13_700)
    await h.reset()
    pkt = [(0x11223344, 0xF), (0x55667788, 0xF), (0x99AABBCC, 0xF), (0xDDEEFF00, 0xF), (0x00001234, 0x3)]
    h.enqueue_packet(pkt)
    await h.wait_packets(1)
    assert h.rx_packets == [pkt], f"Packet mismatch: got={h.rx_packets}"


@cocotb.test()
async def test_store_and_forward_gating(dut):
    """Verify ZERO beats appear on m_axis_tvalid before s_axis_tlast arrives."""
    h = DualClockPktHarness(dut, s_period_ps=10_000, m_period_ps=10_000)
    await h.reset()
    h.m_ready_enabled = True

    # Send 4 beats WITHOUT tlast
    h.enqueue_partial_beats([(0xAA00 + i, 0xF) for i in range(4)])
    await h.drain_tx()
    # Run 20 m_clk cycles -> m_axis_tvalid MUST remain 0!
    await h.run_for_ps(200_000)
    assert not h.saw_m_valid, "Store-and-forward violated: beat leaked before tlast!"
    assert len(h.rx_packets) == 0

    # Now send final tlast beat -> all 5 beats emerge intact
    h.enqueue_packet([(0xAA04, 0x7)])
    await h.wait_packets(1)
    exp = [(0xAA00 + i, 0xF) for i in range(4)] + [(0xAA04, 0x7)]
    assert h.rx_packets == [exp], f"Committed packet mismatch: {h.rx_packets}"


@cocotb.test()
async def test_single_beat_packets(dut):
    """Verify back-to-back 1-beat packets commit cleanly without losing any packet."""
    h = DualClockPktHarness(dut, s_period_ps=10_000, m_period_ps=17_300)
    await h.reset()
    pkts = [[(0xDEAD0000 | i, (i % 15) + 1)] for i in range(12)]
    for p in pkts:
        h.enqueue_packet(p)
    await h.wait_packets(len(pkts))
    assert h.rx_packets == pkts, "Single-beat packet stream mismatch"
