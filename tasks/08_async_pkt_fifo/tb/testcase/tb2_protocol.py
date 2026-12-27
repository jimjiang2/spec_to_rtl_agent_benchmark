"""tb2_protocol: Extreme async clock ratios (7:1, 1:7, irrational), full backpressure, AXI-Stream stability."""

import random
import cocotb
from common.tb_utils import get_seed, safe_int
from axis_pkt_bfm import DualClockPktHarness


@cocotb.test()
async def test_fast_write_slow_read_7to1(dut):
    """s_clk 7x faster than m_clk (7ns vs 49ns); fill FIFO under backpressure mode and drain cleanly."""
    h = DualClockPktHarness(dut, s_period_ps=7_000, m_period_ps=49_000, drop_on_ovf=0)
    await h.reset()
    pkts = [[((p << 16) | b, 0xF if b < 5 else 0x3) for b in range(6)] for p in range(16)]
    for p in pkts:
        h.enqueue_packet(p)
    await h.wait_packets(len(pkts), max_events=100_000)
    assert h.rx_packets == pkts, "7:1 fast-write slow-read mismatch"
    assert safe_int(dut.drop_ovf_cnt) == 0


@cocotb.test()
async def test_slow_write_fast_read_1to7(dut):
    """m_clk 7x faster than s_clk (49ns vs 7ns) with variable-length packets."""
    h = DualClockPktHarness(dut, s_period_ps=49_000, m_period_ps=7_000, drop_on_ovf=0)
    await h.reset()
    pkts = [[((p << 8) | b, 0xF) for b in range(1 + (p % 7))] for p in range(16)]
    for p in pkts:
        h.enqueue_packet(p)
    await h.wait_packets(len(pkts), max_events=100_000)
    assert h.rx_packets == pkts, "1:7 slow-write fast-read mismatch"


@cocotb.test()
async def test_irrational_clock_ratio_backpressure(dut):
    """Irrational clock ratio (10.0ns vs 13.73ns) with heavy random m_axis_tready stalls (checking stability)."""
    rng = random.Random(get_seed())
    h = DualClockPktHarness(dut, s_period_ps=10_000, m_period_ps=13_730, drop_on_ovf=0)
    h.tx_rng = random.Random(get_seed() + 1)
    h.rx_rng = random.Random(get_seed() + 2)
    h.tx_idle_prob = 0.12
    h.m_ready_prob = 0.35
    await h.reset()

    pkts = [
        [(rng.randint(0, 0xFFFFFFFF), rng.randint(1, 0xF)) for _ in range(rng.randint(1, 10))]
        for _ in range(25)
    ]
    for p in pkts:
        h.enqueue_packet(p)
    await h.wait_packets(len(pkts), max_events=150_000)
    assert h.rx_packets == pkts, "Irrational clock ratio backpressure mismatch"


@cocotb.test()
async def test_full_capacity_64beat_packet(dut):
    """Send a single packet occupying all 64 beats (exact DEPTH) followed by another packet."""
    h = DualClockPktHarness(dut, s_period_ps=10_000, m_period_ps=11_300, drop_on_ovf=0)
    h.m_ready_prob = 0.8
    await h.reset()
    p64 = [(0x64000000 | i, 0xF) for i in range(64)]
    p4 = [(0x04000000 | i, 0xF) for i in range(4)]
    h.enqueue_packet(p64)
    h.enqueue_packet(p4)
    await h.wait_packets(2)
    assert h.rx_packets == [p64, p4], "Exact-DEPTH 64-beat packet failed"
