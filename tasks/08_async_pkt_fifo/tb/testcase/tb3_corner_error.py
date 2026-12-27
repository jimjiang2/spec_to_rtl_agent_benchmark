"""tb3_corner_error: Atomic rollback on tuser_err (first/mid/last), drop_on_overflow, >DEPTH packet, reset."""

import cocotb
from common.tb_utils import safe_int
from axis_pkt_bfm import DualClockPktHarness


@cocotb.test()
async def test_atomic_drop_on_tuser_err_positions(dut):
    """Inject tuser_err on beat 0, middle beat, and tlast; zero bad bytes may leak and drop_err_cnt==3."""
    h = DualClockPktHarness(dut, s_period_ps=10_000, m_period_ps=13_300, drop_on_ovf=0)
    await h.reset()
    good1 = [(0x1000 | i, 0xF) for i in range(4)]
    bad_first = [(0xBAD100 | i, 0xF) for i in range(5)]
    bad_mid = [(0xBAD200 | i, 0xF) for i in range(6)]
    bad_last = [(0xBAD300 | i, 0xF) for i in range(4)]
    good2 = [(0x2000 | i, 0xF) for i in range(5)]

    h.enqueue_packet(good1)
    h.enqueue_packet(bad_first, err_beat_idx=0)
    h.enqueue_packet(bad_mid, err_beat_idx=3)
    h.enqueue_packet(bad_last, err_beat_idx=3)
    h.enqueue_packet(good2)

    await h.drain_tx()
    await h.wait_packets(2)
    assert h.rx_packets == [good1, good2], f"Errored packet leaked or corrupted good packets: {h.rx_packets}"
    assert safe_int(dut.drop_err_cnt) == 3, f"Expected drop_err_cnt=3, got {safe_int(dut.drop_err_cnt)}"
    assert safe_int(dut.drop_ovf_cnt) == 0


@cocotb.test()
async def test_drop_on_overflow_atomic_rollback(dut):
    """With m_axis_tready=0 and drop_on_overflow=1, commit 60 beats then send a 10-beat packet -> must rollback & drop."""
    h = DualClockPktHarness(dut, s_period_ps=10_000, m_period_ps=10_000, drop_on_ovf=1)
    await h.reset()
    h.m_ready_enabled = False

    # Commit 3 packets of 20 beats = 60 beats (fits in 64-beat FIFO)
    p1 = [(0x1000 | i, 0xF) for i in range(20)]
    p2 = [(0x2000 | i, 0xF) for i in range(20)]
    p3 = [(0x3000 | i, 0xF) for i in range(20)]
    h.enqueue_packet(p1)
    h.enqueue_packet(p2)
    h.enqueue_packet(p3)
    await h.drain_tx()

    # Only 4 slots free! Send a 10-beat packet -> MUST NOT stall s_axis_tready, MUST rollback atomically!
    p_ovf = [(0xEE00 | i, 0xF) for i in range(10)]
    h.enqueue_packet(p_ovf)
    await h.drain_tx()
    assert safe_int(dut.drop_ovf_cnt) == 1, f"Expected drop_ovf_cnt=1, got {safe_int(dut.drop_ovf_cnt)}"

    # Because p_ovf rolled back, those 4 free slots MUST still accept a 4-beat good packet!
    p4 = [(0x4000 | i, 0xF) for i in range(4)]
    h.enqueue_packet(p4)
    await h.drain_tx()
    assert safe_int(dut.drop_ovf_cnt) == 1

    # Now drain all 4 committed packets -> zero bytes from p_ovf!
    h.m_ready_enabled = True
    await h.wait_packets(4)
    assert h.rx_packets == [p1, p2, p3, p4], "Overflow rollback corrupted committed packets or failed to reclaim RAM!"


@cocotb.test()
async def test_oversized_packet_drop_no_deadlock(dut):
    """Send an 80-beat packet (> DEPTH=64) in drop_on_overflow=1 mode; must drop cleanly and accept next good packet."""
    h = DualClockPktHarness(dut, s_period_ps=10_000, m_period_ps=14_100, drop_on_ovf=1)
    await h.reset()
    p_giant = [(0x9900 | i, 0xF) for i in range(80)]
    p_good = [(0x5500 | i, 0xF) for i in range(6)]

    h.enqueue_packet(p_giant)
    await h.drain_tx()
    assert safe_int(dut.drop_ovf_cnt) == 1
    h.enqueue_packet(p_good)
    await h.wait_packets(1)
    assert h.rx_packets == [p_good], "Oversized packet leaked bytes or broke subsequent commit"


@cocotb.test()
async def test_err_priority_over_overflow(dut):
    """Packet that has BOTH tuser_err and overflow must increment drop_err_cnt only (not drop_ovf_cnt)."""
    h = DualClockPktHarness(dut, s_period_ps=10_000, m_period_ps=10_000, drop_on_ovf=1)
    await h.reset()
    h.m_ready_enabled = False

    p_giant_err = [(0x7700 | i, 0xF) for i in range(70)]
    h.enqueue_packet(p_giant_err, err_beat_idx=2)
    await h.drain_tx()
    assert safe_int(dut.drop_err_cnt) == 1, f"Expected drop_err_cnt=1, got {safe_int(dut.drop_err_cnt)}"
    assert safe_int(dut.drop_ovf_cnt) == 0, f"Expected drop_ovf_cnt=0 (err priority), got {safe_int(dut.drop_ovf_cnt)}"


@cocotb.test()
async def test_mid_packet_dual_reset_recovery(dut):
    """Assert dual reset mid-packet while committed packets sit in FIFO; verify clean recovery."""
    h = DualClockPktHarness(dut, s_period_ps=10_000, m_period_ps=13_000, drop_on_ovf=0)
    await h.reset()
    h.m_ready_enabled = False
    h.enqueue_packet([(0x1234, 0xF), (0x5678, 0xF)])
    h.enqueue_partial_beats([(0xDEAD, 0xF)])
    await h.drain_tx()

    # Reset both domains cleanly
    await h.reset()
    assert safe_int(dut.m_axis_tvalid) == 0
    h.m_ready_enabled = True
    p_after = [(0xCAFE00 | i, 0xF) for i in range(3)]
    h.enqueue_packet(p_after)
    await h.wait_packets(1)
    assert h.rx_packets == [p_after]
