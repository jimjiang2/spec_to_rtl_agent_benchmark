"""tb4_stress_rand: 160+ randomized packets with error/overflow injection & backpressure across irrational clocks."""

import random
import cocotb
from common.tb_utils import get_seed, safe_int
from axis_pkt_bfm import DualClockPktHarness


@cocotb.test()
async def test_random_backpressure_and_errors_fast_to_slow(dut):
    """80 random packets (incl. 22% tuser_err drops) on 9.0ns -> 21.7ns clocks with random tready stalls."""
    rng = random.Random(get_seed())
    h = DualClockPktHarness(dut, s_period_ps=9_000, m_period_ps=21_700, drop_on_ovf=0)
    h.tx_rng = random.Random(get_seed() + 11)
    h.rx_rng = random.Random(get_seed() + 17)
    h.tx_idle_prob = 0.15
    h.m_ready_prob = 0.65
    await h.reset()

    expected_good = []
    err_count = 0
    for _ in range(80):
        length = rng.randint(1, 14)
        beats = [(rng.randint(0, 0xFFFFFFFF), rng.randint(1, 0xF)) for _ in range(length)]
        is_err = (rng.random() < 0.22)
        err_idx = rng.randint(0, length - 1) if is_err else None
        h.enqueue_packet(beats, err_beat_idx=err_idx)
        if is_err:
            err_count += 1
        else:
            expected_good.append(beats)

    await h.drain_tx(max_events=200_000)
    await h.wait_packets(len(expected_good), max_events=200_000)
    assert h.rx_packets == expected_good, "Fast->slow random packet scoreboard mismatch"
    assert safe_int(dut.drop_err_cnt) == err_count, (
        f"drop_err_cnt mismatch: got {safe_int(dut.drop_err_cnt)}, exp {err_count}"
    )


@cocotb.test()
async def test_random_drop_on_overflow_and_errors(dut):
    """80 random packets with drop_on_overflow=1, slow consumer, errors & oversized bursts: verify atomic integrity & exact drop accounting."""
    rng = random.Random(get_seed() + 99)
    h = DualClockPktHarness(dut, s_period_ps=7_000, m_period_ps=19_300, drop_on_ovf=1)
    h.tx_rng = random.Random(get_seed() + 101)
    h.rx_rng = random.Random(get_seed() + 109)
    h.tx_idle_prob = 0.05
    h.m_ready_prob = 0.45
    await h.reset()

    valid_by_id = {}
    err_count = 0
    sent_non_err = 0

    for pid in range(80):
        length = rng.choice([1, 2, 5, 12, 20, 70]) if (pid % 15 == 0) else rng.randint(2, 16)
        beats = [((pid << 16) | i, 0xF if i < length - 1 else rng.randint(1, 0xF)) for i in range(length)]
        is_err = (rng.random() < 0.15)
        err_idx = rng.randint(0, length - 1) if is_err else None
        if is_err:
            err_count += 1
        else:
            sent_non_err += 1
            valid_by_id[pid] = beats
        h.enqueue_packet(beats, err_beat_idx=err_idx)

    await h.drain_tx(max_events=200_000)
    # Drain all remaining committed packets
    h.m_ready_prob = 1.0
    await h.run_for_ps(4_000_000)  # ~200 m_clk cycles

    assert not h._cur_rx, "Partial trailing packet received without tlast!"
    last_pid = -1
    for pkt in h.rx_packets:
        pid = pkt[0][0] >> 16
        assert pid in valid_by_id, f"Errored or unknown packet id {pid} leaked to output!"
        assert pid > last_pid, f"Out-of-order packet id {pid} after {last_pid}"
        assert pkt == valid_by_id[pid], f"Corrupted packet body for pid={pid}!"
        last_pid = pid

    got_err = safe_int(dut.drop_err_cnt)
    got_ovf = safe_int(dut.drop_ovf_cnt)
    assert got_err == err_count, f"drop_err_cnt={got_err}, expected {err_count}"
    assert len(h.rx_packets) + got_ovf == sent_non_err, (
        f"Packet accounting mismatch: recvd={len(h.rx_packets)} + drop_ovf={got_ovf} != sent_non_err={sent_non_err}"
    )
    assert got_ovf > 0, "Expected at least some overflow drops during stress test"
