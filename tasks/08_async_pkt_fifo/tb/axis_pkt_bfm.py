"""Single-coroutine discrete-event dual-clock AXI-Stream packet simulator for 08_async_pkt_fifo.

Zero concurrent VPI edge callbacks (pure Timer stepping) -> 100% immune to VCS 2018.09 VPI crashes
while supporting arbitrary irrational s_clk / m_clk ratios with picosecond accuracy.
"""

from collections import deque
import random
from cocotb.triggers import Timer
from common.tb_utils import safe_int


class DualClockPktHarness:
    """Drives asynchronous s_clk and m_clk in a single deterministic event loop."""

    def __init__(self, dut, s_period_ps: int = 10_000, m_period_ps: int = 13_700, drop_on_ovf: int = 0):
        self.dut = dut
        self.s_half = max(s_period_ps // 2, 1000)
        self.m_half = max(m_period_ps // 2, 1000)
        self.now_ps = 0
        self.s_clk_val = 0
        self.m_clk_val = 0
        self.next_s_ps = self.s_half
        self.next_m_ps = self.m_half
        self.drop_on_ovf = drop_on_ovf

        # Ingress TX queue: deque of (tdata, tkeep, tlast, tuser_err)
        self.tx_queue: deque[tuple[int, int, int, int]] = deque()
        self.tx_driving = False
        self.tx_cur = (0, 0, 0, 0)
        self.tx_idle_prob = 0.0
        self.tx_rng = random.Random(1)

        # Egress RX state & AXI-Stream stability checker
        self.rx_packets: list[list[tuple[int, int]]] = []
        self._cur_rx: list[tuple[int, int]] = []
        self._held_m = None
        self.m_ready_enabled = True
        self.m_ready_prob = 1.0
        self.m_ready_cur = 0
        self.rx_rng = random.Random(2)

        # Diagnostics
        self.saw_m_valid = False

    async def reset(self):
        self.s_clk_val = 0
        self.m_clk_val = 0
        self.dut.s_clk.value = 0
        self.dut.m_clk.value = 0
        self.dut.s_rst_n.value = 0
        self.dut.m_rst_n.value = 0
        self.dut.s_axis_tvalid.value = 0
        self.dut.s_axis_tdata.value = 0
        self.dut.s_axis_tkeep.value = 0
        self.dut.s_axis_tlast.value = 0
        self.dut.s_axis_tuser_err.value = 0
        self.dut.drop_on_overflow.value = self.drop_on_ovf
        self.dut.m_axis_tready.value = 0
        self.tx_queue.clear()
        self.tx_driving = False
        self.rx_packets.clear()
        self._cur_rx.clear()
        self._held_m = None
        self.m_ready_cur = 0
        self.saw_m_valid = False

        self.now_ps = 0
        self.next_s_ps = self.s_half
        self.next_m_ps = self.m_half
        await Timer(100, units="ps")
        self.now_ps = 100

        max_p = 2 * max(self.s_half, self.m_half)
        await self.run_for_ps(max_p * 5)
        self.dut.s_rst_n.value = 1
        self.dut.m_rst_n.value = 1
        await Timer(100, units="ps")
        self.now_ps += 100
        await self.run_for_ps(max_p * 3)

    def enqueue_packet(self, beats: list[tuple[int, int]], err_beat_idx: int | None = None):
        n = len(beats)
        for idx, (td, tk) in enumerate(beats):
            tl = 1 if idx == n - 1 else 0
            te = 1 if err_beat_idx == idx else 0
            self.tx_queue.append((td & 0xFFFFFFFF, tk & 0xF, tl, te))

    def enqueue_partial_beats(self, beats: list[tuple[int, int]], err_beat_idx: int | None = None):
        """Enqueue beats with tlast=0 (for Store-and-Forward gating tests)."""
        for idx, (td, tk) in enumerate(beats):
            te = 1 if err_beat_idx == idx else 0
            self.tx_queue.append((td & 0xFFFFFFFF, tk & 0xF, 0, te))

    def _on_s_posedge_pre(self):
        """Sample s_axis_tready right before s_clk rises."""
        if safe_int(self.dut.s_rst_n) == 0:
            return False
        return self.tx_driving and (safe_int(self.dut.s_axis_tready) == 1)

    def _on_s_posedge_post(self, s_accepted: bool):
        """Drive next s_axis beat 1ns after s_clk rises."""
        if safe_int(self.dut.s_rst_n) == 0:
            self.tx_driving = False
            self.dut.s_axis_tvalid.value = 0
            return
        if s_accepted:
            self.tx_driving = False
        if not self.tx_driving and self.tx_queue:
            if self.tx_idle_prob <= 0.0 or self.tx_rng.random() >= self.tx_idle_prob:
                self.tx_cur = self.tx_queue.popleft()
                self.tx_driving = True
        if self.tx_driving:
            td, tk, tl, te = self.tx_cur
            self.dut.s_axis_tvalid.value = 1
            self.dut.s_axis_tdata.value = td
            self.dut.s_axis_tkeep.value = tk
            self.dut.s_axis_tlast.value = tl
            self.dut.s_axis_tuser_err.value = te
        else:
            self.dut.s_axis_tvalid.value = 0
            self.dut.s_axis_tlast.value = 0
            self.dut.s_axis_tuser_err.value = 0

    def _on_m_posedge_pre(self):
        """Sample m_axis_* right before m_clk rises & enforce strict AXI-Stream stability."""
        if safe_int(self.dut.m_rst_n) == 0:
            self._held_m = None
            return
        tv = safe_int(self.dut.m_axis_tvalid)
        td = safe_int(self.dut.m_axis_tdata)
        tk = safe_int(self.dut.m_axis_tkeep)
        tl = safe_int(self.dut.m_axis_tlast)

        if tv:
            self.saw_m_valid = True
            tup = (td, tk, tl)
            if self._held_m is not None:
                assert tup == self._held_m, (
                    f"AXI-Stream stability violation while tvalid=1 & tready=0: was {self._held_m}, now {tup}"
                )
            if self.m_ready_cur:
                self._cur_rx.append((td, tk))
                self._held_m = None
                if tl:
                    self.rx_packets.append(self._cur_rx)
                    self._cur_rx = []
            else:
                self._held_m = tup
        elif self._held_m is not None:
            raise AssertionError("AXI-Stream violation: m_axis_tvalid deasserted before tready handshake!")

    def _on_m_posedge_post(self):
        """Drive next cycle's m_axis_tready right after m_clk rises."""
        if safe_int(self.dut.m_rst_n) == 0:
            self.m_ready_cur = 0
            self.dut.m_axis_tready.value = 0
            return
        if not self.m_ready_enabled:
            self.m_ready_cur = 0
        elif self.m_ready_prob >= 1.0:
            self.m_ready_cur = 1
        else:
            self.m_ready_cur = 1 if self.rx_rng.random() < self.m_ready_prob else 0
        self.dut.m_axis_tready.value = self.m_ready_cur

    async def step_event(self):
        """Advance simulation to the next s_clk or m_clk edge."""
        t_next = min(self.next_s_ps, self.next_m_ps)
        dt = t_next - self.now_ps
        if dt > 0:
            await Timer(dt, units="ps")
            self.now_ps = t_next

        do_s = (self.next_s_ps <= self.now_ps)
        do_m = (self.next_m_ps <= self.now_ps)

        s_rising = do_s and (self.s_clk_val == 0)
        m_rising = do_m and (self.m_clk_val == 0)

        # Pre-posedge sampling (right before rising edge!)
        s_acc = self._on_s_posedge_pre() if s_rising else False
        if m_rising:
            self._on_m_posedge_pre()

        # Toggle clocks
        if do_s:
            self.s_clk_val ^= 1
            self.dut.s_clk.value = self.s_clk_val
            self.next_s_ps = self.now_ps + self.s_half
        if do_m:
            self.m_clk_val ^= 1
            self.dut.m_clk.value = self.m_clk_val
            self.next_m_ps = self.now_ps + self.m_half

        # Settle NBA updates without ever stepping past the next pending clock edge
        if s_rising or m_rising:
            gap = min(self.next_s_ps, self.next_m_ps) - self.now_ps
            post_dt = min(100, max(1, gap // 2))
            await Timer(post_dt, units="ps")
            self.now_ps += post_dt
            if s_rising:
                self._on_s_posedge_post(s_acc)
            if m_rising:
                self._on_m_posedge_post()

    async def run_for_ps(self, duration_ps: int):
        end_ps = self.now_ps + duration_ps
        while self.now_ps < end_ps:
            await self.step_event()

    async def run_until(self, predicate, max_events: int = 200_000, msg: str = "Condition timed out"):
        for _ in range(max_events):
            if predicate():
                return
            await self.step_event()
        raise AssertionError(f"{msg} (after {max_events} clock events)")

    async def drain_tx(self, max_events: int = 100_000):
        await self.run_until(lambda: (not self.tx_queue) and (not self.tx_driving), max_events=max_events, msg="TX drain timeout")

    async def wait_packets(self, count: int, max_events: int = 200_000):
        await self.run_until(lambda: len(self.rx_packets) >= count, max_events=max_events, msg=f"Timed out waiting for {count} RX packets (got {len(self.rx_packets)})")
