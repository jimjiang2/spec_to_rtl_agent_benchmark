"""Single-coroutine Non-Blocking MSHR Cache Testbench & Out-of-Order AXI4 Memory Model."""

from collections import deque
from cocotb.triggers import Timer
from common.tb_utils import safe_int


class NBCacheTestbench:
    """Single-coroutine CPU driver + Out-of-Order AXI4 Slave Memory + Protocol/Stability Monitor."""

    def __init__(self, dut, half_ns: int = 5):
        self.dut = dut
        self.half_ns = half_ns
        self.mem: dict[int, int] = {}
        self.cpu_req_q = deque()   # (req_id, write, addr, wdata, wstrb)
        self.cpu_rsp_log = []      # (cycle, rsp_id, write, rdata)
        self.cpu_rsp_ready_val = 1
        self.cpu_rsp_ready_prob = 1.0
        self.hold_r = False
        self.reverse_r_order = False
        self.interleave_r = False
        self.hold_aw = False
        self.hold_b = False
        self.ar_ready_prob = 1.0
        self.aw_ready_prob = 1.0
        self.w_ready_prob = 1.0
        self.rd_latency = 2
        self.rng = None
        self.check_enabled = True
        self.reset_state()

    def reset_state(self):
        self.cycle = 0
        self.ar_log = []           # (cycle, arid, araddr)
        self.aw_log = []           # (cycle, awid, awaddr)
        self.pending_rds = []      # list of [due_cycle, rid, base_addr, beat_idx, total_beats]
        self.cur_r = None          # (rid, rdata, rlast)
        self.aw_q = deque()        # [awid, base_addr, beat_idx, total_beats]
        self.b_q = deque()         # [due_cycle, bid]
        self.cur_b = None          # bid
        self.arready = 1
        self.awready = 1
        self.wready = 1
        self.errors: list[str] = []
        self._prev_stalled: dict[str, tuple] = {}
        self._rr_interleave = 0

    def enqueue_load(self, req_id: int, addr: int):
        self.cpu_req_q.append((req_id & 0xF, 0, addr & 0xFFFFFFFC, 0, 0xF))

    def enqueue_store(self, req_id: int, addr: int, wdata: int, wstrb: int = 0xF):
        self.cpu_req_q.append((req_id & 0xF, 1, addr & 0xFFFFFFFC, wdata & 0xFFFFFFFF, wstrb & 0xF))

    def _check_stab(self, key: str, v: int, r: int, payload: tuple):
        if not self.check_enabled:
            return
        prev = self._prev_stalled.get(key)
        if prev is not None and (not v or payload != prev):
            self.errors.append(f"t={self.cycle} {key}: stability violated! prev={prev}, now={(v, payload)}")
        if v and not r:
            self._prev_stalled[key] = payload
        else:
            self._prev_stalled.pop(key, None)

    async def step_cycle(self):
        # Drive CPU req
        if self.cpu_req_q:
            cid, cwr, caddr, cwdata, cwstrb = self.cpu_req_q[0]
            self.dut.cpu_req_valid.value = 1
            self.dut.cpu_req_id.value = cid
            self.dut.cpu_req_write.value = cwr
            self.dut.cpu_req_addr.value = caddr
            self.dut.cpu_req_wdata.value = cwdata
            self.dut.cpu_req_wstrb.value = cwstrb
            creq_v = 1
        else:
            self.dut.cpu_req_valid.value = 0
            creq_v = 0

        crsp_rdy = self.cpu_rsp_ready_val
        self.dut.cpu_rsp_ready.value = crsp_rdy

        # Drive AXI Slave signals
        ar_rdy = self.arready
        aw_rdy = 0 if self.hold_aw else self.awready
        w_rdy = self.wready
        self.dut.m_axi_arready.value = ar_rdy
        self.dut.m_axi_awready.value = aw_rdy
        self.dut.m_axi_wready.value = w_rdy

        if self.cur_r is not None:
            r_id, r_dat, r_lst = self.cur_r
            self.dut.m_axi_rvalid.value = 1
            self.dut.m_axi_rid.value = r_id
            self.dut.m_axi_rdata.value = r_dat
            self.dut.m_axi_rresp.value = 0
            self.dut.m_axi_rlast.value = r_lst
            r_v = 1
        else:
            self.dut.m_axi_rvalid.value = 0
            self.dut.m_axi_rlast.value = 0
            r_v = 0

        if self.cur_b is not None:
            self.dut.m_axi_bvalid.value = 1
            self.dut.m_axi_bid.value = self.cur_b
            self.dut.m_axi_bresp.value = 0
            b_v = 1
        else:
            self.dut.m_axi_bvalid.value = 0
            b_v = 0

        self.dut.clk.value = 0
        await Timer(self.half_ns, units="ns")

        # Sample DUT outputs before posedge
        creq_rdy = safe_int(self.dut.cpu_req_ready)
        crsp_v = safe_int(self.dut.cpu_rsp_valid)
        crsp_id = safe_int(self.dut.cpu_rsp_id) if crsp_v else 0
        crsp_wr = safe_int(self.dut.cpu_rsp_write) if crsp_v else 0
        crsp_rd = safe_int(self.dut.cpu_rsp_rdata) if crsp_v else 0

        ar_v = safe_int(self.dut.m_axi_arvalid)
        ar_id = safe_int(self.dut.m_axi_arid) if ar_v else 0
        ar_addr = safe_int(self.dut.m_axi_araddr) if ar_v else 0
        ar_len = safe_int(self.dut.m_axi_arlen) if ar_v else 0
        r_rdy = safe_int(self.dut.m_axi_rready)

        aw_v = safe_int(self.dut.m_axi_awvalid)
        aw_id = safe_int(self.dut.m_axi_awid) if aw_v else 0
        aw_addr = safe_int(self.dut.m_axi_awaddr) if aw_v else 0
        aw_len = safe_int(self.dut.m_axi_awlen) if aw_v else 0
        w_v = safe_int(self.dut.m_axi_wvalid)
        w_dat = safe_int(self.dut.m_axi_wdata) if w_v else 0
        w_strb = safe_int(self.dut.m_axi_wstrb) if w_v else 0
        w_lst = safe_int(self.dut.m_axi_wlast) if w_v else 0
        b_rdy = safe_int(self.dut.m_axi_bready)

        self._check_stab("cpu_rsp", crsp_v, crsp_rdy, (crsp_id, crsp_wr, crsp_rd))
        self._check_stab("axi_ar", ar_v, ar_rdy, (ar_id, ar_addr, ar_len))
        self._check_stab("axi_aw", aw_v, aw_rdy, (aw_id, aw_addr, aw_len))
        self._check_stab("axi_w", w_v, w_rdy, (w_dat, w_strb, w_lst))

        self.dut.clk.value = 1
        await Timer(self.half_ns, units="ns")
        self.cycle += 1

        # Update CPU queues
        if creq_v and creq_rdy:
            self.cpu_req_q.popleft()
        if crsp_v and crsp_rdy:
            self.cpu_rsp_log.append((self.cycle, crsp_id, crsp_wr, crsp_rd))

        # Complete AXI R & B handshakes
        if r_v and r_rdy:
            self.cur_r = None
        if b_v and b_rdy:
            self.cur_b = None

        # Accept AXI AR
        if ar_v and ar_rdy:
            if (ar_addr & 0xF) != 0 or ar_len != 3:
                self.errors.append(f"t={self.cycle}: AR must be 16B aligned len=3, got addr=0x{ar_addr:08X} len={ar_len}")
            self.ar_log.append((self.cycle, ar_id, ar_addr))
            self.pending_rds.append([self.cycle + max(1, self.rd_latency), ar_id, ar_addr & 0xFFFFFFF0, 0, ar_len + 1])

        # Accept AXI AW
        if aw_v and aw_rdy:
            if (aw_addr & 0xF) != 0 or aw_len != 3:
                self.errors.append(f"t={self.cycle}: AW must be 16B aligned len=3, got addr=0x{aw_addr:08X} len={aw_len}")
            self.aw_log.append((self.cycle, aw_id, aw_addr))
            self.aw_q.append([aw_id, aw_addr & 0xFFFFFFF0, 0, aw_len + 1])

        # Accept AXI W
        if w_v and w_rdy:
            if not self.aw_q:
                self.errors.append(f"t={self.cycle}: AXI W beat without AW!")
            else:
                txn = self.aw_q[0]
                awid_q, base_a, bi, nbeats = txn
                wa = base_a + bi * 4
                old = self.mem.get(wa, 0)
                new = old
                for b in range(4):
                    if (w_strb >> b) & 1:
                        m = 0xFF << (8 * b)
                        new = (new & ~m) | (w_dat & m)
                self.mem[wa] = new
                exp_last = 1 if (bi == nbeats - 1) else 0
                if w_lst != exp_last:
                    self.errors.append(f"t={self.cycle}: AXI WLAST={w_lst} != exp {exp_last}")
                if w_lst:
                    self.aw_q.popleft()
                    self.b_q.append([self.cycle + 1, awid_q])
                else:
                    txn[2] = bi + 1

        # Promote next R beat (supports reverse OOO order or beat interleaving across RIDs!)
        if self.cur_r is None and not self.hold_r and self.pending_rds:
            ready_indices = [i for i, e in enumerate(self.pending_rds) if e[0] <= self.cycle]
            if ready_indices:
                if self.reverse_r_order:
                    pick_i = ready_indices[-1]
                elif self.interleave_r:
                    pick_i = ready_indices[self._rr_interleave % len(ready_indices)]
                    self._rr_interleave += 1
                else:
                    pick_i = ready_indices[0]
                entry = self.pending_rds[pick_i]
                _, rid, base_a, bi, nbeats = entry
                rdata = self.mem.get(base_a + bi * 4, 0)
                rlast = 1 if (bi == nbeats - 1) else 0
                self.cur_r = (rid, rdata, rlast)
                if rlast:
                    self.pending_rds.pop(pick_i)
                else:
                    entry[3] = bi + 1

        # Promote next B response
        if self.cur_b is None and not self.hold_b and self.b_q and self.b_q[0][0] <= self.cycle:
            _, bid = self.b_q.popleft()
            self.cur_b = bid

        # Randomize backpressure if rng configured
        if self.rng is not None:
            self.cpu_rsp_ready_val = 1 if self.rng.random() <= self.cpu_rsp_ready_prob else 0
            self.arready = 1 if self.rng.random() <= self.ar_ready_prob else 0
            self.awready = 1 if self.rng.random() <= self.aw_ready_prob else 0
            self.wready = 1 if (len(self.aw_q) > 0 and self.rng.random() <= self.w_ready_prob) else 0
        else:
            self.arready = 1
            self.awready = 1
            self.wready = 1 if len(self.aw_q) > 0 else 0

    async def reset(self, cycles: int = 5):
        self.mem.clear()
        self.cpu_req_q.clear()
        self.cpu_rsp_log.clear()
        self.cpu_rsp_ready_val = 1
        self.hold_r = False
        self.reverse_r_order = False
        self.interleave_r = False
        self.hold_aw = False
        self.hold_b = False
        self.rng = None
        self.reset_state()
        self.check_enabled = False
        self.dut.rst_n.value = 0
        self.dut.cpu_req_valid.value = 0
        self.dut.cpu_rsp_ready.value = 1
        self.dut.m_axi_rvalid.value = 0
        self.dut.m_axi_bvalid.value = 0
        await Timer(1, units="ns")
        for _ in range(cycles):
            await self.step_cycle()
        self.dut.rst_n.value = 1
        await Timer(1, units="ns")
        self.reset_state()
        self.check_enabled = True
        for _ in range(2):
            await self.step_cycle()

    async def wait_responses(self, count: int, max_cycles: int = 2000):
        for _ in range(max_cycles):
            if len(self.cpu_rsp_log) >= count:
                return
            await self.step_cycle()
        raise AssertionError(f"Timed out waiting for {count} CPU responses (got {len(self.cpu_rsp_log)})")

    def assert_clean(self):
        assert not self.errors, f"Protocol/stability errors: {self.errors[:5]}"
