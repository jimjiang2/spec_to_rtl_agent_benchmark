"""Single-coroutine 4x4 Full AXI4 Out-of-Order Crossbar Testbench, Slave Models & Stability Monitor."""

from collections import deque
from cocotb.triggers import Timer
from common.tb_utils import safe_int

RESP_OKAY   = 0
RESP_SLVERR = 2
RESP_DECERR = 3

BURST_FIXED = 0
BURST_INCR  = 1
BURST_WRAP  = 2


def pack_vec(vals: list[int], width: int) -> int:
    out = 0
    mask = (1 << width) - 1
    for i, v in enumerate(vals):
        out |= (v & mask) << (i * width)
    return out


def unpack_vec(val: int, count: int, width: int) -> list[int]:
    mask = (1 << width) - 1
    return [(val >> (i * width)) & mask for i in range(count)]


class AXI4SlavePortModel:
    """Pipelined multi-outstanding AXI4 Slave supporting configurable latency, manual hold, and SLVERR."""

    def __init__(self, slave_idx: int):
        self.slave_idx = slave_idx
        self.mem: dict[int, int] = {}
        self.err_addrs: set[int] = set()
        self.rd_latency = 1
        self.wr_latency = 1
        self.hold_rd = False   # When True, freezes R response release (for OOO overtaking tests!)
        self.hold_wr = False   # When True, freezes B response release
        self.aw_ready_prob = 1.0
        self.w_ready_prob = 1.0
        self.ar_ready_prob = 1.0
        self.rng = None
        self.reset_state()

    def reset_state(self):
        self.aw_q = deque()         # [awid, addr, len, size, burst, beat_idx, err]
        self.b_pipe = deque()       # [due_cycle, bid, bresp]
        self.r_pipe = deque()       # [due_cycle, rid, rdata, rresp, rlast]
        self.cur_b = None           # (bid, bresp)
        self.cur_r = None           # (rid, rdata, rresp, rlast)
        self.aw_count = 0
        self.ar_count = 0
        self.aw_master_log = []
        self.ar_master_log = []
        self.w_beat_order_errors = []
        self.awready = 1
        self.wready = 1
        self.arready = 1

    def _next_addr(self, cur: int, length: int, size: int, burst: int) -> int:
        nb = 1 << min(size, 2)
        aligned = ((cur & ~(nb - 1)) + nb) & 0xFFFFFFFF
        if burst == BURST_FIXED:
            return cur
        if burst == BURST_WRAP:
            wsz = (length + 1) * nb
            wmask = wsz - 1
            return (cur & (~wmask & 0xFFFFFFFF)) | (aligned & wmask)
        return aligned

    def sample_and_update(
        self,
        cycle: int,
        awvalid: int, awid: int, awaddr: int, awlen: int, awsize: int, awburst: int,
        wvalid: int, wdata: int, wstrb: int, wlast: int,
        bready: int,
        arvalid: int, arid: int, araddr: int, arlen: int, arsize: int, arburst: int,
        rready: int,
    ):
        # Complete outgoing B/R handshakes from current cycle
        if self.cur_b is not None and bready:
            self.cur_b = None
        if self.cur_r is not None and rready:
            self.cur_r = None

        # Accept AW
        if awvalid and self.awready:
            self.aw_q.append([awid, awaddr & 0xFFFFFFFF, awlen, awsize, awburst, 0, False])
            self.aw_count += 1
            self.aw_master_log.append((awid >> 4) & 3)

        # Accept W beat for oldest AW in aw_q
        if wvalid and self.wready:
            if not self.aw_q:
                self.w_beat_order_errors.append(f"Slave {self.slave_idx}: W beat arrived with no pending AW!")
            else:
                txn = self.aw_q[0]
                awid_q, cur_a, awlen_q, awsize_q, awburst_q, bidx, had_err = txn
                waddr = cur_a & 0xFFFFFFFC
                if waddr in self.err_addrs:
                    txn[6] = True
                else:
                    old = self.mem.get(waddr, 0)
                    new = old
                    for b in range(4):
                        if (wstrb >> b) & 1:
                            m = 0xFF << (8 * b)
                            new = (new & ~m) | (wdata & m)
                    self.mem[waddr] = new
                exp_last = 1 if (bidx == awlen_q) else 0
                if wlast != exp_last:
                    self.w_beat_order_errors.append(
                        f"Slave {self.slave_idx}: WLAST={wlast} != exp {exp_last} on beat {bidx}/{awlen_q} (awid=0x{awid_q:X})"
                    )
                if wlast:
                    self.aw_q.popleft()
                    resp = RESP_SLVERR if txn[6] else RESP_OKAY
                    self.b_pipe.append([cycle + max(1, self.wr_latency), awid_q, resp])
                else:
                    txn[1] = self._next_addr(cur_a, awlen_q, awsize_q, awburst_q)
                    txn[5] = bidx + 1

        # Accept AR -> enqueue all beats in r_pipe
        if arvalid and self.arready:
            self.ar_count += 1
            self.ar_master_log.append((arid >> 4) & 3)
            cur_a = araddr & 0xFFFFFFFF
            base_due = cycle + max(1, self.rd_latency)
            for bi in range(arlen + 1):
                waddr = cur_a & 0xFFFFFFFC
                if waddr in self.err_addrs:
                    rdata = 0
                    resp = RESP_SLVERR
                else:
                    rdata = self.mem.get(waddr, 0)
                    resp = RESP_OKAY
                self.r_pipe.append([base_due + bi, arid, rdata, resp, 1 if bi == arlen else 0])
                cur_a = self._next_addr(cur_a, arlen, arsize, arburst)

        # Promote ready B / R responses to output registers
        if self.cur_b is None and not self.hold_wr and self.b_pipe and self.b_pipe[0][0] <= cycle:
            _, bid, bresp = self.b_pipe.popleft()
            self.cur_b = (bid, bresp)

        if self.cur_r is None and not self.hold_rd and self.r_pipe and self.r_pipe[0][0] <= cycle:
            _, rid, rdata, rresp, rlast = self.r_pipe.popleft()
            self.cur_r = (rid, rdata, rresp, rlast)

        # Update ready signals for next cycle
        if self.rng is not None:
            self.awready = 1 if (len(self.aw_q) < 12 and self.rng.random() <= self.aw_ready_prob) else 0
            self.wready = 1 if (len(self.aw_q) > 0 and self.rng.random() <= self.w_ready_prob) else 0
            self.arready = 1 if (len(self.r_pipe) < 48 and self.rng.random() <= self.ar_ready_prob) else 0
        else:
            self.awready = 1 if len(self.aw_q) < 12 else 0
            self.wready = 1 if len(self.aw_q) > 0 else 0
            self.arready = 1 if len(self.r_pipe) < 48 else 0


class AXI4MasterPortModel:
    """Queued multi-outstanding AXI4 Master port driver + response collector."""

    def __init__(self, master_idx: int):
        self.master_idx = master_idx
        self.bready_val = 1
        self.rready_val = 1
        self.bready_prob = 1.0
        self.rready_prob = 1.0
        self.rng = None
        self.reset_state()

    def reset_state(self):
        self.aw_q = deque()     # (awid, awaddr, awlen, awsize, awburst)
        self.w_q = deque()      # (wdata, wstrb, wlast)
        self.ar_q = deque()     # (arid, araddr, arlen, arsize, arburst)
        self.b_log = []         # (cycle, bid, bresp)
        self.r_beats = []       # (cycle, rid, rdata, rresp, rlast)
        self.r_completed = []   # (cycle, rid, [(rdata, rresp), ...])
        self._r_inflight: dict[int, list[tuple[int, int]]] = {}
        self.bready_val = 1
        self.rready_val = 1

    def enqueue_write(self, awid: int, addr: int, data_list: list[int], strb_list=None, size: int = 2, burst: int = BURST_INCR):
        n = len(data_list)
        strbs = strb_list if strb_list is not None else [0xF] * n
        self.aw_q.append((awid & 0xF, addr & 0xFFFFFFFF, (n - 1) & 0xFF, size & 0x7, burst & 0x3))
        for i, (d, st) in enumerate(zip(data_list, strbs)):
            self.w_q.append((d & 0xFFFFFFFF, st & 0xF, 1 if i == n - 1 else 0))

    def enqueue_read(self, arid: int, addr: int, nbeats: int, size: int = 2, burst: int = BURST_INCR):
        self.ar_q.append((arid & 0xF, addr & 0xFFFFFFFF, (nbeats - 1) & 0xFF, size & 0x7, burst & 0x3))

    def is_idle(self) -> bool:
        return len(self.aw_q) == 0 and len(self.w_q) == 0 and len(self.ar_q) == 0


class XbarTestbench:
    """Single-coroutine 4x4 AXI4 Crossbar Testbench with strict AXI4 stability checking."""

    def __init__(self, dut, half_ns: int = 5):
        self.dut = dut
        self.half_ns = half_ns
        self.masters = [AXI4MasterPortModel(m) for m in range(4)]
        self.slaves = [AXI4SlavePortModel(s) for s in range(4)]
        self.cycle = 0
        self.stability_errors: list[str] = []
        self._prev_stalled: dict[tuple[str, int], tuple] = {}
        self.check_stability = True

    def _drive_inputs(self):
        # Master inputs
        m_awid, m_awaddr, m_awlen, m_awsize, m_awburst, m_awvalid = [], [], [], [], [], []
        m_wdata, m_wstrb, m_wlast, m_wvalid = [], [], [], []
        m_arid, m_araddr, m_arlen, m_arsize, m_arburst, m_arvalid = [], [], [], [], [], []
        m_bready, m_rready = [], []
        for mp in self.masters:
            if mp.aw_q:
                awid, awaddr, awlen, awsize, awburst = mp.aw_q[0]
                m_awid.append(awid); m_awaddr.append(awaddr); m_awlen.append(awlen)
                m_awsize.append(awsize); m_awburst.append(awburst); m_awvalid.append(1)
            else:
                m_awid.append(0); m_awaddr.append(0); m_awlen.append(0)
                m_awsize.append(2); m_awburst.append(1); m_awvalid.append(0)
            if mp.w_q:
                wd, ws, wl = mp.w_q[0]
                m_wdata.append(wd); m_wstrb.append(ws); m_wlast.append(wl); m_wvalid.append(1)
            else:
                m_wdata.append(0); m_wstrb.append(0); m_wlast.append(0); m_wvalid.append(0)
            if mp.ar_q:
                arid, araddr, arlen, arsize, arburst = mp.ar_q[0]
                m_arid.append(arid); m_araddr.append(araddr); m_arlen.append(arlen)
                m_arsize.append(arsize); m_arburst.append(arburst); m_arvalid.append(1)
            else:
                m_arid.append(0); m_araddr.append(0); m_arlen.append(0)
                m_arsize.append(2); m_arburst.append(1); m_arvalid.append(0)
            m_bready.append(mp.bready_val)
            m_rready.append(mp.rready_val)

        self.dut.m_awid.value = pack_vec(m_awid, 4)
        self.dut.m_awaddr.value = pack_vec(m_awaddr, 32)
        self.dut.m_awlen.value = pack_vec(m_awlen, 8)
        self.dut.m_awsize.value = pack_vec(m_awsize, 3)
        self.dut.m_awburst.value = pack_vec(m_awburst, 2)
        self.dut.m_awvalid.value = pack_vec(m_awvalid, 1)
        self.dut.m_wdata.value = pack_vec(m_wdata, 32)
        self.dut.m_wstrb.value = pack_vec(m_wstrb, 4)
        self.dut.m_wlast.value = pack_vec(m_wlast, 1)
        self.dut.m_wvalid.value = pack_vec(m_wvalid, 1)
        self.dut.m_bready.value = pack_vec(m_bready, 1)
        self.dut.m_arid.value = pack_vec(m_arid, 4)
        self.dut.m_araddr.value = pack_vec(m_araddr, 32)
        self.dut.m_arlen.value = pack_vec(m_arlen, 8)
        self.dut.m_arsize.value = pack_vec(m_arsize, 3)
        self.dut.m_arburst.value = pack_vec(m_arburst, 2)
        self.dut.m_arvalid.value = pack_vec(m_arvalid, 1)
        self.dut.m_rready.value = pack_vec(m_rready, 1)

        # Slave inputs
        s_awready, s_wready, s_arready = [], [], []
        s_bid, s_bresp, s_bvalid = [], [], []
        s_rid, s_rdata, s_rresp, s_rlast, s_rvalid = [], [], [], [], []
        for sp in self.slaves:
            s_awready.append(sp.awready)
            s_wready.append(sp.wready)
            s_arready.append(sp.arready)
            if sp.cur_b is not None:
                s_bid.append(sp.cur_b[0]); s_bresp.append(sp.cur_b[1]); s_bvalid.append(1)
            else:
                s_bid.append(0); s_bresp.append(0); s_bvalid.append(0)
            if sp.cur_r is not None:
                s_rid.append(sp.cur_r[0]); s_rdata.append(sp.cur_r[1])
                s_rresp.append(sp.cur_r[2]); s_rlast.append(sp.cur_r[3]); s_rvalid.append(1)
            else:
                s_rid.append(0); s_rdata.append(0); s_rresp.append(0); s_rlast.append(0); s_rvalid.append(0)

        self.dut.s_awready.value = pack_vec(s_awready, 1)
        self.dut.s_wready.value = pack_vec(s_wready, 1)
        self.dut.s_arready.value = pack_vec(s_arready, 1)
        self.dut.s_bid.value = pack_vec(s_bid, 6)
        self.dut.s_bresp.value = pack_vec(s_bresp, 2)
        self.dut.s_bvalid.value = pack_vec(s_bvalid, 1)
        self.dut.s_rid.value = pack_vec(s_rid, 6)
        self.dut.s_rdata.value = pack_vec(s_rdata, 32)
        self.dut.s_rresp.value = pack_vec(s_rresp, 2)
        self.dut.s_rlast.value = pack_vec(s_rlast, 1)
        self.dut.s_rvalid.value = pack_vec(s_rvalid, 1)

    def _check_channel_stability(self, key: tuple[str, int], valid: int, ready: int, payload: tuple):
        if not self.check_stability:
            return
        prev = self._prev_stalled.get(key)
        if prev is not None:
            if not valid or payload != prev:
                self.stability_errors.append(
                    f"Cycle {self.cycle} {key}: AXI stability violated! prev={prev}, now valid={valid} payload={payload}"
                )
        if valid and not ready:
            self._prev_stalled[key] = payload
        else:
            self._prev_stalled.pop(key, None)

    async def step_cycle(self):
        self._drive_inputs()
        self.dut.clk.value = 0
        await Timer(self.half_ns, units="ns")

        # Sample DUT outputs just before posedge clk
        m_awready = unpack_vec(safe_int(self.dut.m_awready), 4, 1)
        m_wready  = unpack_vec(safe_int(self.dut.m_wready), 4, 1)
        m_bvalid  = unpack_vec(safe_int(self.dut.m_bvalid), 4, 1)
        m_bid     = unpack_vec(safe_int(self.dut.m_bid), 4, 4)
        m_bresp   = unpack_vec(safe_int(self.dut.m_bresp), 4, 2)
        m_arready = unpack_vec(safe_int(self.dut.m_arready), 4, 1)
        m_rvalid  = unpack_vec(safe_int(self.dut.m_rvalid), 4, 1)
        m_rid     = unpack_vec(safe_int(self.dut.m_rid), 4, 4)
        m_rdata   = unpack_vec(safe_int(self.dut.m_rdata), 4, 32)
        m_rresp   = unpack_vec(safe_int(self.dut.m_rresp), 4, 2)
        m_rlast   = unpack_vec(safe_int(self.dut.m_rlast), 4, 1)

        s_awvalid = unpack_vec(safe_int(self.dut.s_awvalid), 4, 1)
        s_awid    = unpack_vec(safe_int(self.dut.s_awid), 4, 6)
        s_awaddr  = unpack_vec(safe_int(self.dut.s_awaddr), 4, 32)
        s_awlen   = unpack_vec(safe_int(self.dut.s_awlen), 4, 8)
        s_awsize  = unpack_vec(safe_int(self.dut.s_awsize), 4, 3)
        s_awburst = unpack_vec(safe_int(self.dut.s_awburst), 4, 2)
        s_wvalid  = unpack_vec(safe_int(self.dut.s_wvalid), 4, 1)
        s_wdata   = unpack_vec(safe_int(self.dut.s_wdata), 4, 32)
        s_wstrb   = unpack_vec(safe_int(self.dut.s_wstrb), 4, 4)
        s_wlast   = unpack_vec(safe_int(self.dut.s_wlast), 4, 1)
        s_bready  = unpack_vec(safe_int(self.dut.s_bready), 4, 1)
        s_arvalid = unpack_vec(safe_int(self.dut.s_arvalid), 4, 1)
        s_arid    = unpack_vec(safe_int(self.dut.s_arid), 4, 6)
        s_araddr  = unpack_vec(safe_int(self.dut.s_araddr), 4, 32)
        s_arlen   = unpack_vec(safe_int(self.dut.s_arlen), 4, 8)
        s_arsize  = unpack_vec(safe_int(self.dut.s_arsize), 4, 3)
        s_arburst = unpack_vec(safe_int(self.dut.s_arburst), 4, 2)
        s_rready  = unpack_vec(safe_int(self.dut.s_rready), 4, 1)

        # Stability assertions on DUT outputs
        for s in range(4):
            self._check_channel_stability(("s_aw", s), s_awvalid[s], self.slaves[s].awready,
                                          (s_awid[s], s_awaddr[s], s_awlen[s], s_awsize[s], s_awburst[s]))
            self._check_channel_stability(("s_ar", s), s_arvalid[s], self.slaves[s].arready,
                                          (s_arid[s], s_araddr[s], s_arlen[s], s_arsize[s], s_arburst[s]))
            self._check_channel_stability(("s_w", s), s_wvalid[s], self.slaves[s].wready,
                                          (s_wdata[s], s_wstrb[s], s_wlast[s]))
        for m in range(4):
            self._check_channel_stability(("m_b", m), m_bvalid[m], self.masters[m].bready_val,
                                          (m_bid[m], m_bresp[m]))
            self._check_channel_stability(("m_r", m), m_rvalid[m], self.masters[m].rready_val,
                                          (m_rid[m], m_rdata[m], m_rresp[m], m_rlast[m]))

        self.dut.clk.value = 1
        await Timer(self.half_ns, units="ns")
        self.cycle += 1

        # Advance Master models
        for m, mp in enumerate(self.masters):
            if mp.aw_q and m_awready[m]:
                mp.aw_q.popleft()
            if mp.w_q and m_wready[m]:
                mp.w_q.popleft()
            if mp.ar_q and m_arready[m]:
                mp.ar_q.popleft()
            if m_bvalid[m] and mp.bready_val:
                mp.b_log.append((self.cycle, m_bid[m], m_bresp[m]))
            if m_rvalid[m] and mp.rready_val:
                mp.r_beats.append((self.cycle, m_rid[m], m_rdata[m], m_rresp[m], m_rlast[m]))
                buf = mp._r_inflight.setdefault(m_rid[m], [])
                buf.append((m_rdata[m], m_rresp[m]))
                if m_rlast[m]:
                    mp.r_completed.append((self.cycle, m_rid[m], list(buf)))
                    del mp._r_inflight[m_rid[m]]
            if mp.rng is not None:
                mp.bready_val = 1 if mp.rng.random() <= mp.bready_prob else 0
                mp.rready_val = 1 if mp.rng.random() <= mp.rready_prob else 0

        # Advance Slave models
        for s, sp in enumerate(self.slaves):
            sp.sample_and_update(
                self.cycle,
                s_awvalid[s], s_awid[s], s_awaddr[s], s_awlen[s], s_awsize[s], s_awburst[s],
                s_wvalid[s], s_wdata[s], s_wstrb[s], s_wlast[s],
                s_bready[s],
                s_arvalid[s], s_arid[s], s_araddr[s], s_arlen[s], s_arsize[s], s_arburst[s],
                s_rready[s],
            )

    async def reset(self, cycles: int = 5):
        self.cycle = 0
        self.stability_errors.clear()
        self._prev_stalled.clear()
        for mp in self.masters:
            mp.reset_state()
        for sp in self.slaves:
            sp.reset_state()
        self.check_stability = False
        self.dut.rst_n.value = 0
        await Timer(1, units="ns")
        for _ in range(cycles):
            await self.step_cycle()
        self.dut.rst_n.value = 1
        await Timer(1, units="ns")
        self.check_stability = True
        for _ in range(2):
            await self.step_cycle()

    def assert_clean(self):
        assert not self.stability_errors, f"AXI4 stability errors: {self.stability_errors[:5]}"
        for sp in self.slaves:
            assert not sp.w_beat_order_errors, f"Slave {sp.slave_idx} W errors: {sp.w_beat_order_errors[:5]}"
