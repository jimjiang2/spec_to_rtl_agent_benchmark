"""Single-coroutine Full AXI4 Burst Master + 4-Slave APB4 BFM + Strict APB4 Protocol Monitor."""

from cocotb.triggers import Timer
from common.tb_utils import safe_int

BURST_FIXED = 0
BURST_INCR  = 1
BURST_WRAP  = 2

RESP_OKAY   = 0
RESP_SLVERR = 2
RESP_DECERR = 3


def compute_axi4_addrs(start_addr: int, length: int, size: int, burst: int) -> list[int]:
    """Golden AMBA AXI4 per-beat address generator."""
    eff_size = min(size, 2)
    num_bytes = 1 << eff_size
    align_mask = ~(num_bytes - 1) & 0xFFFFFFFF
    addrs = [start_addr & 0xFFFFFFFF]
    cur = start_addr & 0xFFFFFFFF
    for _ in range(length):
        aligned_next = ((cur & align_mask) + num_bytes) & 0xFFFFFFFF
        if burst == BURST_FIXED:
            nxt = cur
        elif burst == BURST_INCR:
            nxt = aligned_next
        elif burst == BURST_WRAP:
            wrap_size = (length + 1) * num_bytes
            wrap_mask = wrap_size - 1
            nxt = (cur & (~wrap_mask & 0xFFFFFFFF)) | (aligned_next & wrap_mask)
        else:
            nxt = aligned_next
        addrs.append(nxt)
        cur = nxt
    return addrs


class APBSlaveModel:
    """Single APB4 slave model with sparse word memory, FIFO port, wait states, PSLVERR, and hang injection."""

    def __init__(self, slave_idx: int):
        self.slave_idx = slave_idx
        self.mem: dict[int, int] = {}
        self.wait_states = 0
        self.wait_fn = None
        self.err_addrs: set[int] = set()
        self.hang_addrs: set[int] = set()
        self.fifo_addr: int | None = None
        self.fifo_wr_log: list[int] = []
        self.fifo_rd_queue: list[int] = []
        self.last_pprot: int = 0
        self.access_log: list[tuple[bool, int, int, int, int]] = []  # (pwrite, paddr, data, pstrb, pprot)
        self._cur_wait = 0
        self._in_access = False

    def reset_state(self):
        self._cur_wait = 0
        self._in_access = False

    def write_word(self, addr: int, data: int, strb: int):
        waddr = addr & 0xFFFFFFFC
        if self.fifo_addr is not None and waddr == self.fifo_addr:
            self.fifo_wr_log.append(data & 0xFFFFFFFF)
            return
        old = self.mem.get(waddr, 0)
        new = old
        for b in range(4):
            if (strb >> b) & 1:
                mask = 0xFF << (8 * b)
                new = (new & ~mask) | (data & mask)
        self.mem[waddr] = new

    def read_word(self, addr: int) -> int:
        waddr = addr & 0xFFFFFFFC
        if self.fifo_addr is not None and waddr == self.fifo_addr:
            return self.fifo_rd_queue.pop(0) if self.fifo_rd_queue else 0xBAD0F1F0
        return self.mem.get(waddr, 0)


class BridgeTestbench:
    """Single-coroutine AXI4 Burst Master + 4-Slave APB4 + Protocol Checker."""

    def __init__(self, dut, half_ns: int = 5):
        self.dut = dut
        self.half_ns = half_ns
        self.slaves = [APBSlaveModel(k) for k in range(4)]
        self.apb_errors: list[str] = []
        self.psel_events: int = 0
        self._prev_psel = 0
        self._prev_penable = 0
        self._prev_sig = None
        self._prev_pready = 0xF
        self.monitor_enabled = True

    def _drive_apb_slaves_and_check(self):
        psel = safe_int(self.dut.m_apb_psel)
        penable = safe_int(self.dut.m_apb_penable)
        pwrite = safe_int(self.dut.m_apb_pwrite)
        paddr = safe_int(self.dut.m_apb_paddr)
        pwdata = safe_int(self.dut.m_apb_pwdata)
        pstrb = safe_int(self.dut.m_apb_pstrb)
        pprot = safe_int(self.dut.m_apb_pprot)

        if self.monitor_enabled:
            if bin(psel).count("1") > 1:
                self.apb_errors.append(f"Non-one-hot m_apb_psel=0x{psel:X}")
            if penable and psel == 0:
                self.apb_errors.append("m_apb_penable=1 while m_apb_psel=0")
            if psel != 0 and pwrite == 0 and pstrb != 0:
                self.apb_errors.append(f"m_apb_pstrb=0x{pstrb:X} != 0 during APB read")
            if self._prev_psel != 0 and self._prev_penable == 0:
                # Previous was SETUP -> must now be ACCESS with identical control/addr/data!
                if psel != self._prev_psel or penable != 1:
                    self.apb_errors.append(f"SETUP->ACCESS violation: prev_psel={self._prev_psel}, now psel={psel}, penable={penable}")
                elif (paddr, pwrite, pwdata, pstrb, pprot) != self._prev_sig:
                    self.apb_errors.append("APB signals changed between SETUP and ACCESS")

        pready_vec = 0xF
        pslverr_vec = 0
        prdata_packed = 0

        for k, slv in enumerate(self.slaves):
            sel_k = (psel >> k) & 1
            if sel_k:
                if penable == 0:
                    # SETUP phase: decide wait states for upcoming ACCESS phase
                    slv._cur_wait = slv.wait_fn(paddr) if slv.wait_fn else slv.wait_states
                    slv._in_access = True
                    pready_vec &= ~(1 << k)
                else:
                    # ACCESS phase
                    if (paddr & 0xFFFFFFFC) in slv.hang_addrs:
                        pready_vec &= ~(1 << k)
                    elif slv._cur_wait > 0:
                        slv._cur_wait -= 1
                        pready_vec &= ~(1 << k)
                    else:
                        pready_vec |= (1 << k)
                        err = 1 if (paddr & 0xFFFFFFFC) in slv.err_addrs else 0
                        if err:
                            pslverr_vec |= (1 << k)
                        slv.last_pprot = pprot
                        self.psel_events += 1
                        if pwrite:
                            if not err:
                                slv.write_word(paddr, pwdata, pstrb)
                            slv.access_log.append((True, paddr, pwdata, pstrb, pprot))
                        else:
                            rd = 0 if err else slv.read_word(paddr)
                            prdata_packed |= (rd & 0xFFFFFFFF) << (32 * k)
                            slv.access_log.append((False, paddr, rd, pstrb, pprot))
                        slv._in_access = False
            else:
                slv.reset_state()

        self.dut.m_apb_pready.value = pready_vec
        self.dut.m_apb_pslverr.value = pslverr_vec
        self.dut.m_apb_prdata.value = prdata_packed

        self._prev_psel = psel
        self._prev_penable = penable
        self._prev_sig = (paddr, pwrite, pwdata, pstrb, pprot)
        self._prev_pready = pready_vec

    async def step_cycle(self):
        self.dut.clk.value = 0
        await Timer(self.half_ns, units="ns")
        self._drive_apb_slaves_and_check()
        self.dut.clk.value = 1
        await Timer(self.half_ns, units="ns")

    async def reset(self, cycles: int = 5):
        self.apb_errors.clear()
        self.psel_events = 0
        self._prev_psel = 0
        self._prev_penable = 0
        self._prev_sig = None
        for s in self.slaves:
            s.reset_state()
        self.dut.s_axi_awvalid.value = 0
        self.dut.s_axi_wvalid.value = 0
        self.dut.s_axi_wlast.value = 0
        self.dut.s_axi_bready.value = 0
        self.dut.s_axi_arvalid.value = 0
        self.dut.s_axi_rready.value = 0
        self.dut.m_apb_pready.value = 0xF
        self.dut.m_apb_pslverr.value = 0
        self.dut.m_apb_prdata.value = 0
        self.dut.clk.value = 0
        self.dut.rst_n.value = 0
        self.monitor_enabled = False
        await Timer(1, units="ns")
        for _ in range(cycles):
            await self.step_cycle()
        self.dut.rst_n.value = 1
        await Timer(1, units="ns")
        self.monitor_enabled = True
        for _ in range(2):
            await self.step_cycle()

    async def axi_write_burst(
        self,
        addr: int,
        data_list: list[int],
        *,
        strb_list: list[int] | None = None,
        awid: int = 0,
        size: int = 2,
        burst: int = BURST_INCR,
        prot: int = 0,
        aw_delay: int = 0,
        w_delay: int = 0,
        bready_delay: int = 0,
    ) -> tuple[int, int]:
        """Execute a full AXI4 write burst supporting AW-first, W-first, simultaneous, and BREADY backpressure."""
        n = len(data_list)
        strbs = strb_list if strb_list is not None else [0xF] * n
        aw_sent = False
        w_idx = 0
        b_wait = bready_delay
        b_seen_latched = None

        for cyc in range(5000):
            # Drive AW
            aw_v = 1 if (not aw_sent and cyc >= aw_delay) else 0
            if aw_v:
                self.dut.s_axi_awid.value = awid & 0xF
                self.dut.s_axi_awaddr.value = addr & 0xFFFFFFFF
                self.dut.s_axi_awlen.value = (n - 1) & 0xFF
                self.dut.s_axi_awsize.value = size & 0x7
                self.dut.s_axi_awburst.value = burst & 0x3
                self.dut.s_axi_awprot.value = prot & 0x7
            self.dut.s_axi_awvalid.value = aw_v

            # Drive W
            w_v = 1 if (w_idx < n and cyc >= w_delay) else 0
            if w_v:
                self.dut.s_axi_wdata.value = data_list[w_idx] & 0xFFFFFFFF
                self.dut.s_axi_wstrb.value = strbs[w_idx] & 0xF
                self.dut.s_axi_wlast.value = 1 if (w_idx == n - 1) else 0
            else:
                self.dut.s_axi_wlast.value = 0
            self.dut.s_axi_wvalid.value = w_v

            # Check B channel stability under BREADY backpressure
            self.dut.clk.value = 0
            await Timer(self.half_ns, units="ns")
            self._drive_apb_slaves_and_check()
            aw_rdy = safe_int(self.dut.s_axi_awready)
            w_rdy = safe_int(self.dut.s_axi_wready)
            b_val = safe_int(self.dut.s_axi_bvalid)
            b_id = safe_int(self.dut.s_axi_bid)
            b_resp = safe_int(self.dut.s_axi_bresp)

            if b_val:
                if b_seen_latched is None:
                    b_seen_latched = (b_id, b_resp)
                else:
                    assert (b_id, b_resp) == b_seen_latched, "BID/BRESP changed while BVALID && !BREADY!"
                if b_wait > 0:
                    b_wait -= 1
                    b_rdy = 0
                else:
                    b_rdy = 1
            else:
                b_rdy = 0
            self.dut.s_axi_bready.value = b_rdy

            self.dut.clk.value = 1
            await Timer(self.half_ns, units="ns")

            if aw_v and aw_rdy:
                aw_sent = True
            if w_v and w_rdy:
                w_idx += 1
            if b_val and b_rdy:
                self.dut.s_axi_awvalid.value = 0
                self.dut.s_axi_wvalid.value = 0
                self.dut.s_axi_bready.value = 0
                assert aw_sent and w_idx == n, f"B arrived before all AW/W accepted (aw={aw_sent}, w={w_idx}/{n})"
                return b_id, b_resp

        raise AssertionError("Timed out in axi_write_burst")

    async def axi_read_burst(
        self,
        addr: int,
        nbeats: int,
        *,
        arid: int = 0,
        size: int = 2,
        burst: int = BURST_INCR,
        prot: int = 0,
        rready_stall_cycles: int = 0,
    ) -> list[tuple[int, int, int, int]]:
        """Execute a full AXI4 read burst; returns list of (rid, rdata, rresp, rlast)."""
        ar_sent = False
        beats: list[tuple[int, int, int, int]] = []
        r_wait = rready_stall_cycles
        r_seen_latched = None

        for _ in range(5000):
            ar_v = 0 if ar_sent else 1
            if ar_v:
                self.dut.s_axi_arid.value = arid & 0xF
                self.dut.s_axi_araddr.value = addr & 0xFFFFFFFF
                self.dut.s_axi_arlen.value = (nbeats - 1) & 0xFF
                self.dut.s_axi_arsize.value = size & 0x7
                self.dut.s_axi_arburst.value = burst & 0x3
                self.dut.s_axi_arprot.value = prot & 0x7
            self.dut.s_axi_arvalid.value = ar_v

            self.dut.clk.value = 0
            await Timer(self.half_ns, units="ns")
            self._drive_apb_slaves_and_check()
            ar_rdy = safe_int(self.dut.s_axi_arready)
            r_val = safe_int(self.dut.s_axi_rvalid)
            r_id = safe_int(self.dut.s_axi_rid)
            r_dat = safe_int(self.dut.s_axi_rdata)
            r_rsp = safe_int(self.dut.s_axi_rresp)
            r_lst = safe_int(self.dut.s_axi_rlast)

            if r_val:
                cur_r = (r_id, r_dat, r_rsp, r_lst)
                if r_seen_latched is None:
                    r_seen_latched = cur_r
                else:
                    assert cur_r == r_seen_latched, "R channel changed while RVALID && !RREADY!"
                if r_wait > 0:
                    r_wait -= 1
                    r_rdy = 0
                else:
                    r_rdy = 1
            else:
                r_rdy = 0
            self.dut.s_axi_rready.value = r_rdy

            self.dut.clk.value = 1
            await Timer(self.half_ns, units="ns")

            if ar_v and ar_rdy:
                ar_sent = True
            if r_val and r_rdy:
                beats.append((r_id, r_dat, r_rsp, r_lst))
                r_seen_latched = None
                r_wait = rready_stall_cycles
                if len(beats) == nbeats:
                    self.dut.s_axi_arvalid.value = 0
                    self.dut.s_axi_rready.value = 0
                    return beats

        raise AssertionError("Timed out in axi_read_burst")
