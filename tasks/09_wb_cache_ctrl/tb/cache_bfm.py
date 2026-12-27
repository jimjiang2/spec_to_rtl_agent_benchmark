"""Single-coroutine CPU Driver + Full AXI4 Burst Slave Memory BFM for 09_wb_cache_ctrl.

Uses pure Timer clock stepping (zero concurrent VPI edge coroutines) for 100% VCS O-2018.09 stability.
"""

import random
from cocotb.triggers import Timer
from common.tb_utils import safe_int

OP_READ  = 0
OP_WRITE = 1
OP_INVAL = 2
OP_FLUSH = 3


class CacheTestbench:
    """Unified single-coroutine clock + CPU driver + AXI4 Burst Slave memory model."""

    def __init__(self, dut, num_words: int = 4096, half_ns: int = 5):
        self.dut = dut
        self.half_ns = half_ns
        self.mem = [((0xC0000000 | (i * 0x101)) & 0xFFFFFFFF) for i in range(num_words)]
        self.rng = random.Random(312)

        # AXI4 Slave stall & error controls
        self.aw_ready_prob = 1.0
        self.w_ready_prob = 1.0
        self.b_delay_range = (0, 0)
        self.ar_ready_prob = 1.0
        self.r_valid_prob = 1.0
        self.err_addrs: set[int] = set()
        self.wr_bursts: list[dict] = []
        self.rd_bursts: list[dict] = []
        self.protocol_errors: list[str] = []

        # Internal AXI4 slave FSM state
        self._reset_slave_state()

    def _reset_slave_state(self):
        self.wr_active = False
        self.wr_addr = 0
        self.wr_len = 0
        self.wr_beat = 0
        self.wr_err = False
        self.b_pending = False
        self.b_delay = 0
        self.b_resp_val = 0

        self.rd_active = False
        self.rd_addr = 0
        self.rd_len = 0
        self.rd_beat = 0
        self.r_valid_cur = False
        self.r_data_cur = 0
        self.r_resp_cur = 0
        self.r_last_cur = 0

        self.held_aw = None
        self.held_w = None
        self.held_ar = None

        self.aw_rdy_cur = 0
        self.w_rdy_cur = 0
        self.b_val_cur = 0
        self.ar_rdy_cur = 0

    def read_word(self, byte_addr: int) -> int:
        return self.mem[(byte_addr >> 2) % len(self.mem)]

    def write_word(self, byte_addr: int, val: int):
        self.mem[(byte_addr >> 2) % len(self.mem)] = val & 0xFFFFFFFF

    def check_no_protocol_errors(self):
        assert not self.protocol_errors, "AXI4 protocol errors:\n  " + "\n  ".join(self.protocol_errors)

    def _drive_axi_idle(self):
        self.dut.m_axi_awready.value = 0
        self.dut.m_axi_wready.value = 0
        self.dut.m_axi_bresp.value = 0
        self.dut.m_axi_bvalid.value = 0
        self.dut.m_axi_arready.value = 0
        self.dut.m_axi_rdata.value = 0
        self.dut.m_axi_rresp.value = 0
        self.dut.m_axi_rlast.value = 0
        self.dut.m_axi_rvalid.value = 0

    def _drive_cpu_idle(self):
        self.dut.cpu_req_valid.value = 0
        self.dut.cpu_req_op.value = 0
        self.dut.cpu_req_cacheable.value = 1
        self.dut.cpu_req_addr.value = 0
        self.dut.cpu_req_wdata.value = 0
        self.dut.cpu_req_wstrb.value = 0
        self.dut.cpu_resp_ready.value = 0

    def _slave_drive_outputs(self):
        if safe_int(self.dut.rst_n) == 0:
            self._reset_slave_state()
            self._drive_axi_idle()
            return

        self.aw_rdy_cur = 1 if (not self.wr_active and not self.b_pending and (self.aw_ready_prob >= 1.0 or self.rng.random() < self.aw_ready_prob)) else 0
        self.w_rdy_cur = 1 if (self.wr_active and (self.w_ready_prob >= 1.0 or self.rng.random() < self.w_ready_prob)) else 0
        self.b_val_cur = 1 if (self.b_pending and self.b_delay == 0) else 0
        self.ar_rdy_cur = 1 if (not self.rd_active and (self.ar_ready_prob >= 1.0 or self.rng.random() < self.ar_ready_prob)) else 0

        if self.rd_active and not self.r_valid_cur:
            if self.r_valid_prob >= 1.0 or self.rng.random() < self.r_valid_prob:
                beat_addr = self.rd_addr + (self.rd_beat << 2)
                self.r_valid_cur = True
                self.r_last_cur = 1 if (self.rd_beat == self.rd_len) else 0
                if beat_addr in self.err_addrs or (self.rd_addr in self.err_addrs):
                    self.r_resp_cur = 0b10
                    self.r_data_cur = 0xDEAD_BEEF
                else:
                    self.r_resp_cur = 0
                    self.r_data_cur = self.read_word(beat_addr)

        self.dut.m_axi_awready.value = self.aw_rdy_cur
        self.dut.m_axi_wready.value = self.w_rdy_cur
        self.dut.m_axi_bvalid.value = self.b_val_cur
        self.dut.m_axi_bresp.value = self.b_resp_val if self.b_val_cur else 0
        self.dut.m_axi_arready.value = self.ar_rdy_cur
        self.dut.m_axi_rvalid.value = 1 if self.r_valid_cur else 0
        self.dut.m_axi_rdata.value = self.r_data_cur if self.r_valid_cur else 0
        self.dut.m_axi_rresp.value = self.r_resp_cur if self.r_valid_cur else 0
        self.dut.m_axi_rlast.value = self.r_last_cur if self.r_valid_cur else 0

    def _slave_sample_pre_edge(self) -> dict:
        if safe_int(self.dut.rst_n) == 0:
            return {}
        s = {
            "awv": safe_int(self.dut.m_axi_awvalid),
            "awa": safe_int(self.dut.m_axi_awaddr),
            "awl": safe_int(self.dut.m_axi_awlen),
            "aws": safe_int(self.dut.m_axi_awsize),
            "awb": safe_int(self.dut.m_axi_awburst),
            "wv": safe_int(self.dut.m_axi_wvalid),
            "wd": safe_int(self.dut.m_axi_wdata),
            "ws": safe_int(self.dut.m_axi_wstrb),
            "wl": safe_int(self.dut.m_axi_wlast),
            "brdy": safe_int(self.dut.m_axi_bready),
            "arv": safe_int(self.dut.m_axi_arvalid),
            "ara": safe_int(self.dut.m_axi_araddr),
            "arl": safe_int(self.dut.m_axi_arlen),
            "ars": safe_int(self.dut.m_axi_arsize),
            "arb": safe_int(self.dut.m_axi_arburst),
            "rrdy": safe_int(self.dut.m_axi_rready),
        }

        # Stability checks on master valid channels
        if s["awv"]:
            tup = (s["awa"], s["awl"], s["aws"], s["awb"])
            if self.held_aw is not None and tup != self.held_aw:
                self.protocol_errors.append(f"AW changed while AWVALID=1 & AWREADY=0: {self.held_aw} -> {tup}")
            self.held_aw = None if self.aw_rdy_cur else tup
        elif self.held_aw is not None:
            self.protocol_errors.append("AWVALID dropped before AWREADY!")
            self.held_aw = None

        if s["wv"]:
            tup = (s["wd"], s["ws"], s["wl"])
            if self.held_w is not None and tup != self.held_w:
                self.protocol_errors.append(f"W changed while WVALID=1 & WREADY=0: {self.held_w} -> {tup}")
            self.held_w = None if self.w_rdy_cur else tup
        elif self.held_w is not None:
            self.protocol_errors.append("WVALID dropped before WREADY!")
            self.held_w = None

        if s["arv"]:
            tup = (s["ara"], s["arl"], s["ars"], s["arb"])
            if self.held_ar is not None and tup != self.held_ar:
                self.protocol_errors.append(f"AR changed while ARVALID=1 & ARREADY=0: {self.held_ar} -> {tup}")
            self.held_ar = None if self.ar_rdy_cur else tup
        elif self.held_ar is not None:
            self.protocol_errors.append("ARVALID dropped before ARREADY!")
            self.held_ar = None

        return s

    def _slave_update_post_edge(self, s: dict):
        if not s:
            return
        if s["awv"] and self.aw_rdy_cur:
            if s["aws"] != 2 or s["awb"] != 1:
                self.protocol_errors.append(f"Unexpected AW size/burst: size={s['aws']}, burst={s['awb']}")
            self.wr_active = True
            self.wr_addr = s["awa"]
            self.wr_len = s["awl"]
            self.wr_beat = 0
            self.wr_err = (s["awa"] in self.err_addrs)
            self.wr_bursts.append({"addr": s["awa"], "len": s["awl"]})

        if s["wv"] and self.w_rdy_cur:
            beat_addr = self.wr_addr + (self.wr_beat << 2)
            if beat_addr in self.err_addrs:
                self.wr_err = True
            if not self.wr_err:
                old = self.read_word(beat_addr)
                new = old
                for b in range(4):
                    if (s["ws"] >> b) & 1:
                        mask = 0xFF << (8 * b)
                        new = (new & ~mask) | (s["wd"] & mask)
                self.write_word(beat_addr, new)

            exp_last = 1 if (self.wr_beat == self.wr_len) else 0
            if s["wl"] != exp_last:
                self.protocol_errors.append(f"WLAST mismatch on beat {self.wr_beat}/{self.wr_len}: got {s['wl']}")
            if self.wr_beat == self.wr_len:
                self.wr_active = False
                self.b_pending = True
                self.b_delay = self.rng.randint(*self.b_delay_range)
                self.b_resp_val = 0b10 if self.wr_err else 0b00
            else:
                self.wr_beat += 1

        if self.b_pending:
            if self.b_delay > 0:
                self.b_delay -= 1
            elif self.b_val_cur and s["brdy"]:
                self.b_pending = False

        if s["arv"] and self.ar_rdy_cur:
            if s["ars"] != 2 or s["arb"] != 1:
                self.protocol_errors.append(f"Unexpected AR size/burst: size={s['ars']}, burst={s['arb']}")
            self.rd_active = True
            self.rd_addr = s["ara"]
            self.rd_len = s["arl"]
            self.rd_beat = 0
            self.r_valid_cur = False
            self.rd_bursts.append({"addr": s["ara"], "len": s["arl"]})

        if self.r_valid_cur and s["rrdy"]:
            self.r_valid_cur = False
            if self.rd_beat == self.rd_len:
                self.rd_active = False
            else:
                self.rd_beat += 1

    async def step_cycle(self) -> tuple[int, int, int, int]:
        """Advance 1 full clock cycle. Returns pre-posedge (cpu_req_ready, cpu_resp_valid, cpu_resp_rdata, cpu_resp_err)."""
        self._slave_drive_outputs()
        self.dut.clk.value = 0
        await Timer(self.half_ns, units="ns")

        # Sample right before posedge clk!
        s = self._slave_sample_pre_edge()
        req_rdy = safe_int(self.dut.cpu_req_ready)
        resp_v = safe_int(self.dut.cpu_resp_valid)
        resp_d = safe_int(self.dut.cpu_resp_rdata)
        resp_e = safe_int(self.dut.cpu_resp_err)

        self.dut.clk.value = 1
        await Timer(self.half_ns, units="ns")

        self._slave_update_post_edge(s)
        return req_rdy, resp_v, resp_d, resp_e

    async def reset(self, cycles: int = 5):
        self._drive_cpu_idle()
        self._drive_axi_idle()
        self._reset_slave_state()
        self.dut.clk.value = 0
        self.dut.rst_n.value = 0
        await Timer(1, units="ns")
        for _ in range(cycles):
            await self.step_cycle()
        self.dut.rst_n.value = 1
        await Timer(1, units="ns")
        for _ in range(2):
            await self.step_cycle()

    async def issue(
        self,
        op: int,
        addr: int = 0,
        wdata: int = 0,
        wstrb: int = 0xF,
        cacheable: int = 1,
        resp_delay: int = 0,
        timeout_cycles: int = 3000,
    ) -> tuple[int, int]:
        """Issue one CPU op and wait for response. Returns (rdata, err)."""
        self.dut.cpu_req_valid.value = 1
        self.dut.cpu_req_op.value = op
        self.dut.cpu_req_cacheable.value = cacheable
        self.dut.cpu_req_addr.value = addr & 0xFFFFFFFC
        self.dut.cpu_req_wdata.value = wdata & 0xFFFFFFFF
        self.dut.cpu_req_wstrb.value = wstrb & 0xF
        self.dut.cpu_resp_ready.value = 0

        accepted = False
        for _ in range(timeout_cycles):
            req_rdy, _, _, _ = await self.step_cycle()
            if req_rdy:
                accepted = True
                self.dut.cpu_req_valid.value = 0
                break
        assert accepted, f"CPU req timed out (op={op}, addr=0x{addr:08X})"

        seen_valid = False
        held = None
        rem = resp_delay
        for _ in range(timeout_cycles):
            self.dut.cpu_resp_ready.value = 1 if rem == 0 else 0
            _, rv, rd, re = await self.step_cycle()
            if rv:
                if seen_valid:
                    assert (rd, re) == held, f"cpu_resp changed while valid=1 & ready=0: {held} -> {(rd, re)}"
                else:
                    seen_valid = True
                    held = (rd, re)
                if rem == 0:
                    self.dut.cpu_resp_ready.value = 0
                    return rd, re
                rem -= 1
            elif seen_valid:
                raise AssertionError("cpu_resp_valid dropped before cpu_resp_ready handshake!")

        self.dut.cpu_resp_ready.value = 0
        raise AssertionError(f"CPU resp timed out (op={op}, addr=0x{addr:08X})")
